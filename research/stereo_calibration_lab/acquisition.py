"""Screen and persist independent ChArUco observations from the ANDA recorder."""
from collections import deque
from dataclasses import dataclass
from datetime import datetime, timezone
import json
import os
from pathlib import Path

import cv2 as cv
import numpy as np

from .boards import MARKER_RATIO, SQUARE_MM, SQUARES, board
from .calibrate import CAMERAS, MIN_HELD_OUT, MIN_TRAIN, PAIRS, View, common_corners, detect, serializable

NAMES = {"rgb": "RGB", "left0": "L0", "right0": "R0"}
PARTITIONS = ("train", "tune", "test")
TARGETS = (MIN_TRAIN, MIN_HELD_OUT, MIN_HELD_OUT)
COLUMNS, ROWS = 4, 3
HOLD_NS, MAX_GAP_NS, PAIR_GAP_NS = 420_000_000, 270_000_000, 100_000_000
FOCUS_MIN = 28.0
MODE_CAMERAS = {"rgb": ("rgb",), "left0": ("left0",), "right0": ("right0",),
                "stereo": ("left0", "right0"), "rig": CAMERAS}
GROUPS = (*CAMERAS, *PAIRS)


def utc_now():
    return datetime.now(timezone.utc).isoformat()


def write_json(path, content):
    temporary = path.with_suffix(".tmp")
    with temporary.open("w", encoding="utf-8") as stream:
        json.dump(content, stream, ensure_ascii=False, indent=2, default=serializable, allow_nan=False)
        stream.write("\n")
        stream.flush()
        os.fsync(stream.fileno())
    temporary.replace(path)


def settings(unit, pattern, measured_mm):
    unit = unit.strip()
    if not unit or len(unit) > 80:
        raise ValueError("Escribe la identificación física de la unidad (por ejemplo, Luma-01).")
    if not 99 <= measured_mm <= 101:
        raise ValueError("La barra debe medir de 99 a 101 mm. Si difiere más, reimprime al 100 %.")
    square = SQUARE_MM[pattern]*measured_mm/100
    return {"version": 1, "unit": unit, "pattern": pattern, "measured_100mm": measured_mm,
            "square_mm": square, "marker_mm": square*MARKER_RATIO, "squares": SQUARES,
            "dictionary": "DICT_4X4_50", "created_utc": utc_now()}


def descriptor(view, corners):
    # A plane homography captures position, distance, roll and perspective without prior optics.
    obj = corners[view.ids, :2]
    span = np.ptp(corners[:, :2], axis=0)
    center = corners[:, :2].mean(axis=0)
    H, _ = cv.findHomography((obj-center)/span, view.xy/np.asarray(view.size))
    if H is None or abs(H[2, 2]) < 1e-8:
        return None
    H /= H[2, 2]
    if np.sum(np.abs(H[2, :2])) > 1.5:
        return None
    tangent = H[:2, :2] - np.outer(H[:2, 2], H[2, :2])
    area = abs(np.linalg.det(tangent))
    if not np.isfinite(H).all() or area < .002:
        return None
    return np.r_[H[:2, 2], np.log(np.sqrt(area)), np.arctan2(tangent[1, 0], tangent[0, 0]), H[2, :2]]


def distinct(a, b):
    delta = a-b
    roll = np.arctan2(np.sin(delta[3]), np.cos(delta[3]))
    return (np.linalg.norm(delta[:2]) > .075 or abs(delta[2]) > .17 or abs(roll) > .16
            or np.linalg.norm(delta[4:]) > .095)


def focus_score(image, view):
    gray = cv.cvtColor(image, cv.COLOR_BGR2GRAY) if image.ndim == 3 else image
    w, h = view.size
    scores = []
    for x, y in np.rint(view.xy).astype(int):
        if 5 <= x < w-5 and 5 <= y < h-5:
            patch = gray[y-5:y+6, x-5:x+6]
            scores.append(float(cv.Laplacian(patch, cv.CV_32F).var()))
    return float(np.median(scores)) if scores else 0.


@dataclass
class Sample:
    view: View
    frame: dict
    focus: float
    descriptor: np.ndarray


def stationary(a, b):
    _, ia, ib = np.intersect1d(a.view.ids, b.view.ids, return_indices=True)
    if len(ia) < 8 or a.view.size != b.view.size:
        return False
    motion = np.linalg.norm(a.view.xy[ia]-b.view.xy[ib], axis=1)
    board_span = np.linalg.norm(np.ptp(a.view.xy, axis=0))
    tolerance = max(1.1, min(.014*board_span, .003*np.linalg.norm(a.view.size)))
    return float(np.percentile(motion, 90)) <= tolerance


def coverage(views, descriptors):
    mask = np.zeros((ROWS, COLUMNS), dtype=bool)
    span = [0., 0.]
    spread = np.zeros(6)
    if views:
        points = np.vstack([view.xy/np.asarray(view.size) for view in views])
        grid = np.clip((points * [COLUMNS, ROWS]).astype(int), [0, 0], [COLUMNS-1, ROWS-1])
        mask[grid[:, 1], grid[:, 0]] = True
        span = np.ptp(points, axis=0)
        spread = np.ptp(descriptors, axis=0)
    return mask, span, spread


class BoardTracker:
    def __init__(self, target):
        self.target = target
        self.corners = target.getChessboardCorners()
        self.detector = cv.aruco.CharucoDetector(target)
        self.history = {name: deque() for name in CAMERAS}

    def reset_motion(self):
        for window in self.history.values():
            window.clear()

    def screen(self, name, image, frame):
        window = self.history[name]
        gray = cv.cvtColor(image, cv.COLOR_BGR2GRAY) if image.ndim == 3 else image
        height, width = gray.shape
        if width <= 960:
            view = detect(gray, self.detector, self.target)
        else:
            small = cv.resize(gray, (960, round(height*960/width)), interpolation=cv.INTER_AREA)
            view = detect(small, self.detector, self.target)
            if view is not None:
                scale = np.asarray((width/small.shape[1], height/small.shape[0]), np.float32)
                points = (view.xy+.5)*scale-.5
                safe = np.all((points > 6) & (points < np.asarray((width, height))-7), axis=1)
                if safe.any():
                    refined = points[safe].copy()
                    cv.cornerSubPix(gray, refined, (4, 4), (-1, -1),
                                    (cv.TERM_CRITERIA_EPS | cv.TERM_CRITERIA_COUNT, 12, .02))
                    points[safe] = refined
                view = View(view.ids, points, (width, height))
        if view is None:
            window.clear()
            return view, None, "Muestra más esquinas"
        keep = ((view.ids % 4) + (view.ids // 4)) % 2 == 0
        if min(keep.sum(), (~keep).sum()) < 4:
            window.clear()
            return view, None, "Muestra más esquinas"
        d = descriptor(view, self.corners)
        if d is None or np.linalg.norm(np.ptp(view.xy, axis=0)) < .09*np.linalg.norm(view.size):
            window.clear()
            return view, None, "Acerca el tablero"
        focus = focus_score(gray, view)
        if focus < FOCUS_MIN:
            window.clear()
            return view, None, "Mejora el enfoque o la luz"
        sample = Sample(view, frame, focus, d)
        t = frame["host_ns"]
        if window and (not 0 < t-window[-1].frame["host_ns"] <= MAX_GAP_NS
                       or any(not stationary(previous, sample) for previous in window)):
            window.clear()
        window.append(sample)
        while len(window) > 1 and t-window[1].frame["host_ns"] >= HOLD_NS:
            window.popleft()
        if len(window) < 4 or t-window[0].frame["host_ns"] < HOLD_NS:
            return view, None, "Mantén el tablero quieto"
        return view, sample, "Pose estable"

class Acquisition(BoardTracker):
    def __init__(self, root: Path):
        self.root = root
        self.config = json.loads((root / "sesion.json").read_text())
        if self.config["version"] != 1:
            raise ValueError("Versión de sesión de calibración incompatible.")
        super().__init__(board(self.config["square_mm"]))
        self.captures = [json.loads(path.read_text()) for path in sorted((root / "poses").glob("*.json"))]
        self.sizes = {name: tuple(view["size"]) for record in self.captures
                      for name, view in record["views"].items()}

    @classmethod
    def create(cls, root, config):
        root.mkdir()
        (root / "poses").mkdir()
        (root / "fuentes").mkdir()
        (root / "intentos").mkdir()
        write_json(root / "sesion.json", config)
        return cls(root)

    @staticmethod
    def unpack(observation):
        return View(np.asarray(observation["ids"], dtype=np.int32),
                    np.asarray(observation["xy"], dtype=np.float32), tuple(observation["size"]))

    def summary(self):
        totals = {group: [0, 0, 0] for group in GROUPS}
        optical = {name: [] for name in CAMERAS}
        for record in self.captures:
            i = PARTITIONS.index(record["partition"])
            for name, view in record["views"].items():
                totals[name][i] += 1
                if i == 0:
                    optical[name].append(view)
            for pair in record["pairs"]:
                totals[tuple(pair)][i] += 1
        return totals, optical

    def accept(self, stable, source):
        """Keep a pose once. A camera can contribute independently of either pair."""
        views = {}
        for name, sample in stable.items():
            previous = [record["views"][name] for record in self.captures if name in record["views"]]
            if name in self.sizes and sample.view.size != self.sizes[name]:
                continue
            if all(distinct(sample.descriptor, np.asarray(view["descriptor"])) for view in previous):
                views[name] = sample
        if not views:
            return None
        pairs = []
        for a, b in PAIRS:
            if a in views and b in views:
                first, second = views[a], views[b]
                t1, t2 = first.frame["host_ns"], second.frame["host_ns"]
                gap = abs(t1-t2)
                if (gap == 0 if b != "rgb" else gap <= PAIR_GAP_NS):
                    if common_corners(first.view, second.view, self.corners) is not None:
                        pairs.append((a, b))
        totals, optical = self.summary()
        groups = [*views, *pairs]
        # Cameras need a model-comparison set as well as a final test set. Pairs use train and test.
        def priority(i):
            counts = [totals[group][i]/TARGETS[i] for group in groups
                      if i != 1 or isinstance(group, str)]
            return sum(1 for count in counts if count < 1), -sum(counts)/len(counts)

        index = max(range(len(PARTITIONS)), key=priority)
        # Once minima are met, prefer new coverage in the actual optical fit.
        if all(count >= minimum for group in groups for i, (count, minimum)
               in enumerate(zip(totals[group], TARGETS)) if i != 1 or isinstance(group, str)):
            for name, sample in views.items():
                data = optical[name]
                existing_views = [self.unpack(item) for item in data]
                existing_descriptors = [item["descriptor"] for item in data]
                mask, span, spread = coverage(existing_views, existing_descriptors)
                grown, new_span, new_spread = coverage([*existing_views, sample.view],
                                                       [*existing_descriptors, sample.descriptor])
                if (grown.sum() > mask.sum() or (min(span) < .65 and min(new_span) > min(span))
                        or (spread[2] < .28 and new_spread[2] > spread[2])
                        or (min(spread[4:]) < .095 and min(new_spread[4:]) > min(spread[4:]))):
                    index = 0
                    break
        record = {"id": len(self.captures)+1, "created_utc": utc_now(), "source": source,
                  "partition": PARTITIONS[index], "pairs": pairs,
                  "views": {name: {**sample.frame, "ids": sample.view.ids.tolist(), "xy": sample.view.xy.tolist(),
                                   "size": list(sample.view.size), "focus": sample.focus,
                                   "descriptor": sample.descriptor.tolist()} for name, sample in views.items()}}
        write_json(self.root / "poses" / f"{record['id']:05d}.json", record)
        self.captures.append(record)
        self.sizes.update({name: sample.view.size for name, sample in views.items()})
        return record

    def progress(self, mode="rig"):
        totals, optical = self.summary()
        cameras = MODE_CAMERAS[mode]
        pairs = tuple(pair for pair in PAIRS if all(name in cameras for name in pair))
        progress = [min(1., value/goal) for group in (*cameras, *pairs) for i, (value, goal)
                    in enumerate(zip(totals[group], TARGETS)) if i != 1 or isinstance(group, str)]
        maps, tips = {}, {}
        for name in cameras:
            data = optical[name]
            mask, span, spread = coverage([self.unpack(item) for item in data], [item["descriptor"] for item in data])
            maps[name] = mask
            progress.extend([min(1., mask.sum()/7), min(1., min(span)/.65),
                             min(1., spread[2]/.28), min(1., min(spread[4:])/.095)])
            if not data:
                tips[name] = "Centra el tablero y espera a que quede estable"
            elif mask.sum() < 7 or min(span) < .65:
                points = np.vstack([np.asarray(view["xy"])/view["size"] for view in data])
                edges = [points[:, 0].min(), 1-points[:, 0].max(), points[:, 1].min(), 1-points[:, 1].max()]
                edge = ("izquierdo", "derecho", "superior", "inferior")[int(np.argmax(edges))]
                tips[name] = f"Lleva el tablero hacia el borde {edge}"
            elif spread[2] < .28:
                tips[name] = "Varía la distancia al tablero"
            elif min(spread[4:]) < .095:
                tips[name] = "Inclina el tablero hacia los lados y hacia delante"
        for a, b in pairs:
            counts = totals[a, b]
            if counts[0] < MIN_TRAIN or counts[2] < MIN_HELD_OUT:
                tips[a, b] = f"Mantén el tablero visible a la vez en {NAMES[a]} y {NAMES[b]}"
        return totals, maps, tips, float(np.mean(progress)), min(progress) >= 1.

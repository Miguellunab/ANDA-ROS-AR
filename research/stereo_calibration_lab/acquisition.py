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
from .calibrate import CAMERAS, MIN_HELD_OUT, MIN_TRAIN, PAIRS, View, common_corners, serializable

NAMES = {"rgb": "RGB", "left0": "L0", "right0": "R0"}
PARTITIONS = ("train", "tune", "test")
TARGETS = (MIN_TRAIN, MIN_HELD_OUT, MIN_HELD_OUT)
COLUMNS, ROWS = 4, 3
HOLD_NS, MAX_GAP_NS, PAIR_GAP_NS = 420_000_000, 450_000_000, 100_000_000
FOCUS_MIN = 28.0
MODE_CAMERAS = {
    "rgb": ("rgb",),
    "left0": ("left0",),
    "right0": ("right0",),
    "stereo": ("left0", "right0"),
    "stereo_rgb": ("left0", "right0", "rgb"),
    "rig": CAMERAS,
}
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
    square = SQUARE_MM[pattern] * measured_mm / 100
    return {
        "version": 1,
        "unit": unit,
        "pattern": pattern,
        "measured_100mm": measured_mm,
        "square_mm": square,
        "marker_mm": square * MARKER_RATIO,
        "squares": SQUARES,
        "dictionary": "DICT_4X4_50",
        "created_utc": utc_now(),
    }


def descriptor(view, corners):
    # A plane homography captures position, distance, roll and perspective without prior optics.
    obj = corners[view.ids, :2]
    span = np.ptp(corners[:, :2], axis=0)
    center = corners[:, :2].mean(axis=0)
    H, _ = cv.findHomography((obj - center) / span, view.xy / np.asarray(view.size))
    if H is None or abs(H[2, 2]) < 1e-8:
        return None
    H /= H[2, 2]
    if np.sum(np.abs(H[2, :2])) > 1.5:
        return None
    tangent = H[:2, :2] - np.outer(H[:2, 2], H[2, :2])
    area = abs(np.linalg.det(tangent))
    if not np.isfinite(H).all() or area < 0.002:
        return None
    return np.r_[H[:2, 2], np.log(np.sqrt(area)), np.arctan2(tangent[1, 0], tangent[0, 0]), H[2, :2]]


def similarity_detail(a, b):
    """Compare two board descriptors and explain which dimensions did not vary enough."""
    delta = a - b
    pos = float(np.linalg.norm(delta[:2]))
    scale = float(abs(delta[2]))
    roll = float(abs(np.arctan2(np.sin(delta[3]), np.cos(delta[3]))))
    tilt = float(np.linalg.norm(delta[4:]))
    changed = []
    if pos > 0.075:
        changed.append("posición")
    if scale > 0.17:
        changed.append("distancia")
    if roll > 0.16:
        changed.append("giro")
    if tilt > 0.095:
        changed.append("inclinación")
    if changed:
        return True, ", ".join(changed)
    return False, "misma posición, distancia e inclinación"


def distinct(a, b):
    return similarity_detail(a, b)[0]


def focus_score(image, view):
    gray = cv.cvtColor(image, cv.COLOR_BGR2GRAY) if image.ndim == 3 else image
    w, h = view.size
    scores = []
    for x, y in np.rint(view.xy).astype(int):
        if 5 <= x < w - 5 and 5 <= y < h - 5:
            patch = gray[y - 5 : y + 6, x - 5 : x + 6]
            scores.append(float(cv.Laplacian(patch, cv.CV_32F).var()))
    return float(np.median(scores)) if scores else 0.0


def lighting_stats(gray, view):
    """Measure exposure and contrast on the raw 8-bit region containing the board."""
    h, w = gray.shape[:2]
    pad = max(8, int(0.04 * min(w, h)))
    x0 = max(0, int(np.floor(view.xy[:, 0].min())) - pad)
    y0 = max(0, int(np.floor(view.xy[:, 1].min())) - pad)
    x1 = min(w, int(np.ceil(view.xy[:, 0].max())) + pad)
    y1 = min(h, int(np.ceil(view.xy[:, 1].max())) + pad)
    roi = gray[y0:y1, x0:x1]
    if roi.size == 0:
        return {
            "mean_luma": 0.0,
            "p10": 0.0,
            "p90": 0.0,
            "p95": 0.0,
            "contrast": 0.0,
            "overexposed_frac": 0.0,
            "underexposed_frac": 1.0,
        }
    p10, p90, p95 = [float(v) for v in np.percentile(roi, (10, 90, 95))]
    return {
        "mean_luma": float(roi.mean()),
        "p10": p10,
        "p90": p90,
        "p95": p95,
        "contrast": p95 - p10,
        "overexposed_frac": float((roi >= 250).mean()),
        "underexposed_frac": float((roi <= 15).mean()),
    }


@dataclass
class Sample:
    view: View
    frame: dict
    focus: float
    descriptor: np.ndarray


@dataclass
class ScreenResult:
    view: View | None
    sample: Sample | None
    code: str
    hint: str
    detail: str
    hold_frac: float
    metrics: dict


def motion_between(a, b):
    _, ia, ib = np.intersect1d(a.view.ids, b.view.ids, return_indices=True)
    if len(ia) < 8 or a.view.size != b.view.size:
        return float("inf"), 0.0, False
    motion = np.linalg.norm(a.view.xy[ia] - b.view.xy[ib], axis=1)
    board_span = np.linalg.norm(np.ptp(a.view.xy, axis=0))
    tolerance = max(1.1, min(0.014 * board_span, 0.003 * np.linalg.norm(a.view.size)))
    p90 = float(np.percentile(motion, 90))
    return p90, float(tolerance), p90 <= tolerance


def stationary(a, b):
    return motion_between(a, b)[2]


def coverage(views, descriptors):
    mask = np.zeros((ROWS, COLUMNS), dtype=bool)
    span = [0.0, 0.0]
    spread = np.zeros(6)
    if views:
        points = np.vstack([view.xy / np.asarray(view.size) for view in views])
        grid = np.clip((points * [COLUMNS, ROWS]).astype(int), [0, 0], [COLUMNS - 1, ROWS - 1])
        mask[grid[:, 1], grid[:, 0]] = True
        span = np.ptp(points, axis=0)
        spread = np.ptp(descriptors, axis=0)
    return mask, span, spread


def _detect_diagnostic(gray, detector, target):
    if gray is None:
        return None, 0, False
    corners, ids, _, _ = detector.detectBoard(gray)
    count = 0 if ids is None else int(len(ids))
    if ids is None or count < 8:
        return None, count, False
    collinear = bool(target.checkCharucoCornersCollinear(ids))
    if collinear:
        return None, count, True
    return View(ids.ravel(), corners.reshape(-1, 2), gray.shape[::-1]), count, False


class BoardTracker:
    def __init__(self, target):
        self.target = target
        self.corners = target.getChessboardCorners()
        self.detector = cv.aruco.CharucoDetector(target)
        self.history = {name: deque() for name in CAMERAS}

    def reset_motion(self):
        for window in self.history.values():
            window.clear()

    def screen_detailed(self, name, image, frame) -> ScreenResult:
        window = self.history[name]
        gray = cv.cvtColor(image, cv.COLOR_BGR2GRAY) if image.ndim == 3 else image
        height, width = gray.shape
        if width <= 960:
            view, raw_count, collinear = _detect_diagnostic(gray, self.detector, self.target)
        else:
            small = cv.resize(gray, (960, round(height * 960 / width)), interpolation=cv.INTER_AREA)
            view, raw_count, collinear = _detect_diagnostic(small, self.detector, self.target)
            if view is not None:
                scale = np.asarray((width / small.shape[1], height / small.shape[0]), np.float32)
                points = (view.xy + 0.5) * scale - 0.5
                safe = np.all((points > 6) & (points < np.asarray((width, height)) - 7), axis=1)
                if safe.any():
                    refined = points[safe].copy()
                    cv.cornerSubPix(
                        gray,
                        refined,
                        (4, 4),
                        (-1, -1),
                        (cv.TERM_CRITERIA_EPS | cv.TERM_CRITERIA_COUNT, 12, 0.02),
                    )
                    points[safe] = refined
                view = View(view.ids, points, (width, height))
        if view is None:
            window.clear()
            if raw_count == 0:
                return ScreenResult(
                    None,
                    None,
                    "no_board",
                    "No se ve el tablero",
                    "Coloca el ChArUco dentro del encuadre sin tapar marcadores.",
                    0.0,
                    {"corners": 0},
                )
            if collinear:
                return ScreenResult(
                    None,
                    None,
                    "collinear",
                    "Esquinas alineadas · gira un poco",
                    f"Se vieron {raw_count} esquinas en una sola fila; muestra al menos dos filas.",
                    0.0,
                    {"corners": raw_count},
                )
            return ScreenResult(
                None,
                None,
                "few_corners",
                f"Faltan esquinas ({raw_count}/8)",
                f"Solo se detectaron {raw_count} de 8 esquinas mínimas; acerca o entra el tablero completo.",
                0.0,
                {"corners": raw_count},
            )

        norm_xy = view.xy / np.asarray(view.size, dtype=np.float32)
        centroid_norm = (float(norm_xy[:, 0].mean()), float(norm_xy[:, 1].mean()))
        bbox_norm = (
            float(norm_xy[:, 0].min()),
            float(norm_xy[:, 1].min()),
            float(norm_xy[:, 0].max()),
            float(norm_xy[:, 1].max()),
        )
        size_frac = float(np.linalg.norm(np.ptp(view.xy, axis=0)) / np.linalg.norm(view.size))
        metrics = {
            "corners": int(len(view.ids)),
            "size_frac": size_frac,
            "centroid_norm": centroid_norm,
            "bbox_norm": bbox_norm,
        }

        keep = ((view.ids % 4) + (view.ids // 4)) % 2 == 0
        if min(keep.sum(), (~keep).sum()) < 4:
            window.clear()
            return ScreenResult(
                view,
                None,
                "parity",
                "Muestra más cuadros del tablero",
                "Faltan esquinas alternadas para validar la reproyección.",
                0.0,
                metrics,
            )

        d = descriptor(view, self.corners)
        if d is None or size_frac < 0.09:
            window.clear()
            return ScreenResult(
                view,
                None,
                "too_small",
                "Acerca el tablero",
                f"El tablero ocupa solo {size_frac * 100:.0f} % de la diagonal (mínimo 9 %).",
                0.0,
                metrics,
            )
        metrics["descriptor"] = d

        light = lighting_stats(gray, view)
        metrics.update(light)
        if (light["overexposed_frac"] > 0.35 and light["contrast"] < 110.0) or light["p10"] > 180.0:
            window.clear()
            return ScreenResult(
                view,
                None,
                "glare",
                "Reflejo o contraluz · gira un poco",
                "Demasiada luz o brillo sobre el tablero; evita reflejos directos o ventanas detrás.",
                0.0,
                metrics,
            )
        if light["p90"] < 60.0 or light["mean_luma"] < 35.0:
            window.clear()
            return ScreenResult(
                view,
                None,
                "too_dark",
                "Poca luz sobre el tablero",
                f"Brillo bajo en el patrón (media {light['mean_luma']:.0f}/255); ilumina mejor.",
                0.0,
                metrics,
            )

        focus = focus_score(gray, view)
        metrics["focus"] = focus
        if focus < FOCUS_MIN:
            window.clear()
            return ScreenResult(
                view,
                None,
                "blur",
                "Imagen borrosa · enfoca o quédate quieto",
                f"Nitidez insuficiente ({focus:.0f} < {FOCUS_MIN:.0f}).",
                0.0,
                metrics,
            )

        sample = Sample(view, frame, focus, d)
        t = frame["host_ns"]
        moved_reason = None
        if window:
            last_gap = t - window[-1].frame["host_ns"]
            if not 0 < last_gap <= MAX_GAP_NS:
                window.clear()
            else:
                worst_motion, tol_px = 0.0, 0.0
                for previous in window:
                    p90, tol, ok = motion_between(previous, sample)
                    if not ok:
                        worst_motion, tol_px = p90, tol
                        break
                if worst_motion > tol_px:
                    metrics["motion_px"] = worst_motion
                    metrics["tol_px"] = tol_px
                    moved_reason = f"Se movió ({worst_motion:.1f} px > {tol_px:.1f} px)"
                    window.clear()

        window.append(sample)
        while len(window) > 1 and t - window[1].frame["host_ns"] >= HOLD_NS:
            window.popleft()
        elapsed = t - window[0].frame["host_ns"]
        hold_frac = min(1.0, max((len(window) - 1) / 3.0 * 0.45, elapsed / HOLD_NS))
        if moved_reason:
            return ScreenResult(
                view,
                None,
                "moved",
                f"{moved_reason} · mantén quieto",
                "Movimiento detectado durante la espera; sostén firme el tablero.",
                0.0,
                metrics,
            )
        if len(window) < 4 or elapsed < HOLD_NS:
            return ScreenResult(
                view,
                None,
                "holding",
                f"Mantén el tablero quieto… {int(hold_frac * 100)} %",
                f"Estabilizando pose ({len(window)}/4 muestras, {elapsed / 1e6:.0f}/{HOLD_NS / 1e6:.0f} ms).",
                hold_frac,
                metrics,
            )
        return ScreenResult(
            view,
            sample,
            "stable",
            "Pose estable",
            f"Estable · {len(view.ids)} esquinas · nitidez {focus:.0f}",
            1.0,
            metrics,
        )

    def screen(self, name, image, frame):
        res = self.screen_detailed(name, image, frame)
        return res.view, res.sample, res.hint


class Acquisition(BoardTracker):
    def __init__(self, root: Path):
        self.root = root
        self.config = json.loads((root / "sesion.json").read_text())
        if self.config["version"] != 1:
            raise ValueError("Versión de sesión de calibración incompatible.")
        super().__init__(board(self.config["square_mm"]))
        self.captures = [json.loads(path.read_text()) for path in sorted((root / "poses").glob("*.json"))]
        self.sizes = {
            name: tuple(view["size"])
            for record in self.captures
            for name, view in record["views"].items()
        }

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
        return View(
            np.asarray(observation["ids"], dtype=np.int32),
            np.asarray(observation["xy"], dtype=np.float32),
            tuple(observation["size"]),
        )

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

    def stereo_stats(self):
        """Return spatial/scale/tilt diversity across synchronized L0-R0 stereo pairs."""
        masks, spans, spreads = {}, {}, {}
        pair_records = [
            record
            for record in self.captures
            if record["partition"] == "train"
            and any(tuple(pair) == ("left0", "right0") for pair in record.get("pairs", ()))
        ]
        for cam in ("left0", "right0"):
            views = [self.unpack(r["views"][cam]) for r in pair_records if cam in r["views"]]
            descs = [r["views"][cam]["descriptor"] for r in pair_records if cam in r["views"]]
            masks[cam], spans[cam], spreads[cam] = coverage(views, descs)
        return masks, spans, spreads, pair_records

    def _closest_match(self, candidates, *, require_stereo_pair=False):
        best = None
        for record in self.captures:
            if require_stereo_pair and not any(tuple(p) == ("left0", "right0") for p in record.get("pairs", ())):
                continue
            reasons = []
            max_ratio = 0.0
            for cam, sample in candidates.items():
                view = record["views"].get(cam)
                if not view:
                    break
                prev = np.asarray(view["descriptor"], dtype=np.float32)
                delta = sample.descriptor - prev
                roll = abs(float(np.arctan2(np.sin(delta[3]), np.cos(delta[3]))))
                ratio = max(
                    float(np.linalg.norm(delta[:2])) / 0.075,
                    abs(float(delta[2])) / 0.17,
                    roll / 0.16,
                    float(np.linalg.norm(delta[4:])) / 0.095,
                )
                max_ratio = max(max_ratio, ratio)
                _, detail = similarity_detail(sample.descriptor, prev)
                reasons.append(f"{NAMES[cam]}: {detail}")
            else:
                if best is None or max_ratio < best[0]:
                    best = (max_ratio, record["id"], "; ".join(reasons))
        return best

    def accept_detailed(self, stable, source, *, mode="rig", has_priors=False):
        """Evaluate and persist a stable capture, preserving synchronized L0-R0 pairs."""
        if not stable:
            return None, None
        valid = {
            name: sample
            for name, sample in stable.items()
            if name not in self.sizes or sample.view.size == self.sizes[name]
        }
        if not valid:
            return None, "Resolución incompatible con poses previas de la sesión."

        views = {}
        rejection_reason = None
        stereo_mode = mode in ("stereo", "stereo_rgb")

        if "left0" in valid and "right0" in valid:
            l0, r0 = valid["left0"], valid["right0"]
            gap = abs(l0.frame["host_ns"] - r0.frame["host_ns"])
            common = common_corners(l0.view, r0.view, self.corners) if gap == 0 else None
            if common is not None:
                prev_pairs = [
                    record
                    for record in self.captures
                    if any(tuple(p) == ("left0", "right0") for p in record.get("pairs", ()))
                ]
                pair_is_new = all(
                    distinct(l0.descriptor, np.asarray(r["views"]["left0"]["descriptor"]))
                    or distinct(r0.descriptor, np.asarray(r["views"]["right0"]["descriptor"]))
                    for r in prev_pairs
                )
                if pair_is_new:
                    views["left0"] = l0
                    views["right0"] = r0
                    if "rgb" in valid:
                        rgb_sample = valid["rgb"]
                        rgb_gap = abs(rgb_sample.frame["host_ns"] - l0.frame["host_ns"])
                        if (
                            rgb_gap <= PAIR_GAP_NS
                            and common_corners(l0.view, rgb_sample.view, self.corners) is not None
                            and common_corners(r0.view, rgb_sample.view, self.corners) is not None
                        ):
                            prev_triples = [
                                record["views"]["rgb"]
                                for record in prev_pairs
                                if "rgb" in record["views"]
                            ]
                            if all(
                                distinct(rgb_sample.descriptor, np.asarray(pv["descriptor"]))
                                for pv in prev_triples
                            ):
                                views["rgb"] = rgb_sample
                else:
                    match = self._closest_match({"left0": l0, "right0": r0}, require_stereo_pair=True)
                    if match:
                        rejection_reason = (
                            f"Rechazada: par estéreo muy parecido a pose #{match[1]} ({match[2]}) · "
                            "mueve a otra zona, cambia distancia o inclina más."
                        )
                    else:
                        rejection_reason = "Rechazada: par estéreo muy parecido a uno ya guardado."
            else:
                if stereo_mode and has_priors:
                    n_common = len(np.intersect1d(l0.view.ids, r0.view.ids))
                    return None, (
                        f"No forma par estéreo L0–R0 ({n_common}/8 esquinas comunes) · "
                        "centra el tablero para que ambas cámaras vean al menos 8 esquinas juntas."
                    )

        if not views and rejection_reason is None:
            if not (stereo_mode and has_priors and "left0" in valid and "right0" in valid):
                for name, sample in valid.items():
                    previous = [record["views"][name] for record in self.captures if name in record["views"]]
                    if all(distinct(sample.descriptor, np.asarray(view["descriptor"])) for view in previous):
                        views[name] = sample
            if not views:
                match = self._closest_match(valid, require_stereo_pair=False)
                if match:
                    rejection_reason = (
                        f"Rechazada: muy parecida a pose #{match[1]} ({match[2]}) · "
                        "mueve el tablero, cambia la distancia o inclínalo más."
                    )
                else:
                    rejection_reason = "Rechazada: pose demasiado similar a las ya guardadas."

        if not views:
            return None, rejection_reason

        pairs = []
        for a, b in PAIRS:
            if a in views and b in views:
                first, second = views[a], views[b]
                t1, t2 = first.frame["host_ns"], second.frame["host_ns"]
                gap = abs(t1 - t2)
                if gap == 0 if b != "rgb" else gap <= PAIR_GAP_NS:
                    if common_corners(first.view, second.view, self.corners) is not None:
                        pairs.append((a, b))

        totals, optical = self.summary()
        if has_priors and stereo_mode and ("left0", "right0") in pairs:
            train_n, _, test_n = totals[("left0", "right0")]
            if train_n < MIN_TRAIN or test_n < MIN_HELD_OUT:
                index = 0 if (train_n / MIN_TRAIN) <= (test_n / MIN_HELD_OUT) else 2
            else:
                # Prefer train when new stereo spatial/scale/tilt coverage improves, else keep ~3:1 train:test.
                masks, spans, spreads, _ = self.stereo_stats()
                improves_stereo = False
                for cam in ("left0", "right0"):
                    sample = views[cam]
                    prev_views = [
                        self.unpack(r["views"][cam])
                        for r in self.captures
                        if r["partition"] == "train"
                        and any(tuple(p) == ("left0", "right0") for p in r.get("pairs", ()))
                    ]
                    prev_descs = [
                        r["views"][cam]["descriptor"]
                        for r in self.captures
                        if r["partition"] == "train"
                        and any(tuple(p) == ("left0", "right0") for p in r.get("pairs", ()))
                    ]
                    grown, new_span, new_spread = coverage(
                        [*prev_views, sample.view],
                        [*prev_descs, sample.descriptor],
                    )
                    if (
                        grown.sum() > masks[cam].sum()
                        or (min(spans[cam]) < 0.32 and min(new_span) > min(spans[cam]))
                        or (spreads[cam][2] < 0.18 and new_spread[2] > spreads[cam][2])
                        or (min(spreads[cam][4:]) < 0.065 and min(new_spread[4:]) > min(spreads[cam][4:]))
                    ):
                        improves_stereo = True
                        break
                if improves_stereo:
                    index = 0
                else:
                    index = 2 if (train_n / max(1, test_n)) >= 3.0 else 0
        else:
            groups = [*views, *pairs]

            def priority(i):
                counts = [totals[group][i] / TARGETS[i] for group in groups if i != 1 or isinstance(group, str)]
                return sum(1 for count in counts if count < 1), -sum(counts) / len(counts)

            index = max(range(len(PARTITIONS)), key=priority)
            if all(
                count >= minimum
                for group in groups
                for i, (count, minimum) in enumerate(zip(totals[group], TARGETS))
                if i != 1 or isinstance(group, str)
            ):
                for name, sample in views.items():
                    data = optical[name]
                    existing_views = [self.unpack(item) for item in data]
                    existing_descriptors = [item["descriptor"] for item in data]
                    mask, span, spread = coverage(existing_views, existing_descriptors)
                    grown, new_span, new_spread = coverage(
                        [*existing_views, sample.view],
                        [*existing_descriptors, sample.descriptor],
                    )
                    if (
                        grown.sum() > mask.sum()
                        or (min(span) < 0.65 and min(new_span) > min(span))
                        or (spread[2] < 0.28 and new_spread[2] > spread[2])
                        or (min(spread[4:]) < 0.095 and min(new_spread[4:]) > min(spread[4:]))
                    ):
                        index = 0
                        break

        record = {
            "id": len(self.captures) + 1,
            "created_utc": utc_now(),
            "source": source,
            "partition": PARTITIONS[index],
            "pairs": pairs,
            "views": {
                name: {
                    **sample.frame,
                    "ids": sample.view.ids.tolist(),
                    "xy": sample.view.xy.tolist(),
                    "size": list(sample.view.size),
                    "focus": sample.focus,
                    "descriptor": sample.descriptor.tolist(),
                }
                for name, sample in views.items()
            },
        }
        write_json(self.root / "poses" / f"{record['id']:05d}.json", record)
        self.captures.append(record)
        self.sizes.update({name: sample.view.size for name, sample in views.items()})
        return record, None

    def accept(self, stable, source):
        """Keep a pose once. A camera can contribute independently of either pair."""
        return self.accept_detailed(stable, source)[0]

    def progress(self, mode="rig", prior_coverage=None):
        totals, optical = self.summary()
        cameras = MODE_CAMERAS[mode]
        pairs = tuple(pair for pair in PAIRS if all(name in cameras for name in pair))
        prior_coverage = prior_coverage or {}

        if mode == "stereo_rgb":
            required_cameras = ("left0", "right0")
            required_pairs = (("left0", "right0"),)
        else:
            required_cameras = cameras
            required_pairs = pairs

        progress = []
        for name in required_cameras:
            if prior_coverage.get(name) is not None:
                continue
            for i, (value, goal) in enumerate(zip(totals[name], TARGETS)):
                progress.append(min(1.0, value / goal))
        for pair in required_pairs:
            progress.append(min(1.0, totals[pair][0] / MIN_TRAIN))
            progress.append(min(1.0, totals[pair][2] / MIN_HELD_OUT))

        maps, tips = {}, {}
        stereo_masks, stereo_spans, stereo_spreads, _ = self.stereo_stats()
        for name in cameras:
            data = optical[name]
            mask, span, spread = coverage([self.unpack(item) for item in data], [item["descriptor"] for item in data])
            maps[name] = mask
            if name not in required_cameras:
                continue
            prior_mask = prior_coverage.get(name)
            if prior_mask is not None and mode in ("stereo", "stereo_rgb"):
                # Prior intrinsics already validated; evaluate real divergent stereo overlap (~55% FOV).
                smask = stereo_masks[name]
                sspan = stereo_spans[name]
                sspread = stereo_spreads[name]
                progress.extend([
                    min(1.0, smask.sum() / 4.0),
                    min(1.0, min(sspan) / 0.32),
                    min(1.0, sspread[2] / 0.18),
                    min(1.0, min(sspread[4:]) / 0.065),
                ])
                combined = smask | np.asarray(prior_mask, dtype=bool)
                if not data and smask.sum() == 0:
                    tips[name] = "Centra el tablero visible en ambas cámaras"
                elif smask.sum() < 4 or min(sspan) < 0.32:
                    stereo_pts = [
                        np.asarray(r["views"][name]["xy"]) / r["views"][name]["size"]
                        for r in self.captures
                        if r["partition"] == "train"
                        and any(tuple(p) == ("left0", "right0") for p in r.get("pairs", ()))
                        and name in r["views"]
                    ]
                    if stereo_pts:
                        pts = np.vstack(stereo_pts)
                        edges = [pts[:, 0].min(), 1 - pts[:, 0].max(), pts[:, 1].min(), 1 - pts[:, 1].max()]
                        edge = ("izquierdo", "derecho", "superior", "inferior")[int(np.argmax(edges))]
                        tips[name] = f"Lleva el par hacia el borde {edge}"
                    else:
                        tips[name] = "Centra el tablero visible en ambas cámaras"
                elif sspread[2] < 0.18:
                    tips[name] = "Varía la distancia al tablero (acerca y aleja)"
                elif min(sspread[4:]) < 0.065:
                    tips[name] = "Inclina el tablero hacia los lados y arriba/abajo"
                elif combined.sum() < 12:
                    tips[name] = "Opcional: refuerza bordes sin cobertura previa"
            else:
                progress.extend([
                    min(1.0, mask.sum() / 7),
                    min(1.0, min(span) / 0.65),
                    min(1.0, spread[2] / 0.28),
                    min(1.0, min(spread[4:]) / 0.095),
                ])
                if not data:
                    tips[name] = "Centra el tablero y espera a que quede estable"
                elif mask.sum() < 7 or min(span) < 0.65:
                    points = np.vstack([np.asarray(view["xy"]) / view["size"] for view in data])
                    edges = [points[:, 0].min(), 1 - points[:, 0].max(), points[:, 1].min(), 1 - points[:, 1].max()]
                    edge = ("izquierdo", "derecho", "superior", "inferior")[int(np.argmax(edges))]
                    tips[name] = f"Lleva el tablero hacia el borde {edge}"
                elif spread[2] < 0.28:
                    tips[name] = "Varía la distancia al tablero"
                elif min(spread[4:]) < 0.095:
                    tips[name] = "Inclina el tablero hacia los lados y hacia delante"

        for a, b in pairs:
            counts = totals[a, b]
            if counts[0] < MIN_TRAIN or counts[2] < MIN_HELD_OUT:
                if (a, b) in required_pairs:
                    tips[a, b] = f"Mantén el tablero visible a la vez en {NAMES[a]} y {NAMES[b]}"
                else:
                    tips[a, b] = f"Opcional: sube el tablero para incluir {NAMES[b]}"
        mean_progress = float(np.mean(progress)) if progress else 0.0
        ready = bool(progress) and min(progress) >= 1.0
        return totals, maps, tips, mean_progress, ready

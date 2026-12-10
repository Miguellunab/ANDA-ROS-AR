"""Comparaciones lado a lado y evidencia visual de incidencias."""

import statistics

import cv2
import numpy as np
from cv_bridge import CvBridge

from replay_lab.metrics import stamp_ns

from optimization_lab.common import NS
from optimization_lab.evidence import frames


def panel(image, label):
    height, width = image.shape[:2]
    canvas = np.zeros((height + 30, width, 3), dtype=np.uint8)
    canvas[30:] = image
    cv2.putText(canvas, label, (7, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (240, 240, 240), 1, cv2.LINE_AA)
    return canvas


def select_issue_frames(left, right):
    priority = {"negative_lines": 6, "possible_obstacle": 5, "off_floor": 4, "tracking_lost": 3,
                "planned_not_rendered": 2, "visibility_toggle": 1, "missing_output": 1}
    ranked = []
    for a, b in zip(left, right, strict=True):
        tags = {*a["flags"], *b["flags"]}
        if a["annotations"] or b["annotations"]:
            ranked.append((True, int(a["augmented"]) + int(b["augmented"]), 0, a["time_s"], a["stamp_ns"]))
        elif tags:
            ranked.append((False, int(a["augmented"]) + int(b["augmented"]),
                           max(priority.get(tag, 0) for tag in tags), a["time_s"], a["stamp_ns"]))
    chosen = []
    for _, _, _, time_s, stamp in sorted(ranked, key=lambda item: (-item[0], -item[1], -item[2], item[3])):
        if len(chosen) == 8:
            break
        if all(abs(time_s - previous) >= 0.45 for previous, _ in chosen):
            chosen.append((time_s, stamp))
    return {stamp for _, stamp in chosen}


def compare_video(evidence, out, runs):
    out.mkdir()
    bridge = CvBridge()
    fps = NS / statistics.median([b - a for a, b in zip(evidence.stamps, evidence.stamps[1:])]) if len(evidence.stamps) > 1 else 1.
    left, *others = runs
    for right in others or [left]:
        name = f"{left['name']}-vs-{right['name']}" if right is not left else left["name"]
        folder = out / name
        folder.mkdir()
        selected = select_issue_frames(left["details"], right["details"])
        choices = [left, right] if right is not left else [left]
        metadata = [{row["stamp_ns"]: row for row in run["details"]} for run in choices]
        writer = None
        try:
            for message in frames(evidence.bag):
                s = stamp_ns(message)
                raw = bridge.imgmsg_to_cv2(message, "bgr8")
                panels = [panel(raw, f"RGB | {evidence.seconds(s):.2f}s")]
                for run, lookup in zip(choices, metadata, strict=True):
                    path = run["path"] / "augmented_frames" / f"{s}.jpg"
                    augmented = cv2.imread(str(path)) if path.is_file() else None
                    status = lookup[s]["status"] or "-"
                    if augmented is None:
                        augmented = np.zeros_like(raw)
                        status = "SIN SALIDA"
                    panels.append(panel(augmented, f"{run['name']} | {status}"))
                combined = np.concatenate(panels, axis=1)
                if writer is None:
                    height, width = combined.shape[:2]
                    writer = cv2.VideoWriter(str(folder / "comparison.mp4"), cv2.VideoWriter_fourcc(*"mp4v"),
                                             fps, (width, height))
                    if not writer.isOpened():
                        raise RuntimeError("No se pudo crear el vídeo comparativo.")
                writer.write(combined)
                if s in selected:
                    if not cv2.imwrite(str(folder / f"frame-{evidence.seconds(s):07.3f}s.png"), combined):
                        raise RuntimeError("No se pudo guardar la evidencia visual.")
        finally:
            if writer is not None:
                writer.release()

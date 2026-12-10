"""Comparaciones lado a lado y evidencia visual de incidencias."""

from bisect import bisect_right
import statistics

import cv2
import numpy as np
from cv_bridge import CvBridge

from replay_lab.metrics import stamp_ns

from optimization_lab.common import NS
from optimization_lab.evidence import frames


def panel(image, label, color=(240, 240, 240)):
    height, width = image.shape[:2]
    canvas = np.zeros((height + 30, width, 3), dtype=np.uint8)
    canvas[30:] = image
    cv2.putText(canvas, label, (7, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.44, color, 1, cv2.LINE_AA)
    return canvas


def format_panel_status(has_output: bool, row: dict) -> tuple[str, tuple[int, int, int]]:
    """Formatea estado de un fotograma distinguiendo ausencia de salida vs ocultamiento deliberado."""
    if not has_output:
        return "SIN SALIDA (frame omitido)", (40, 140, 255)
    visible = row.get("visible")
    vis_n = int(visible) if visible not in (None, "", "None") else 0
    status = str(row.get("status") or "-")
    reason = str(row.get("reason") or "")
    if status == "active" and vis_n > 0:
        return f"ACTIVO ({vis_n} lin)", (90, 240, 90)
    detail = reason if reason and reason not in ("ok", "-") else status
    return f"OCULTO: {detail}", (245, 200, 70)


def render_missing_frame(raw_bgr: np.ndarray, reason: str = "SIN SALIDA (frame omitido)") -> np.ndarray:
    """Atenúa el fotograma base y añade banda indicativa cuando no hubo salida del nodo."""
    out = (raw_bgr.astype(np.float32) * 0.25).astype(np.uint8)
    h, w = out.shape[:2]
    y0 = max(0, h // 2 - 22)
    y1 = min(h, h // 2 + 22)
    cv2.rectangle(out, (0, y0), (w - 1, y1), (18, 18, 22), -1)
    cv2.rectangle(out, (0, y0), (w - 1, y1), (40, 140, 255), 1)
    cv2.putText(out, reason, (14, min(h - 6, h // 2 + 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (40, 140, 255), 1, cv2.LINE_AA)
    return out


def compute_frame_schedule(stamps_ns: list[int], out_fps: float = 30.0, speed: float = 1.0) -> list[int]:
    """Calcula la secuencia de índices de fotograma para respetar timestamps reales a velocidad `speed`."""
    if not stamps_ns:
        return []
    if len(stamps_ns) == 1:
        return [0]
    if speed <= 0.0 or out_fps <= 0.0:
        raise ValueError("out_fps y speed deben ser positivos.")
    t0 = stamps_ns[0]
    rel_times = [(s - t0) / NS for s in stamps_ns]
    dts = [rel_times[i + 1] - rel_times[i] for i in range(len(rel_times) - 1) if rel_times[i + 1] > rel_times[i]]
    dt_last = statistics.median(dts) if dts else 0.1
    total_s = rel_times[-1] + dt_last
    out_dur = total_s / float(speed)
    n_out = max(1, int(round(out_dur * float(out_fps))))
    schedule: list[int] = []
    for k in range(n_out):
        t_bag = (k / float(out_fps)) * float(speed)
        idx = bisect_right(rel_times, t_bag) - 1
        schedule.append(max(0, min(len(stamps_ns) - 1, idx)))
    return schedule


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


def compare_video(evidence, out, runs, out_fps=30.0, speed=1.0):
    out.mkdir(parents=True, exist_ok=True)
    bridge = CvBridge()
    left, *others = runs
    for right in others or [left]:
        name = f"{left['name']}-vs-{right['name']}" if right is not left else left["name"]
        folder = out / name
        folder.mkdir(parents=True, exist_ok=True)
        selected = select_issue_frames(left["details"], right["details"])
        choices = [left, right] if right is not left else [left]
        metadata = [{row["stamp_ns"]: row for row in run["details"]} for run in choices]
        schedule = compute_frame_schedule(evidence.stamps, out_fps=out_fps, speed=speed)
        raw_frames = {}
        for message in frames(evidence.bag):
            raw_frames[stamp_ns(message)] = bridge.imgmsg_to_cv2(message, "bgr8")

        composed_cache = {}
        writer = None
        try:
            for idx in schedule:
                s = evidence.stamps[idx]
                combined = composed_cache.get(s)
                if combined is None:
                    raw = raw_frames[s]
                    panels = [panel(raw, f"RGB | {evidence.seconds(s):.2f}s ({speed:.1f}x)")]
                    for run, lookup in zip(choices, metadata, strict=True):
                        path = run["path"] / "augmented_frames" / f"{s}.jpg"
                        augmented = cv2.imread(str(path)) if path.is_file() else None
                        has_output = augmented is not None
                        status_txt, status_col = format_panel_status(has_output, lookup.get(s, {}))
                        if not has_output:
                            augmented = render_missing_frame(raw, status_txt)
                        panels.append(panel(augmented, f"{run['name']} | {status_txt}", color=status_col))
                    combined = np.concatenate(panels, axis=1)
                    composed_cache[s] = combined
                    if s in selected:
                        if not cv2.imwrite(str(folder / f"frame-{evidence.seconds(s):07.3f}s.png"), combined):
                            raise RuntimeError("No se pudo guardar la evidencia visual.")
                if writer is None:
                    height, width = combined.shape[:2]
                    writer = cv2.VideoWriter(
                        str(folder / "comparison.mp4"),
                        cv2.VideoWriter_fourcc(*"mp4v"),
                        float(out_fps),
                        (width, height),
                    )
                    if not writer.isOpened():
                        raise RuntimeError("No se pudo crear el vídeo comparativo.")
                writer.write(combined)
        finally:
            if writer is not None:
                writer.release()

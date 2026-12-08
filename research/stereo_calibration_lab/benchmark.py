"""Replay four recorded sessions at a fixed cadence without using hardware."""
import argparse
import csv
import json
import platform
import resource
import subprocess
from pathlib import Path
from time import perf_counter

import cv2 as cv
import numpy as np

from research.multisensor_benchmark.loader import SESSIONS, MultisensorSession
from research.multisensor_benchmark.stereo_lab import compute_quasi_rectification, _match_orb_ransac
from .geometry import METHODS, Rectification, Matcher, SIZE, transformed

COLORS = np.array([(85, 85, 85), (132, 220, 55), (38, 116, 255)], np.uint8)
TITLES = {"BM": "StereoBM", "SGBM": "StereoSGBM", "ORB": "ORB (puntos)"}


def caption(img, words, x, y, scale=.55, color=(235, 238, 242)):
    cv.putText(img, words, (x, y), cv.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv.LINE_AA)


def overlay(original, labels):
    background = cv.cvtColor(cv.resize(original, SIZE, interpolation=cv.INTER_AREA), cv.COLOR_GRAY2BGR)
    alpha = np.where(labels[..., None] > 0, .72, .39)
    return (background * (1 - alpha) + COLORS[labels] * alpha).astype(np.uint8)


def frame_view(pair, results, name, seconds, kind="automatico"):
    canvas = np.full((594, 990, 3), (27, 23, 21), np.uint8)
    caption(canvas, f"{name.replace('_', '  ')}   |   t = {seconds:.2f} s del registro   |   {kind}", 10, 23, .62)
    positions = [(10, 66), (335, 66), (660, 66), (10, 342), (335, 342), (660, 342)]
    left = cv.resize(pair[0], SIZE, interpolation=cv.INTER_AREA)
    right = cv.resize(pair[1], SIZE, interpolation=cv.INTER_AREA)
    panels = [("L0 original", cv.cvtColor(left, cv.COLOR_GRAY2BGR)),
              ("R0 original", cv.cvtColor(right, cv.COLOR_GRAY2BGR))]
    for method in ("SGBM", "BM", "ORB"):
        labels, plane = results[method]
        title = TITLES[method] + ("  /  sin plano" if plane is None else "")
        panels.append((title, overlay(left, labels)))
    for (x, y), (title, panel) in zip(positions, panels):
        caption(canvas, title, x, y-8)
        canvas[y:y+240, x:x+320] = panel
    for i, (color, words) in enumerate(zip(COLORS, ("Desconocido", "Compatible con suelo", "Candidato a obstaculo"))):
        y = 372 + i*28
        cv.rectangle(canvas, (663, y-13), (682, y+3), color.tolist(), -1)
        caption(canvas, words, 692, y)
    for y, words in [(481, "Mascaras sobre L0 original."), (506, "La perspectiva puede confundir"),
                     (529, "suelo, pared y objetos planos."), (554, "Sin escala fisica.")]:
        caption(canvas, words, 663, y, .51)
    return canvas


def select_frames(index, hz):
    times = np.array([s.t_s for s in index])
    return [index[i] for i in np.clip(np.searchsorted(times, np.arange(times[0], times[-1], 1/hz)),
                                     0, len(index)-1)]


def raw_pair(session, sequence):
    planes = session.decode_stereo(sequence)
    return planes["left0"], planes["right0"]


def fit_and_score_rect(session, index):
    train = set(np.linspace(1, len(index)-2, 20, dtype=int).tolist())
    rect_model = compute_quasi_rectification(session, sorted(train))
    errors = []
    for pos in np.linspace(2, len(index)-3, 23, dtype=int):
        if pos in train or index[pos].mask & 3 != 3:
            continue
        a, b, _ = _match_orb_ransac(*raw_pair(session, index[pos].sequence))
        if len(a):
            al = transformed(a, rect_model["H1"])
            br = transformed(b, rect_model["H2"])
            errors.append(np.column_stack((abs(a[:, 1]-b[:, 1]), abs(al[:, 1]-br[:, 1]))))
    return Rectification(rect_model), {
        "training_sequences": [index[i].sequence for i in sorted(train)],
        "held_out_frame_count": len(errors),
        "held_out_match_count": sum(len(e) for e in errors),
        "held_out_p95_abs_dy_raw_rect_640_px": np.percentile(np.vstack(errors), 95, axis=0).tolist()
        if errors else None,
    }


def write_snapshots(out, snapshots):
    for index, (sequence, seconds, frame) in enumerate(snapshots):
        cv.imwrite(str(out / f"{index+1:02d}-{sequence}-{seconds:.2f}s.png"), frame)


def benchmark(args):
    cv.setNumThreads(1)
    cv.setRNGSeed(712)
    args.out.mkdir(parents=True, exist_ok=True)
    metadata = {"platform": platform.platform(), "opencv": cv.__version__, "hz": args.hz, "sessions": {}}
    with (args.out / "mediciones.csv").open("w", newline="") as metrics:
        writer = csv.writer(metrics)
        writer.writerow(("session", "sequence", "t_s", "method", "wall_ms", "cpu_ms",
                         "matches", "plane", "floor_pct", "obstacle_pct"))
        for name in SESSIONS:
            with MultisensorSession(args.dataset / name) as session:
                index = session.load_stereo_index()
                rect, audit = fit_and_score_rect(session, index)
                metadata["sessions"][name] = audit | {"disparity_minimum_320_px": rect.minimum,
                    "disparity_count": rect.count, "native_frames": len(index)}
                run_session(args, session, rect, index, writer)
    peak = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    metadata["process_peak_rss_MiB_all_methods"] = peak / (1024**2 if platform.system() == "Darwin" else 1024)
    (args.out / "entorno.json").write_text(json.dumps(metadata, indent=2) + "\n")


def run_session(args, session, rect, index, writer):
    short = session.name.split("_")[1]
    sample_dir = args.out / short
    sample_dir.mkdir(exist_ok=True)
    frames = select_frames(index, args.hz)
    picks = set(np.linspace(3, len(frames)-3, 6, dtype=int).tolist())
    methods = {method: Matcher(method, rect) for method in METHODS}
    snapshots = []
    mp4 = args.out / f"{short}-geometria.mp4"
    with subprocess.Popen([args.ffmpeg, "-nostdin", "-loglevel", "error", "-y",
                           "-f", "rawvideo", "-pixel_format", "bgr24", "-video_size", "990x594",
                           "-framerate", str(args.hz), "-i", "pipe:0", "-an", "-c:v", "libx264",
                           "-threads", "2", "-crf", "21", "-preset", "fast", "-pix_fmt", "yuv420p",
                           "-movflags", "+faststart", str(mp4)], stdin=subprocess.PIPE) as encoder:
        for pos, item in enumerate(frames):
            pair = raw_pair(session, item.sequence)
            results = {}
            complete = all(image is not None for image in pair)
            pair = tuple(img if img is not None else np.zeros((480, 640), np.uint8) for img in pair)
            for method, matcher in methods.items():
                if not complete:
                    results[method] = (np.zeros(SIZE[::-1], np.uint8), None)
                    continue
                rng = np.random.default_rng(item.sequence)
                wall, cpu = perf_counter(), resource.getrusage(resource.RUSAGE_SELF)
                prepared = rect.prepare(*pair)
                labels, count, plane, _ = matcher.evaluate(pair, prepared, rng)
                labels = rect.original(labels)
                end_wall, end_cpu = perf_counter(), resource.getrusage(resource.RUSAGE_SELF)
                elapsed_cpu = (end_cpu.ru_utime-cpu.ru_utime) + (end_cpu.ru_stime-cpu.ru_stime)
                writer.writerow((short, item.sequence, f"{item.t_s:.4f}", method,
                                 f"{1000*(end_wall-wall):.3f}", f"{1000*elapsed_cpu:.3f}",
                                 count, int(plane is not None),
                                 f"{100*np.mean(labels == 1):.4f}", f"{100*np.mean(labels == 2):.4f}"))
                results[method] = (labels, plane)
            frame = frame_view(pair, results, session.name, item.t_s)
            encoder.stdin.write(frame.tobytes())
            if pos in picks:
                snapshots.append((item.sequence, item.t_s, frame))
        encoder.stdin.close()
        if encoder.wait():
            raise RuntimeError(f"Falló la codificación de {mp4}")
    write_snapshots(sample_dir, snapshots)
    print(f"{short}: {len(frames)} muestras -> {mp4.name}", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--ffmpeg", default="ffmpeg")
    parser.add_argument("--hz", type=float, default=5.)
    benchmark(parser.parse_args())

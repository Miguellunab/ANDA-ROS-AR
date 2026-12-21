"""Compare automatic cues and a hand-seeded floor diagnostic on human-marked patches."""
import argparse
import csv
import json
from pathlib import Path

import cv2 as cv
import numpy as np

from research.multisensor_benchmark.loader import MultisensorSession, SESSIONS
from .benchmark import caption, fit_and_score_rect, overlay, raw_pair
from .geometry import METHODS, H, W, Matcher, SIZE


def rectangle(img, box, color, width):
    x, y, x2, y2 = box
    cv.rectangle(img, (x, y), (x2-1, y2-1), color, width)


def review(dataset, out, patches):
    cv.setNumThreads(1)
    cv.setRNGSeed(712)
    with (out / "parches-revision.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["session", "sequence", "t_s", "region", "method", "plane",
                         "unknown_px", "floor_px", "obstacle_px"])
        for name in SESSIONS:
            short = name.split("_")[1]
            with MultisensorSession(dataset / name) as session:
                index = session.load_stereo_index()
                by_sequence = {m.sequence: m for m in index}
                rect, _ = fit_and_score_rect(session, index)
                matchers = {method: Matcher(method, rect) for method in METHODS}
                for seq_string, annotations in patches[short].items():
                    seq = int(seq_string)
                    pair = raw_pair(session, seq)
                    prepared = rect.prepare(*pair)
                    t = by_sequence[seq].t_s
                    anchor = annotations["anchor"]
                    seed = np.zeros((H, W), np.uint8)
                    if anchor:
                        rectangle(seed, anchor, 255, -1)
                        seed = cv.warpPerspective(seed, rect.left, SIZE, flags=cv.INTER_NEAREST)
                    originals = cv.cvtColor(cv.resize(pair[0], SIZE, interpolation=cv.INTER_AREA), cv.COLOR_GRAY2BGR)
                    marked = originals.copy()
                    if anchor:
                        rectangle(marked, anchor, (220, 200, 70), 1)
                    for region, box in annotations["patches"].items():
                        rectangle(marked, box, (245, 245, 245), 1)
                        caption(marked, region, box[0]+2, box[1]-3, .35)
                    panels = [("L0 / blanco: revision; azul: semilla", marked)]
                    methods = [("SGBM", "SGBM", None), ("BM", "BM", None), ("ORB", "ORB", None)]
                    if anchor:
                        methods += [("SGBM+semilla", "SGBM", seed)]
                    for label, method, mask in methods:
                        cat, _, plane, _ = matchers[method].evaluate(pair, prepared, np.random.default_rng(seq), mask)
                        cat = rect.original(cat)
                        for region, (x, y, x2, y2) in annotations["patches"].items():
                            counts = np.bincount(cat[y:y2, x:x2].ravel(), minlength=3)
                            writer.writerow([short, seq, f"{t:.4f}", region, label, int(plane is not None), *counts])
                        panels.append((label + (" / sin plano" if plane is None else ""), overlay(pair[0], cat)))
                    canvas = np.full((566, 990, 3), (27, 23, 21), np.uint8)
                    caption(canvas, f"{short}  |  t={t:.2f} s  |  Verde: compatible   Naranja: candidato   Gris: desconocido",
                            10, 23)
                    for i, (title, panel) in enumerate(panels):
                        x, y = 10+325*(i % 3), 56+266*(i // 3)
                        caption(canvas, title, x, y-6)
                        canvas[y:y+240, x:x+320] = panel
                    cv.imwrite(str(out / short / f"Revision-{seq}.png"), canvas)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--patches", type=Path, default=Path(__file__).with_name("patches.json"))
    args = parser.parse_args()
    review(args.dataset, args.out, json.loads(args.patches.read_text()))

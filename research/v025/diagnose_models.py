#!/usr/bin/env python3
"""Diagnóstico rápido de los 5 modelos de percepción (landscape vs portrait/letterbox) sobre lab-benchmark-01."""

from pathlib import Path
import sys
import time

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))

from optimization_lab.common import CASES  # noqa: E402
from optimization_lab.evidence import frames  # noqa: E402
from anda_ar_perception.model_registry import resolve_perception_config  # noqa: E402
from anda_ar_perception.segmenter import OnnxSemanticSegmenter, render_segmentation_rgb  # noqa: E402
from anda_ar_perception.taxonomy import CLASS_FLOOR, CLASS_OBSTACLE, CLASS_PERSON, CLASS_WALL  # noqa: E402
from replay_lab.metrics import stamp_ns  # noqa: E402
from cv_bridge import CvBridge  # noqa: E402


def letterbox_segment(segmenter: OnnxSemanticSegmenter, rgb: np.ndarray, floor_thr: float = 0.58):
    """Ejecuta segmentación con letterbox cuadrado/horizontal para preservar proporción vertical."""
    h, w = rgb.shape[:2]
    tw, th = segmenter.input_width, segmenter.input_height
    scale = min(tw / float(w), th / float(h))
    nw = max(1, int(round(w * scale)))
    nh = max(1, int(round(h * scale)))
    resized = cv2.resize(rgb, (nw, nh), interpolation=cv2.INTER_LINEAR)
    canvas = np.zeros((th, tw, 3), dtype=np.uint8)
    x0 = (tw - nw) // 2
    y0 = (th - nh) // 2
    canvas[y0 : y0 + nh, x0 : x0 + nw] = resized

    res = segmenter.segment(canvas, confidence_threshold=0.50, floor_confidence_threshold=floor_thr)
    crop = res.mask[y0 : y0 + nh, x0 : x0 + nw]
    mask = cv2.resize(crop, (w, h), interpolation=cv2.INTER_NEAREST)
    return mask, res.total_ms


def main():
    out_dir = ROOT / ".v025-lab" / "model_diag"
    out_dir.mkdir(parents=True, exist_ok=True)
    bridge = CvBridge()

    bag = CASES / "lab-benchmark-01" / "bag"
    all_msgs = list(frames(bag))
    t0 = stamp_ns(all_msgs[0])
    target_times = [0.0, 5.0, 10.0, 15.0, 20.0, 25.0, 30.0, 35.0, 40.0, 45.0, 48.0, 50.0]
    samples = []
    for ts in target_times:
        msg = min(all_msgs, key=lambda m: abs((stamp_ns(m) - t0) / 1e9 - ts))
        bgr = bridge.imgmsg_to_cv2(msg, "bgr8")
        samples.append((f"lab-{ts:04.1f}s", cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)))

    for extra_case in ("tum-turn", "water-only", "rock-face"):
        ebag = CASES / extra_case / "bag"
        emsgs = list(frames(ebag))
        mid = emsgs[len(emsgs) // 2]
        bgr = bridge.imgmsg_to_cv2(mid, "bgr8")
        samples.append((extra_case, cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)))

    variants = [
        ("segformer_int8_256x192", "segformer_b0_int8", 256, 192, False),
        ("segformer_int8_192x256", "segformer_b0_int8", 192, 256, False),
        ("segformer_int8_192x320", "segformer_b0_int8", 192, 320, False),
        ("segformer_fp32_192x256", "segformer_b0_fp32", 192, 256, False),
        ("topformer_int8_320x256_lb", "topformer_small_int8_qdq", 320, 256, True),
        ("topformer_fp32_320x256_lb", "topformer_small_fp32", 320, 256, True),
        ("seaformer_fp32_320x256_lb", "seaformer_tiny_fp32", 320, 256, True),
        ("seaformer_fp32_320x256_raw", "seaformer_tiny_fp32", 320, 256, False),
    ]

    results = {}
    for vname, model_id, iw, ih, use_lb in variants:
        cfg = resolve_perception_config(
            model_id=model_id,
            input_width=iw,
            input_height=ih,
            intra_op_threads=2,
            confidence_threshold=0.50,
            floor_confidence_threshold=0.58,
        )
        seg = OnnxSemanticSegmenter(config=cfg)
        vis_list = []
        times_ms = []
        lab_floors = []
        neg_floors = []
        for sname, rgb in samples:
            if use_lb and rgb.shape[0] > rgb.shape[1]:
                mask, ms = letterbox_segment(seg, rgb, floor_thr=0.58)
            else:
                res = seg.segment(rgb, confidence_threshold=0.50, floor_confidence_threshold=0.58)
                mask, ms = res.mask, res.total_ms
            times_ms.append(ms)
            flr_pct = 100.0 * float(np.count_nonzero(mask == CLASS_FLOOR)) / float(mask.size)
            if sname.startswith("lab-"):
                lab_floors.append(flr_pct)
            elif sname in ("water-only", "rock-face"):
                neg_floors.append(flr_pct)
            vis_rgb = render_segmentation_rgb(rgb, mask, overlay_alpha=0.55, show_legend=False, show_hud=False)
            vis_bgr = cv2.cvtColor(vis_rgb, cv2.COLOR_RGB2BGR)
            cv2.putText(vis_bgr, f"{sname} flr={flr_pct:.0f}%", (6, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
            vis_list.append(vis_bgr)
        results[vname] = vis_list
        print(
            f"{vname:28s} | mean_ms={np.mean(times_ms):5.1f} | "
            f"lab_floor_mean={np.mean(lab_floors):5.1f}% (min={np.min(lab_floors):4.1f}%) | "
            f"neg_floor_max={np.max(neg_floors):4.1f}%",
            flush=True,
        )

    # Save visual comparison grid for 6 key frames across the variants
    pick_indices = [0, 3, 5, 6, 9, 10]  # 0s, 15s, 25s, 30s, 45s, 48s
    key_variants = [
        "segformer_int8_256x192",
        "segformer_int8_192x256",
        "segformer_fp32_192x256",
        "topformer_int8_320x256_lb",
        "seaformer_fp32_320x256_lb",
    ]
    rows = []
    for idx in pick_indices:
        sname, rgb = samples[idx]
        raw_bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        cv2.putText(raw_bgr, sname, (6, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1, cv2.LINE_AA)
        cols = [cv2.resize(raw_bgr, (216, 384))]
        for vk in key_variants:
            img = cv2.resize(results[vk][idx], (216, 384))
            cv2.putText(img, vk[:22], (6, 376), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 255, 0), 1, cv2.LINE_AA)
            cols.append(img)
        rows.append(np.concatenate(cols, axis=1))
    grid = np.concatenate(rows, axis=0)
    cv2.imwrite(str(out_dir / "models_comparison.png"), grid)
    print("Saved", out_dir / "models_comparison.png")


if __name__ == "__main__":
    main()

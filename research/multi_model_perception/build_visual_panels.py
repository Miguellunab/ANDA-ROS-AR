#!/usr/bin/env python3
"""Genera hojas de contacto compactas (.jpg) comparando los 5 modelos y ablaciones."""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import List, Tuple

import cv2
import numpy as np

THIS_DIR = Path(__file__).resolve().parent
REPO_ROOT = THIS_DIR.parents[1]
WORK_ROOT = REPO_ROOT / ".multi-model-lab"
FIGURES_DIR = THIS_DIR / "outputs" / "figures"

BASELINE_RUNS = [
    ("segformer_b0_int8_256x192_t2", "SegFormer-B0 INT8 (256x192)"),
    ("segformer_b0_fp32_256x192_t2", "SegFormer-B0 FP32 (256x192)"),
    ("topformer_small_int8_qdq_320x256_t2", "TopFormer-S INT8-QDQ (320x256)"),
    ("topformer_small_fp32_320x256_t2", "TopFormer-S FP32 (320x256)"),
    ("seaformer_tiny_fp32_320x256_t2", "SeaFormer-T FP32 (320x256)"),
]


def _fit_width(img: np.ndarray, target_w: int = 1280) -> np.ndarray:
    h, w = img.shape[:2]
    if w == target_w:
        return img
    scale = target_w / float(w)
    return cv2.resize(img, (target_w, max(1, int(round(h * scale)))), interpolation=cv2.INTER_AREA)


def _find_best_common_frame(case_dir: Path, run_ids: List[str]) -> str | None:
    sets = []
    for rid in run_ids:
        kdir = case_dir / rid / rid / "keyframes"
        if not kdir.is_dir():
            return None
        files = {p.name for p in kdir.glob("slot_*.png")} or {p.name for p in kdir.glob("frame_*.png")}
        sets.append(files)
    common = sorted(set.intersection(*sets)) if sets else []
    if not common:
        return None
    return common[len(common) // 2]


def build_stack_sheet(
    rows_spec: List[Tuple[Path, str]],
    title: str,
    out_path: Path,
    target_w: int = 1200,
) -> bool:
    strips: List[np.ndarray] = []
    header = np.zeros((38, target_w, 3), dtype=np.uint8)
    cv2.putText(header, title, (12, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.72, (245, 245, 245), 2, cv2.LINE_AA)
    strips.append(header)

    for img_path, label in rows_spec:
        if not img_path.is_file():
            continue
        img = cv2.imread(str(img_path))
        if img is None:
            continue
        img = _fit_width(img, target_w)
        bar = np.zeros((26, target_w, 3), dtype=np.uint8)
        bar[:] = (28, 28, 32)
        cv2.putText(bar, label, (10, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.56, (120, 235, 160), 1, cv2.LINE_AA)
        strips.append(bar)
        strips.append(img)

    if len(strips) <= 1:
        return False

    canvas = np.vstack(strips)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out_path), canvas, [cv2.IMWRITE_JPEG_QUALITY, 86])
    return True


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--suite", default="baseline")
    args = parser.parse_args()

    FIGURES_DIR.mkdir(parents=True, exist_ok=True)

    if args.suite == "baseline":
        for case in ("tum-floor", "tum-walking", "riverside", "citec", "eth-light"):
            case_dir = WORK_ROOT / "baseline" / case
            if not case_dir.is_dir():
                continue
            run_ids = [r[0] for r in BASELINE_RUNS]
            frame_name = _find_best_common_frame(case_dir, run_ids)
            if frame_name is None:
                continue
            spec = [
                (case_dir / rid / rid / "keyframes" / frame_name, label)
                for rid, label in BASELINE_RUNS
            ]
            out_file = FIGURES_DIR / f"baseline_{case}_{frame_name.replace('.png', '.jpg')}"
            if build_stack_sheet(spec, f"Comparativa 5 Modelos | {case} | {frame_name} (RGB | Mascara IA | AR V0.2.2)", out_file):
                print(f"Panel generado: {out_file}")

            # Para eth-light, si hay trigger_neg_fp_lines en alguno, generar panel adicional
            if case == "eth-light":
                trig_spec = []
                for rid, label in BASELINE_RUNS:
                    p_trig = case_dir / rid / rid / "keyframes" / "trigger_neg_fp_lines.png"
                    p_use = p_trig if p_trig.is_file() else (case_dir / rid / rid / "keyframes" / frame_name)
                    tag = " [FP lineas]" if p_trig.is_file() else " [sin FP]"
                    trig_spec.append((p_use, label + tag))
                out_trig = FIGURES_DIR / "baseline_eth-light_neg_triggers.jpg"
                if build_stack_sheet(trig_spec, "Escena negativa eth-light: falsos positivos de suelo sobre escritorio", out_trig):
                    print(f"Panel generado: {out_trig}")

    elif args.suite == "thresholds":
        for case in ("tum-walking", "eth-light", "tum-floor"):
            case_dir = WORK_ROOT / "thresholds" / case
            if not case_dir.is_dir():
                continue
            pairs = [
                ("segformer_b0_int8_256x192_c050", "SegFormer-B0 INT8 | thr=0.50 (Ref)"),
                ("segformer_b0_int8_256x192_c050_f070", "SegFormer-B0 INT8 | thr=0.50, floor=0.70"),
                ("topformer_small_int8_qdq_320x256_c050", "TopFormer-S INT8-QDQ | thr=0.50"),
                ("topformer_small_int8_qdq_320x256_c050_f070", "TopFormer-S INT8-QDQ | thr=0.50, floor=0.70"),
                ("seaformer_tiny_fp32_320x256_c050", "SeaFormer-T FP32 | thr=0.50"),
                ("seaformer_tiny_fp32_320x256_c050_f070", "SeaFormer-T FP32 | thr=0.50, floor=0.70"),
            ]
            frame_name = _find_best_common_frame(case_dir, [p[0] for p in pairs])
            if frame_name is None:
                continue
            spec = [(case_dir / rid / rid / "keyframes" / frame_name, label) for rid, label in pairs]
            out_file = FIGURES_DIR / f"thresholds_{case}_{frame_name.replace('.png', '.jpg')}"
            if build_stack_sheet(spec, f"Ablacion umbral suelo asimetrico | {case} | {frame_name}", out_file):
                print(f"Panel generado: {out_file}")

    elif args.suite == "tuned":
        for case in ("tum-floor", "tum-walking", "eth-light"):
            case_dir = WORK_ROOT / "tuned" / case
            if not case_dir.is_dir():
                continue
            pairs = [
                ("segformer_b0_int8_256x192_t2_fps10_f060", "SegFormer-B0 INT8 (256x192, floor_thr=0.60)"),
                ("topformer_small_int8_qdq_320x256_t2_fps10_f060", "TopFormer-S INT8-QDQ (320x256, floor_thr=0.60)"),
                ("seaformer_tiny_fp32_384x288_t2_fps10_f060", "SeaFormer-T FP32 (384x288, floor_thr=0.60)"),
            ]
            frame_name = _find_best_common_frame(case_dir, [p[0] for p in pairs])
            if frame_name is None:
                continue
            spec = [(case_dir / rid / rid / "keyframes" / frame_name, label) for rid, label in pairs]
            out_file = FIGURES_DIR / f"tuned_{case}_{frame_name.replace('.png', '.jpg')}"
            if build_stack_sheet(spec, f"Candidatos ajustados (floor_thr=0.60) | {case} | {frame_name}", out_file):
                print(f"Panel generado: {out_file}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())

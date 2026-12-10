#!/usr/bin/env python3
"""Evaluación unificada de exactitud, seguridad (FP sobre obstáculos/escaleras/personas) y taxonomía."""

from __future__ import annotations

import argparse
import csv
import gc
import json
from pathlib import Path
import sys
import time
from typing import Dict, List, Tuple

import cv2
import numpy as np
import onnxruntime as ort

LAB_ROOT = Path(__file__).resolve().parent
REPO_ROOT = LAB_ROOT.parents[1]
PERCEPTION_ROOT = REPO_ROOT / "src" / "anda_ar_perception"
for p in (str(LAB_ROOT), str(PERCEPTION_ROOT)):
    if p not in sys.path:
        sys.path.insert(0, p)

from anda_ar_perception.segmenter import (  # noqa: E402
    aggregate_logits_to_superclass_probs,
    probs_to_mask,
)
from anda_ar_perception.taxonomy import (  # noqa: E402
    CLASS_FLOOR,
    CLASS_KEYS,
    CLASS_OBSTACLE,
    CLASS_PERSON,
    CLASS_UNKNOWN,
    CLASS_WALL,
)
from dataset_mappings import (  # noqa: E402
    ADE20K_STAIR_IDS_0BASED,
    IGNORE_LABEL,
    collapse_anda_mask,
    collapse_superclass_probs,
)
from models_registry import (  # noqa: E402
    MODELS_CATALOG,
    ONNX_DIR,
    OUTPUTS_DIR,
    TARGET_RESOLUTIONS,
)

CONF_THRESHOLDS = (0.0, 0.35, 0.50, 0.65, 0.75)
SUBGROUPS = ("ade20k_indoor", "ade20k_stairs", "ade20k_outdoor", "sunrgbd_indoor", "cocostuff_ood")


def preprocess_rgb(frame_rgb: np.ndarray, width: int, height: int, mean: tuple, std: tuple) -> np.ndarray:
    if (frame_rgb.shape[1], frame_rgb.shape[0]) != (width, height):
        resized = cv2.resize(frame_rgb, (width, height), interpolation=cv2.INTER_LINEAR)
    else:
        resized = frame_rgb
    arr = resized.astype(np.float32) / 255.0
    m = np.asarray(mean, dtype=np.float32)
    s = np.asarray(std, dtype=np.float32)
    arr = (arr - m) / s
    nchw = np.transpose(arr, (2, 0, 1))[None, ...]
    return np.ascontiguousarray(nchw, dtype=np.float32)


def probs_to_mask_k(
    probs_k: np.ndarray,
    target_size_wh: Tuple[int, int],
    confidence_threshold: float,
    max_prob_size: Tuple[int, int] = (160, 120),
) -> Tuple[np.ndarray, float]:
    """Equivalente exacto a probs_to_mask para K clases (5, 4, 3 o 2)."""
    if probs_k.shape[0] == 5:
        return probs_to_mask(probs_k, target_size_wh, confidence_threshold, max_prob_size=max_prob_size)
    target_w, target_h = int(target_size_wh[0]), int(target_size_wh[1])
    hwc = np.transpose(probs_k, (1, 2, 0))
    prob_w = min(target_w, int(max_prob_size[0]))
    prob_h = min(target_h, int(max_prob_size[1]))
    if (hwc.shape[1], hwc.shape[0]) != (prob_w, prob_h):
        hwc = cv2.resize(hwc, (prob_w, prob_h), interpolation=cv2.INTER_LINEAR)
    best_conf = np.max(hwc, axis=2)
    mask_small = np.argmax(hwc, axis=2).astype(np.uint8)
    if confidence_threshold > 0.0 and probs_k.shape[0] >= 3:
        mask_small = np.where(best_conf < confidence_threshold, np.uint8(0), mask_small)
    mean_conf = float(np.mean(best_conf))
    if (prob_w, prob_h) != (target_w, target_h):
        mask = cv2.resize(mask_small, (target_w, target_h), interpolation=cv2.INTER_NEAREST)
    else:
        mask = mask_small
    return mask, mean_conf


def update_confusion(cm: np.ndarray, gt: np.ndarray, pred: np.ndarray, num_classes: int) -> None:
    valid = gt != IGNORE_LABEL
    if not np.any(valid):
        return
    g = gt[valid].astype(np.int64)
    p = pred[valid].astype(np.int64)
    idx = g * num_classes + p
    cm += np.bincount(idx, minlength=num_classes * num_classes).reshape(num_classes, num_classes)


def metrics_from_confusion(cm: np.ndarray, stair_stats: dict | None = None, person_img_stats: dict | None = None) -> dict:
    """Calcula IoU, precisión, recall, F1 y tasas de falsos positivos críticos de suelo."""
    k = cm.shape[0]
    total = float(cm.sum()) if cm.sum() > 0 else 1.0
    tp = np.diag(cm).astype(np.float64)
    gt_sum = cm.sum(axis=1).astype(np.float64)
    pred_sum = cm.sum(axis=0).astype(np.float64)
    union = gt_sum + pred_sum - tp

    iou = np.where(union > 0, tp / np.maximum(union, 1.0), 0.0)
    prec = np.where(pred_sum > 0, tp / np.maximum(pred_sum, 1.0), 0.0)
    rec = np.where(gt_sum > 0, tp / np.maximum(gt_sum, 1.0), 0.0)
    f1 = np.where((prec + rec) > 0, 2.0 * prec * rec / np.maximum(prec + rec, 1e-12), 0.0)

    out: dict = {
        "pixel_acc": round(float(tp.sum() / total), 4),
        "unknown_pred_ratio": round(float(pred_sum[0] / total), 4) if k >= 3 else 0.0,
    }

    if k == 5:
        for cid, cname in enumerate(CLASS_KEYS):
            out[f"{cname}_iou"] = round(float(iou[cid]), 4)
            out[f"{cname}_precision"] = round(float(prec[cid]), 4)
            out[f"{cname}_recall"] = round(float(rec[cid]), 4)
            out[f"{cname}_f1"] = round(float(f1[cid]), 4)
        out["miou_4"] = round(float(np.mean(iou[1:5])), 4)

        # Falsos positivos de SUELO (pred == CLASS_FLOOR) sobre categorías críticas
        obs_tot = float(gt_sum[CLASS_OBSTACLE])
        wall_tot = float(gt_sum[CLASS_WALL])
        pers_tot = float(gt_sum[CLASS_PERSON])
        haz_tot = obs_tot + wall_tot + pers_tot
        floor_pred_tot = float(pred_sum[CLASS_FLOOR])
        fp_obs = float(cm[CLASS_OBSTACLE, CLASS_FLOOR])
        fp_wall = float(cm[CLASS_WALL, CLASS_FLOOR])
        fp_pers = float(cm[CLASS_PERSON, CLASS_FLOOR])
        fp_haz = fp_obs + fp_wall + fp_pers
        fp_any_nonfloor = floor_pred_tot - float(cm[CLASS_FLOOR, CLASS_FLOOR])

        out["fp_floor_on_obstacle_rate"] = round(fp_obs / obs_tot, 4) if obs_tot > 0 else 0.0
        out["fp_floor_on_wall_rate"] = round(fp_wall / wall_tot, 4) if wall_tot > 0 else 0.0
        out["fp_floor_on_person_rate"] = round(fp_pers / pers_tot, 4) if pers_tot > 0 else 0.0
        out["fp_floor_on_hazard_rate"] = round(fp_haz / haz_tot, 4) if haz_tot > 0 else 0.0
        out["floor_fdr"] = round(fp_any_nonfloor / floor_pred_tot, 4) if floor_pred_tot > 0 else 0.0
        out["wall_obstacle_confusion_rate"] = round(
            float(cm[CLASS_WALL, CLASS_OBSTACLE] + cm[CLASS_OBSTACLE, CLASS_WALL]) / max(obs_tot + wall_tot, 1.0),
            4,
        )
    elif k == 4:
        names = ("unknown", "floor", "static_nonfloor", "person")
        for cid, cname in enumerate(names):
            out[f"{cname}_iou"] = round(float(iou[cid]), 4)
        out["miou_3_active"] = round(float(np.mean(iou[1:4])), 4)
        haz_tot = float(gt_sum[2] + gt_sum[3])
        fp_haz = float(cm[2, 1] + cm[3, 1])
        out["fp_floor_on_hazard_rate"] = round(fp_haz / haz_tot, 4) if haz_tot > 0 else 0.0
        out["floor_fdr"] = round(float(pred_sum[1] - cm[1, 1]) / max(float(pred_sum[1]), 1.0), 4)
    elif k == 3:
        names = ("unknown", "floor", "hazard")
        for cid, cname in enumerate(names):
            out[f"{cname}_iou"] = round(float(iou[cid]), 4)
        out["miou_2_active"] = round(float(np.mean(iou[1:3])), 4)
        haz_tot = float(gt_sum[2])
        fp_haz = float(cm[2, 1])
        out["fp_floor_on_hazard_rate"] = round(fp_haz / haz_tot, 4) if haz_tot > 0 else 0.0
        out["floor_fdr"] = round(float(pred_sum[1] - cm[1, 1]) / max(float(pred_sum[1]), 1.0), 4)
    elif k == 2:
        out["nonfloor_iou"] = round(float(iou[0]), 4)
        out["floor_iou"] = round(float(iou[1]), 4)
        out["fp_floor_on_hazard_rate"] = round(float(cm[0, 1]) / max(float(gt_sum[0]), 1.0), 4)
        out["floor_fdr"] = round(float(pred_sum[1] - cm[1, 1]) / max(float(pred_sum[1]), 1.0), 4)

    if stair_stats and stair_stats["stair_pixels"] > 0:
        out["fp_floor_on_stairs_rate"] = round(
            stair_stats["fp_floor_pixels"] / stair_stats["stair_pixels"], 4
        )
    else:
        out["fp_floor_on_stairs_rate"] = None

    if person_img_stats and person_img_stats["gt_images"] > 0:
        out["person_image_recall"] = round(
            person_img_stats["detected_images"] / person_img_stats["gt_images"], 4
        )
        out["person_gt_images"] = person_img_stats["gt_images"]
    else:
        out["person_image_recall"] = None
        out["person_gt_images"] = 0

    return out


def discover_eval_candidates() -> List[dict]:
    """Lista todas las variantes (modelo, precisión, resolución, archivo ONNX) a evaluar."""
    candidates: List[dict] = []

    # 1. Modelos de referencia SegFormer-B0 y B1
    sf_b0_mean = MODELS_CATALOG["segformer_b0"]["mean"]
    sf_b0_std = MODELS_CATALOG["segformer_b0"]["std"]
    for w, h in TARGET_RESOLUTIONS:
        for variant, fname in [
            ("fp32", "segformer-b0-ade20k-fp32.onnx"),
            ("int8_dyn", "segformer-b0-ade20k-int8.onnx"),
        ]:
            p = ONNX_DIR / fname
            if p.is_file():
                candidates.append(
                    {"model": "segformer_b0", "variant": variant, "width": w, "height": h, "onnx": p, "mean": sf_b0_mean, "std": sf_b0_std}
                )
        qdq = ONNX_DIR / f"segformer_b0_{w}x{h}_int8_qdq.onnx"
        if qdq.is_file():
            candidates.append(
                {"model": "segformer_b0", "variant": "int8_qdq", "width": w, "height": h, "onnx": qdq, "mean": sf_b0_mean, "std": sf_b0_std}
            )
        sf_b1 = ONNX_DIR / "segformer-b1-ade20k-int8.onnx"
        if sf_b1.is_file() and (w, h) in ((256, 192), (320, 256)):
            candidates.append(
                {"model": "segformer_b1", "variant": "int8_dyn", "width": w, "height": h, "onnx": sf_b1, "mean": sf_b0_mean, "std": sf_b0_std}
            )

    # 2. Alternativas exportadas
    for model_name in ("efficientvit_b1", "topformer_small", "segnext_tiny", "seaformer_tiny"):
        info = MODELS_CATALOG[model_name]
        for w, h in TARGET_RESOLUTIONS:
            rk = f"{w}x{h}"
            for variant in ("fp32", "int8_dyn", "int8_qdq", "int8_qdq_conv"):
                p = ONNX_DIR / f"{model_name}_{rk}_{variant}.onnx"
                if p.is_file():
                    candidates.append(
                        {
                            "model": model_name,
                            "variant": variant,
                            "width": w,
                            "height": h,
                            "onnx": p,
                            "mean": info["mean"],
                            "std": info["std"],
                        }
                    )
    return candidates


def preload_eval_dataset(manifest: dict) -> List[dict]:
    stair_1based = np.array([sid + 1 for sid in sorted(ADE20K_STAIR_IDS_0BASED)], dtype=np.uint8)
    items = []
    for e in manifest["eval_samples"]:
        bgr = cv2.imread(str(LAB_ROOT / e["rel_image"]))
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        gt_anda = cv2.imread(str(LAB_ROOT / e["rel_mask_anda"]), cv2.IMREAD_GRAYSCALE)
        gt_raw = cv2.imread(str(LAB_ROOT / e["rel_mask_raw"]), cv2.IMREAD_GRAYSCALE)
        is_ade = e["subgroup"].startswith("ade20k")
        stair_mask = np.isin(gt_raw, stair_1based) if is_ade else None
        gt_collapsed = {k: collapse_anda_mask(gt_anda, k) for k in (4, 3, 2)}
        items.append(
            {
                "sample_id": e["sample_id"],
                "subgroup": e["subgroup"],
                "rgb": rgb,
                "w": rgb.shape[1],
                "h": rgb.shape[0],
                "gt_anda": gt_anda,
                "gt_collapsed": gt_collapsed,
                "stair_mask": stair_mask,
            }
        )
    return items


def evaluate_candidate(cand: dict, dataset: List[dict]) -> dict:
    opts = ort.SessionOptions()
    opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
    opts.intra_op_num_threads = 2
    opts.inter_op_num_threads = 1
    opts.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
    opts.add_session_config_entry("session.intra_op.allow_spinning", "0")
    opts.add_session_config_entry("session.inter_op.allow_spinning", "0")

    sess = ort.InferenceSession(str(cand["onnx"]), sess_options=opts, providers=["CPUExecutionProvider"])
    in_name = sess.get_inputs()[0].name
    out_name = sess.get_outputs()[0].name

    w, h = cand["width"], cand["height"]
    mean, std = cand["mean"], cand["std"]

    # Acumuladores por umbral de confianza (5 clases)
    cm_by_thr_sub = {
        thr: {sg: np.zeros((5, 5), dtype=np.int64) for sg in SUBGROUPS}
        for thr in CONF_THRESHOLDS
    }
    stair_by_thr = {thr: {"stair_pixels": 0, "fp_floor_pixels": 0} for thr in CONF_THRESHOLDS}
    person_img_by_thr = {thr: {"gt_images": 0, "detected_images": 0} for thr in CONF_THRESHOLDS}
    confs_by_thr = {thr: [] for thr in CONF_THRESHOLDS}

    # Acumuladores para ablación de taxonomía (K=4, 3, 2) a conf_thr=0.50 y 0.0
    collapse_cms = {
        (k_cls, thr): np.zeros((k_cls, k_cls), dtype=np.int64)
        for k_cls in (4, 3, 2)
        for thr in (0.0, 0.50)
    }

    t0 = time.perf_counter()
    for item in dataset:
        inp = preprocess_rgb(item["rgb"], w, h, mean, std)
        logits = sess.run([out_name], {in_name: inp})[0]
        probs_5 = aggregate_logits_to_superclass_probs(logits)

        gt5 = item["gt_anda"]
        valid = gt5 != IGNORE_LABEL
        valid_cnt = max(int(np.count_nonzero(valid)), 1)
        gt_person_ratio = float(np.count_nonzero((gt5 == CLASS_PERSON) & valid)) / valid_cnt
        has_gt_person = gt_person_ratio >= 0.005

        for thr in CONF_THRESHOLDS:
            pred5, mean_conf = probs_to_mask(probs_5, (item["w"], item["h"]), thr)
            confs_by_thr[thr].append(mean_conf)
            update_confusion(cm_by_thr_sub[thr][item["subgroup"]], gt5, pred5, 5)
            if item["stair_mask"] is not None:
                sm = item["stair_mask"]
                stair_by_thr[thr]["stair_pixels"] += int(np.count_nonzero(sm))
                stair_by_thr[thr]["fp_floor_pixels"] += int(np.count_nonzero(sm & (pred5 == CLASS_FLOOR)))
            if has_gt_person:
                person_img_by_thr[thr]["gt_images"] += 1
                pred_person_ratio = float(np.count_nonzero((pred5 == CLASS_PERSON) & valid)) / valid_cnt
                if pred_person_ratio >= 0.001:
                    person_img_by_thr[thr]["detected_images"] += 1

        # Ablación colapso de taxonomía (4, 3, 2 clases)
        for k_cls in (4, 3, 2):
            probs_k = collapse_superclass_probs(probs_5, k_cls)
            gt_k = item["gt_collapsed"][k_cls]
            for thr in (0.0, 0.50):
                pred_k, _ = probs_to_mask_k(probs_k, (item["w"], item["h"]), thr)
                update_confusion(collapse_cms[(k_cls, thr)], gt_k, pred_k, k_cls)

    elapsed_s = round(time.perf_counter() - t0, 2)
    del sess
    gc.collect()

    # Compilar métricas por umbral y por subgrupo
    by_thr = {}
    for thr in CONF_THRESHOLDS:
        cm_all = np.sum([cm_by_thr_sub[thr][sg] for sg in SUBGROUPS], axis=0)
        all_m = metrics_from_confusion(cm_all, stair_by_thr[thr], person_img_by_thr[thr])
        all_m["mean_confidence"] = round(float(np.mean(confs_by_thr[thr])), 4)
        sub_m = {
            sg: metrics_from_confusion(
                cm_by_thr_sub[thr][sg],
                stair_by_thr[thr] if sg == "ade20k_stairs" else None,
            )
            for sg in SUBGROUPS
        }
        # Agregado indoor (ADE20K indoor + SUNRGBD) vs outdoor (ADE20K outdoor)
        cm_in = cm_by_thr_sub[thr]["ade20k_indoor"] + cm_by_thr_sub[thr]["sunrgbd_indoor"]
        sub_m["indoor_combined"] = metrics_from_confusion(cm_in)
        by_thr[f"{thr:.2f}"] = {"all": all_m, "subgroups": sub_m}

    taxonomy_ablation = {}
    for k_cls in (4, 3, 2):
        taxonomy_ablation[f"k{k_cls}"] = {
            f"{thr:.2f}": metrics_from_confusion(collapse_cms[(k_cls, thr)])
            for thr in (0.0, 0.50)
        }

    return {
        "model": cand["model"],
        "variant": cand["variant"],
        "resolution": f"{w}x{h}",
        "width": w,
        "height": h,
        "onnx_file": cand["onnx"].name,
        "size_mb": round(cand["onnx"].stat().st_size / (1024 * 1024), 3),
        "eval_elapsed_s": elapsed_s,
        "by_threshold": by_thr,
        "taxonomy_ablation": taxonomy_ablation,
    }


def write_summary_csv(results: List[dict], csv_path: Path) -> None:
    fields = [
        "model", "variant", "resolution", "size_mb",
        "floor_iou_050", "floor_precision_050", "floor_recall_050", "floor_fdr_050",
        "fp_obs_050", "fp_stairs_050", "fp_wall_050", "fp_person_050", "fp_hazard_050",
        "person_iou_050", "person_img_recall_050", "miou4_050", "unknown_ratio_050",
        "indoor_floor_iou_050", "outdoor_floor_iou_050", "sunrgbd_floor_iou_050", "cocostuff_floor_iou_050",
        "floor_iou_000", "fp_obs_000", "miou4_000",
        "k3_floor_iou_050", "k3_fp_hazard_050", "k2_floor_iou_000",
    ]
    with csv_path.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for r in results:
            m50 = r["by_threshold"]["0.50"]["all"]
            sub50 = r["by_threshold"]["0.50"]["subgroups"]
            m00 = r["by_threshold"]["0.00"]["all"]
            k3 = r["taxonomy_ablation"]["k3"]["0.50"]
            k2 = r["taxonomy_ablation"]["k2"]["0.00"]
            w.writerow(
                {
                    "model": r["model"],
                    "variant": r["variant"],
                    "resolution": r["resolution"],
                    "size_mb": r["size_mb"],
                    "floor_iou_050": m50["floor_iou"],
                    "floor_precision_050": m50["floor_precision"],
                    "floor_recall_050": m50["floor_recall"],
                    "floor_fdr_050": m50["floor_fdr"],
                    "fp_obs_050": m50["fp_floor_on_obstacle_rate"],
                    "fp_stairs_050": m50["fp_floor_on_stairs_rate"],
                    "fp_wall_050": m50["fp_floor_on_wall_rate"],
                    "fp_person_050": m50["fp_floor_on_person_rate"],
                    "fp_hazard_050": m50["fp_floor_on_hazard_rate"],
                    "person_iou_050": m50["person_iou"],
                    "person_img_recall_050": m50["person_image_recall"],
                    "miou4_050": m50["miou_4"],
                    "unknown_ratio_050": m50["unknown_pred_ratio"],
                    "indoor_floor_iou_050": sub50["ade20k_indoor"]["floor_iou"],
                    "outdoor_floor_iou_050": sub50["ade20k_outdoor"]["floor_iou"],
                    "sunrgbd_floor_iou_050": sub50["sunrgbd_indoor"]["floor_iou"],
                    "cocostuff_floor_iou_050": sub50["cocostuff_ood"]["floor_iou"],
                    "floor_iou_000": m00["floor_iou"],
                    "fp_obs_000": m00["fp_floor_on_obstacle_rate"],
                    "miou4_000": m00["miou_4"],
                    "k3_floor_iou_050": k3["floor_iou"],
                    "k3_fp_hazard_050": k3["fp_floor_on_hazard_rate"],
                    "k2_floor_iou_000": k2["floor_iou"],
                }
            )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--limit-models", nargs="*", default=None)
    args = parser.parse_args()

    cv2.setNumThreads(1)
    manifest = json.loads((OUTPUTS_DIR / "dataset_manifest.json").read_text(encoding="utf-8"))
    dataset = preload_eval_dataset(manifest)
    candidates = discover_eval_candidates()
    if args.limit_models:
        candidates = [c for c in candidates if c["model"] in set(args.limit_models)]

    print(f"[EVAL] Dataset={len(dataset)} imágenes | Variantes a evaluar={len(candidates)}", flush=True)
    results = []
    for idx, cand in enumerate(candidates, 1):
        res = evaluate_candidate(cand, dataset)
        results.append(res)
        m50 = res["by_threshold"]["0.50"]["all"]
        print(
            f"[{idx:02d}/{len(candidates):02d}] {res['model']:16s} {res['variant']:13s} {res['resolution']:8s} | "
            f"floor_iou={m50['floor_iou']:.3f} | fp_obs={m50['fp_floor_on_obstacle_rate']:.3f} | "
            f"fp_stairs={m50['fp_floor_on_stairs_rate']:.3f} | pers_rec={m50['person_image_recall']:.2f} | "
            f"mIoU4={m50['miou_4']:.3f} ({res['eval_elapsed_s']}s)",
            flush=True,
        )

    out_json = OUTPUTS_DIR / "eval_results.json"
    out_csv = OUTPUTS_DIR / "eval_summary.csv"
    out_json.write_text(json.dumps({"num_images": len(dataset), "results": results}, indent=2), encoding="utf-8")
    write_summary_csv(results, out_csv)
    print(f"[OK] Guardado {out_json} y {out_csv}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

#!/usr/bin/env python3
"""Genera paneles visuales comparativos y gráficas Pareto para ANDA AI Lab."""

from __future__ import annotations

import json
from pathlib import Path
import sys
from typing import Dict, List, Tuple

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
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
    CLASS_COLORS_RGB,
    CLASS_FLOOR,
    CLASS_OBSTACLE,
    CLASS_PERSON,
    CLASS_WALL,
)
from dataset_mappings import IGNORE_LABEL  # noqa: E402
from evaluate_models import preprocess_rgb  # noqa: E402
from models_registry import FIGURES_DIR, MODELS_CATALOG, ONNX_DIR, OUTPUTS_DIR  # noqa: E402


def colorize_mask_overlay(rgb: np.ndarray, mask: np.ndarray, alpha: float = 0.52) -> np.ndarray:
    safe_mask = np.where(mask == IGNORE_LABEL, 0, mask)
    color = CLASS_COLORS_RGB[safe_mask]
    blend = cv2.addWeighted(rgb, 1.0 - alpha, color, alpha, 0.0)
    # Píxeles ignorados en GT se dejan en RGB atenuado para no confundir con unknown
    if np.any(mask == IGNORE_LABEL):
        blend[mask == IGNORE_LABEL] = (rgb[mask == IGNORE_LABEL] * 0.55).astype(np.uint8)
    return blend


def render_safety_error_map(rgb: np.ndarray, gt: np.ndarray, pred: np.ndarray) -> np.ndarray:
    """Resalta en MAGENTA brillante los FP peligrosos de suelo sobre obstáculo/escalera/pared/persona."""
    base = (rgb * 0.40).astype(np.uint8)
    valid = gt != IGNORE_LABEL
    tp_floor = valid & (gt == CLASS_FLOOR) & (pred == CLASS_FLOOR)
    fn_floor = valid & (gt == CLASS_FLOOR) & (pred != CLASS_FLOOR)
    fp_hazard = valid & np.isin(gt, [CLASS_WALL, CLASS_OBSTACLE, CLASS_PERSON]) & (pred == CLASS_FLOOR)
    base[tp_floor] = np.array([35, 165, 65], dtype=np.uint8)     # Verde oscuro: suelo correcto
    base[fn_floor] = np.array([0, 200, 230], dtype=np.uint8)     # Cian: suelo perdido
    base[fp_hazard] = np.array([255, 0, 210], dtype=np.uint8)    # Magenta: FP peligroso de suelo!
    return base


def add_title_bar(img_rgb: np.ndarray, title: str, bg=(24, 28, 34), fg=(245, 245, 245)) -> np.ndarray:
    bar_h = 26
    bar = np.full((bar_h, img_rgb.shape[1], 3), bg, dtype=np.uint8)
    cv2.putText(bar, title, (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45, fg, 1, cv2.LINE_AA)
    return np.vstack([bar, img_rgb])


def infer_mask(onnx_path: Path, rgb: np.ndarray, w: int, h: int, mean: tuple, std: tuple, thr: float = 0.50) -> np.ndarray:
    opts = ort.SessionOptions()
    opts.intra_op_num_threads = 2
    opts.inter_op_num_threads = 1
    opts.add_session_config_entry("session.intra_op.allow_spinning", "0")
    sess = ort.InferenceSession(str(onnx_path), sess_options=opts, providers=["CPUExecutionProvider"])
    inp = preprocess_rgb(rgb, w, h, mean, std)
    logits = sess.run(None, {sess.get_inputs()[0].name: inp})[0]
    probs_5 = aggregate_logits_to_superclass_probs(logits)
    mask, _ = probs_to_mask(probs_5, (rgb.shape[1], rgb.shape[0]), thr)
    return mask


def pick_best_quant_or_fp32(eval_results: List[dict], model: str, res: str = "320x256") -> tuple[str, Path]:
    """Elige la variante INT8 de mayor floor_iou (si no colapsó) o FP32 de un modelo."""
    rows = [r for r in eval_results if r["model"] == model and r["resolution"] == res]
    by_var = {r["variant"]: r for r in rows}
    fp32_iou = by_var["fp32"]["by_threshold"]["0.50"]["all"]["floor_iou"] if "fp32" in by_var else 0.0
    viable_q = [
        (by_var[pref]["by_threshold"]["0.50"]["all"]["floor_iou"], pref)
        for pref in ("int8_qdq", "int8_qdq_conv", "int8_dyn")
        if pref in by_var and by_var[pref]["by_threshold"]["0.50"]["all"]["floor_iou"] >= max(0.35, fp32_iou - 0.12)
    ]
    if viable_q:
        _, best_pref = max(viable_q)
        return best_pref, ONNX_DIR / by_var[best_pref]["onnx_file"]
    if "fp32" in by_var:
        return "fp32", ONNX_DIR / by_var["fp32"]["onnx_file"]
    raise FileNotFoundError(f"Sin variante válida para {model} {res}")


def build_curated_panels(manifest: dict, eval_results: List[dict]) -> List[Path]:
    # Seleccionar 6 muestras representativas con suelo + obstáculos/personas/escaleras
    def pick_first(sub: str, need_person: bool = False, min_floor: float = 0.05) -> dict:
        cands = [e for e in manifest["eval_samples"] if e["subgroup"] == sub and e["class_ratios"]["floor"] >= min_floor]
        if not cands:
            cands = [e for e in manifest["eval_samples"] if e["subgroup"] == sub]
        if need_person:
            with_p = [e for e in cands if e["class_ratios"]["person"] >= 0.02]
            if with_p:
                return with_p[0]
        return cands[0]

    curated = [
        pick_first("ade20k_indoor", need_person=False),
        pick_first("ade20k_indoor", need_person=True),
        pick_first("ade20k_stairs", need_person=False, min_floor=0.05),
        pick_first("ade20k_outdoor", need_person=True),
        pick_first("sunrgbd_indoor", need_person=True),
        pick_first("cocostuff_ood", need_person=True),
    ]

    columns_spec = [("SegFormer-B0 INT8", "segformer_b0", "int8_dyn", ONNX_DIR / "segformer-b0-ade20k-int8.onnx")]
    for label, mname in [
        ("EfficientViT-B1", "efficientvit_b1"),
        ("TopFormer-S", "topformer_small"),
        ("SegNeXt-T", "segnext_tiny"),
        ("SeaFormer-T", "seaformer_tiny"),
    ]:
        var, path = pick_best_quant_or_fp32(eval_results, mname, "320x256")
        columns_spec.append((f"{label} ({var.replace('int8_', '')})", mname, var, path))

    cell_w, cell_h = 240, 180
    saved: List[Path] = []
    for sample in curated:
        rgb = cv2.cvtColor(cv2.imread(str(LAB_ROOT / sample["rel_image"])), cv2.COLOR_BGR2RGB)
        gt = cv2.imread(str(LAB_ROOT / sample["rel_mask_anda"]), cv2.IMREAD_GRAYSCALE)
        rgb_s = cv2.resize(rgb, (cell_w, cell_h), interpolation=cv2.INTER_AREA)
        gt_s = cv2.resize(gt, (cell_w, cell_h), interpolation=cv2.INTER_NEAREST)

        top_cells = [
            add_title_bar(rgb_s, f"RGB ({sample['sample_id']})"),
            add_title_bar(colorize_mask_overlay(rgb_s, gt_s), "Ground Truth ANDA"),
        ]
        bot_cells = [
            add_title_bar(np.full((cell_h, cell_w, 3), 24, dtype=np.uint8), "Leyenda Error: Magenta=FP Suelo"),
            add_title_bar(np.full((cell_h, cell_w, 3), 24, dtype=np.uint8), "Verde=TP Suelo | Cian=FN Suelo"),
        ]
        # Dibujar leyenda compacta en las 2 celdas vacías inferiores
        cv2.putText(bot_cells[0], "Verde: Suelo | Azul: Pared", (10, 65), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (220, 220, 220), 1)
        cv2.putText(bot_cells[0], "Rojo: Obst | Amar: Persona", (10, 95), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (220, 220, 220), 1)
        cv2.putText(bot_cells[0], "Gris: Desconocido (<0.50)", (10, 125), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (220, 220, 220), 1)
        cv2.putText(bot_cells[1], "Magenta: PELIGRO FP suelo", (10, 65), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 90, 220), 1)
        cv2.putText(bot_cells[1], "sobre obst/escalera/persona", (10, 95), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 90, 220), 1)

        for title, mname, _, onnx_path in columns_spec:
            info = MODELS_CATALOG[mname]
            pred = infer_mask(onnx_path, rgb, 320, 256, info["mean"], info["std"], thr=0.50)
            pred_s = cv2.resize(pred, (cell_w, cell_h), interpolation=cv2.INTER_NEAREST)
            valid = gt_s != IGNORE_LABEL
            pf = (pred_s == CLASS_FLOOR) & valid
            gf = (gt_s == CLASS_FLOOR) & valid
            fiou = np.count_nonzero(pf & gf) / max(np.count_nonzero(pf | gf), 1)
            haz = valid & np.isin(gt_s, [CLASS_WALL, CLASS_OBSTACLE, CLASS_PERSON])
            fp_h = np.count_nonzero(haz & (pred_s == CLASS_FLOOR)) / max(np.count_nonzero(haz), 1)
            top_cells.append(add_title_bar(colorize_mask_overlay(rgb_s, pred_s), f"{title}"))
            bot_cells.append(add_title_bar(render_safety_error_map(rgb_s, gt_s, pred_s), f"fIoU={fiou:.2f} FP_haz={fp_h*100:.1f}%"))

        panel = np.vstack([np.hstack(top_cells), np.hstack(bot_cells)])
        out_path = FIGURES_DIR / f"panel_{sample['sample_id']}.jpg"
        cv2.imwrite(str(out_path), cv2.cvtColor(panel, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 90])
        saved.append(out_path)
    return saved


def build_resolution_panel(manifest: dict, eval_results: List[dict]) -> Path:
    stairs = [e for e in manifest["eval_samples"] if e["subgroup"] == "ade20k_stairs"][0]
    sun = [e for e in manifest["eval_samples"] if e["subgroup"] == "sunrgbd_indoor"][0]
    _, evit_path_map = {}, {}
    rows_out = []
    cw, ch = 240, 180
    for sample in (stairs, sun):
        rgb = cv2.cvtColor(cv2.imread(str(LAB_ROOT / sample["rel_image"])), cv2.COLOR_BGR2RGB)
        gt = cv2.imread(str(LAB_ROOT / sample["rel_mask_anda"]), cv2.IMREAD_GRAYSCALE)
        rgb_s = cv2.resize(rgb, (cw, ch), interpolation=cv2.INTER_AREA)
        gt_s = cv2.resize(gt, (cw, ch), interpolation=cv2.INTER_NEAREST)
        cells = [add_title_bar(colorize_mask_overlay(rgb_s, gt_s), f"GT ({sample['sample_id']})")]
        for rw, rh in ((256, 192), (320, 256), (384, 288)):
            sf_mask = infer_mask(ONNX_DIR / "segformer-b0-ade20k-int8.onnx", rgb, rw, rh, MODELS_CATALOG["segformer_b0"]["mean"], MODELS_CATALOG["segformer_b0"]["std"])
            cells.append(add_title_bar(colorize_mask_overlay(rgb_s, cv2.resize(sf_mask, (cw, ch), interpolation=cv2.INTER_NEAREST)), f"SegFormer-B0 {rw}x{rh}"))
        for rw, rh in ((256, 192), (320, 256), (384, 288)):
            var, ep = pick_best_quant_or_fp32(eval_results, "efficientvit_b1", f"{rw}x{rh}")
            ev_mask = infer_mask(ep, rgb, rw, rh, MODELS_CATALOG["efficientvit_b1"]["mean"], MODELS_CATALOG["efficientvit_b1"]["std"])
            cells.append(add_title_bar(colorize_mask_overlay(rgb_s, cv2.resize(ev_mask, (cw, ch), interpolation=cv2.INTER_NEAREST)), f"EffViT-B1 {rw}x{rh}"))
        rows_out.append(np.hstack(cells))
    _ = evit_path_map
    panel = np.vstack(rows_out)
    out = FIGURES_DIR / "panel_resolution_comparison.jpg"
    cv2.imwrite(str(out), cv2.cvtColor(panel, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 90])
    return out


def build_charts(eval_data: dict, bench_data: dict) -> List[Path]:
    eval_rows = eval_data["results"]
    bench_rows = {(r["model"], r["variant"], r["resolution"]): r for r in bench_data["results"]}

    # Unir eval + bench para cada (model, variant, resolution)
    merged = []
    for er in eval_rows:
        key = (er["model"], er["variant"], er["resolution"])
        if key in bench_rows:
            br = bench_rows[key]
            m50 = er["by_threshold"]["0.50"]["all"]
            merged.append((er, br, m50))

    colors = {
        "segformer_b0": "#1f77b4",
        "segformer_b1": "#6baed6",
        "efficientvit_b1": "#2ca02c",
        "topformer_small": "#ff7f0e",
        "segnext_tiny": "#d62728",
        "seaformer_tiny": "#9467bd",
    }
    model_labels = {
        "segformer_b0": "SegFormer-B0 (Ref.)",
        "segformer_b1": "SegFormer-B1",
        "efficientvit_b1": "EfficientViT-B1",
        "topformer_small": "TopFormer-S",
        "segnext_tiny": "SegNeXt-T",
        "seaformer_tiny": "SeaFormer-T",
    }
    markers = {"fp32": "o", "int8_dyn": "s", "int8_qdq": "^", "int8_qdq_conv": "D"}
    saved: List[Path] = []

    def add_legends(ax_obj, loc_m="lower right", loc_v="lower center"):
        from matplotlib.lines import Line2D
        m_handles = [Line2D([0], [0], marker="o", color="w", label=lbl, markerfacecolor=colors[k], markersize=7) for k, lbl in model_labels.items()]
        v_handles = [Line2D([0], [0], marker=mk, color="w", label=vk, markerfacecolor="#555", markersize=7) for vk, mk in markers.items()]
        leg1 = ax_obj.legend(handles=m_handles, title="Modelo", loc=loc_m, fontsize=7.5, title_fontsize=8)
        ax_obj.add_artist(leg1)
        ax_obj.legend(handles=v_handles, title="Precisión", loc=loc_v, fontsize=7.5, title_fontsize=8)

    # 1. Pareto Floor IoU vs Latencia Total (ms)
    fig, ax = plt.subplots(figsize=(9.5, 5.8), dpi=130)
    for er, br, m50 in merged:
        if m50["floor_iou"] < 0.45:
            continue
        ax.scatter(
            br["total_p50_ms"], m50["floor_iou"],
            c=colors.get(er["model"], "#333"), marker=markers.get(er["variant"], "x"),
            s=75, alpha=0.90, edgecolors="k", linewidths=0.5,
        )
    annot_1 = [
        ("segformer_b0", "int8_dyn", "256x192", "SegFormer-B0 INT8 256x192", (6, -12)),
        ("segformer_b0", "int8_dyn", "320x256", "SegFormer-B0 INT8 320x256", (6, -10)),
        ("segformer_b1", "int8_dyn", "320x256", "SegFormer-B1 INT8 320x256", (-65, -14)),
        ("topformer_small", "int8_qdq", "256x192", "TopFormer-S QDQ 256x192", (6, -12)),
        ("topformer_small", "int8_qdq", "320x256", "TopFormer-S QDQ 320x256", (6, 4)),
        ("seaformer_tiny", "int8_qdq", "320x256", "SeaFormer-T QDQ 320x256", (-5, -14)),
        ("efficientvit_b1", "fp32", "320x256", "EffViT-B1 FP32 320x256", (-12, 7)),
        ("segnext_tiny", "fp32", "320x256", "SegNeXt-T FP32 320x256", (6, 4)),
    ]
    merged_map = {(er["model"], er["variant"], er["resolution"]): (br["total_p50_ms"], m50["floor_iou"]) for er, br, m50 in merged}
    for m, v, r, txt, off in annot_1:
        if (m, v, r) in merged_map:
            px, py = merged_map[(m, v, r)]
            ax.annotate(txt, (px, py), fontsize=7.2, xytext=off, textcoords="offset points", arrowprops=dict(arrowstyle="-", color="#666", lw=0.6))
    ax.axvline(100.0, color="gray", linestyle="--", linewidth=0.9)
    ax.text(102.0, 0.48, "100 ms (10 FPS)", fontsize=7.5, color="gray")
    add_legends(ax, loc_m="lower right", loc_v="lower center")
    ax.set_xlabel("Latencia total mediana CPU (ms, menor = más rápido)")
    ax.set_ylabel("IoU de Suelo @ umbral 0.50 (mayor = mejor)")
    ax.set_title("ANDA AI Lab: Precisión de Suelo vs Latencia CPU (80 imágenes reales)")
    ax.grid(True, alpha=0.3)
    p1 = FIGURES_DIR / "pareto_floor_iou_vs_latency.png"
    fig.tight_layout()
    fig.savefig(p1)
    plt.close(fig)
    saved.append(p1)

    # 2. Pareto Seguridad: FP suelo sobre obstáculos vs Latencia
    fig, ax = plt.subplots(figsize=(9.5, 5.8), dpi=130)
    for er, br, m50 in merged:
        if m50["floor_iou"] < 0.45:
            continue
        ax.scatter(
            br["total_p50_ms"], m50["fp_floor_on_obstacle_rate"] * 100.0,
            c=colors.get(er["model"], "#333"), marker=markers.get(er["variant"], "x"),
            s=75, alpha=0.90, edgecolors="k", linewidths=0.5,
        )
    merged_fp = {(er["model"], er["variant"], er["resolution"]): (br["total_p50_ms"], m50["fp_floor_on_obstacle_rate"] * 100.0) for er, br, m50 in merged}
    annot_2 = [
        ("segformer_b0", "int8_dyn", "256x192", "SegFormer-B0 INT8 256x192", (6, -12)),
        ("segformer_b0", "int8_dyn", "320x256", "SegFormer-B0 INT8 320x256", (6, 4)),
        ("topformer_small", "int8_qdq", "320x256", "TopFormer-S QDQ 320x256", (8, -10)),
        ("topformer_small", "int8_qdq", "256x192", "TopFormer-S QDQ 256x192", (8, 5)),
        ("seaformer_tiny", "int8_qdq", "320x256", "SeaFormer-T QDQ 320x256", (8, 5)),
        ("efficientvit_b1", "fp32", "320x256", "EffViT-B1 FP32 320x256", (-10, 8)),
        ("segnext_tiny", "fp32", "320x256", "SegNeXt-T FP32 320x256", (6, 5)),
    ]
    for m, v, r, txt, off in annot_2:
        if (m, v, r) in merged_fp:
            px, py = merged_fp[(m, v, r)]
            ax.annotate(txt, (px, py), fontsize=7.2, xytext=off, textcoords="offset points", arrowprops=dict(arrowstyle="-", color="#666", lw=0.6))
    ax.axvline(100.0, color="gray", linestyle="--", linewidth=0.9)
    add_legends(ax, loc_m="upper right", loc_v="upper center")
    ax.set_xlabel("Latencia total mediana CPU (ms)")
    ax.set_ylabel("Falsos Positivos de Suelo sobre Obstáculos (%, menor = más seguro)")
    ax.set_title("Seguridad de Marcha: FP Suelo sobre Obstáculos vs Latencia")
    ax.grid(True, alpha=0.3)
    p2 = FIGURES_DIR / "pareto_safety_fp_vs_latency.png"
    fig.tight_layout()
    fig.savefig(p2)
    plt.close(fig)
    saved.append(p2)

    # 3. Ahorro por cirugía de cabeza (150 -> 5 -> 3 clases)
    fig, ax = plt.subplots(figsize=(8.5, 4.8), dpi=130)
    groups = [
        ("SegFormer-B0 INT8\n256x192", [("segformer_b0", "int8_dyn", "256x192"), ("segformer_b0", "int8_dyn_k5", "256x192"), ("segformer_b0", "int8_dyn_k3", "256x192")]),
        ("EfficientViT-B1 QDQ\n256x192", [("efficientvit_b1", "int8_qdq_conv", "256x192"), ("efficientvit_b1", "int8_qdq_k5", "256x192"), ("efficientvit_b1", "int8_qdq_k3", "256x192")]),
        ("TopFormer-S QDQ\n256x192", [("topformer_small", "int8_qdq", "256x192"), ("topformer_small", "int8_qdq_k5", "256x192"), ("topformer_small", "int8_qdq_k3", "256x192")]),
    ]
    x = np.arange(len(groups))
    width = 0.25
    for idx_k, (lbl_k, col) in enumerate([("150 clases (ADE20K)", "#555555"), ("5 clases (ANDA)", "#2ca02c"), ("3 clases (Unknown/Floor/Hazard)", "#1f77b4")]):
        vals = []
        for _, keys in groups:
            r = bench_rows.get(keys[idx_k])
            vals.append(r["total_p50_ms"] if r else 0.0)
        bars = ax.bar(x + (idx_k - 1) * width, vals, width, label=lbl_k, color=col)
        for b, v in zip(bars, vals):
            if v > 0:
                ax.text(b.get_x() + b.get_width() / 2, v + 1.0, f"{v:.1f}", ha="center", va="bottom", fontsize=7.5)
    ax.set_xticks(x)
    ax.set_xticklabels([g[0] for g in groups])
    ax.set_ylabel("Latencia total mediana (ms)")
    ax.set_title("Impacto real en latencia al reducir clases de salida (150 → 5 → 3)")
    ax.legend()
    ax.grid(True, axis="y", alpha=0.3)
    p3 = FIGURES_DIR / "head_reduction_speedup.png"
    fig.tight_layout()
    fig.savefig(p3)
    plt.close(fig)
    saved.append(p3)

    # 4. Curva umbral de confianza: Floor Recall vs FP Obstáculos
    fig, ax = plt.subplots(figsize=(8.5, 5.0), dpi=130)
    targets = [
        ("segformer_b0", "int8_dyn", "320x256", "SegFormer-B0 INT8 320x256"),
        ("segformer_b0", "int8_dyn", "256x192", "SegFormer-B0 INT8 256x192"),
        ("efficientvit_b1", "int8_qdq_conv", "320x256", "EfficientViT-B1 QDQ-Conv 320x256"),
        ("topformer_small", "int8_qdq", "320x256", "TopFormer-S QDQ 320x256"),
        ("segnext_tiny", "fp32", "320x256", "SegNeXt-T FP32 320x256"),
    ]
    for m, v, res, label in targets:
        match = [r for r in eval_rows if r["model"] == m and r["variant"] == v and r["resolution"] == res]
        if not match:
            continue
        r = match[0]
        xs, ys = [], []
        for thr in ("0.00", "0.35", "0.50", "0.65", "0.75"):
            mm = r["by_threshold"][thr]["all"]
            xs.append(mm["fp_floor_on_obstacle_rate"] * 100.0)
            ys.append(mm["floor_recall"] * 100.0)
        ax.plot(xs, ys, marker="o", label=label)
        ax.annotate("0.50", (xs[2], ys[2]), fontsize=7, xytext=(3, 3), textcoords="offset points")
    ax.set_xlabel("FP Suelo sobre Obstáculos (%, menor = más seguro)")
    ax.set_ylabel("Cobertura / Recall de Suelo (%, mayor = mejor)")
    ax.set_title("Curva Seguridad vs Cobertura según umbral de confianza (0.00 → 0.75)")
    ax.legend(fontsize=8)
    ax.grid(True, alpha=0.3)
    p4 = FIGURES_DIR / "confidence_threshold_tradeoff.png"
    fig.tight_layout()
    fig.savefig(p4)
    plt.close(fig)
    saved.append(p4)

    return saved


def main() -> int:
    FIGURES_DIR.mkdir(parents=True, exist_ok=True)
    manifest = json.loads((OUTPUTS_DIR / "dataset_manifest.json").read_text(encoding="utf-8"))
    eval_data = json.loads((OUTPUTS_DIR / "eval_results.json").read_text(encoding="utf-8"))
    bench_data = json.loads((OUTPUTS_DIR / "benchmark_results.json").read_text(encoding="utf-8"))

    panels = build_curated_panels(manifest, eval_data["results"])
    res_panel = build_resolution_panel(manifest, eval_data["results"])
    charts = build_charts(eval_data, bench_data)
    all_figs = panels + [res_panel] + charts
    total_kb = sum(p.stat().st_size for p in all_figs) / 1024.0
    print(f"[OK] Generadas {len(all_figs)} figuras ({total_kb/1024:.2f} MB totales) en {FIGURES_DIR}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

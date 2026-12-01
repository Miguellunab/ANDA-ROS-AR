"""Motor de segmentación semántica local sobre ONNX Runtime CPU (sin dependencia de ROS)."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import time
from typing import Dict, Optional, Tuple

import cv2
import numpy as np
import onnxruntime as ort

from anda_ar_perception.taxonomy import (
    CLASS_COLORS_BGR,
    CLASS_COLORS_RGB,
    CLASS_KEYS,
    CLASS_LABELS_ES,
    CLASS_UNKNOWN,
    NUM_ANDA_CLASSES,
    SUPERCLASS_MATRIX,
)

IMAGENET_MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32)
IMAGENET_STD = np.array([0.229, 0.224, 0.225], dtype=np.float32)
_NORM_SCALE = (1.0 / (255.0 * IMAGENET_STD)).astype(np.float32)
_NORM_BIAS = (IMAGENET_MEAN / IMAGENET_STD).astype(np.float32)


@dataclass(frozen=True)
class SegmentationResult:
    """Resultado de segmentación para un fotograma."""

    mask: np.ndarray
    mean_confidence: float
    class_ratios: Dict[str, float]
    preprocess_ms: float
    inference_ms: float
    postprocess_ms: float
    total_ms: float


def aggregate_logits_to_superclass_probs(
    logits: np.ndarray,
    superclass_matrix: np.ndarray = SUPERCLASS_MATRIX,
) -> np.ndarray:
    """Convierte logits [C_ade, h, w] (o [1, C_ade, h, w]) en probabilidades [5, h, w]."""
    if logits.ndim == 4:
        logits = logits[0]
    if logits.ndim != 3:
        raise ValueError(f"Se esperaba tensor 3D/4D de logits, recibido shape={logits.shape}")

    c_ade, h_out, w_out = logits.shape
    if c_ade != superclass_matrix.shape[1]:
        raise ValueError(
            f"Número de clases del modelo ({c_ade}) != esperado ({superclass_matrix.shape[1]})"
        )

    logits_2d = np.asarray(logits, dtype=np.float32).reshape(c_ade, -1)
    max_logits = np.max(logits_2d, axis=0, keepdims=True)
    shifted = logits_2d - max_logits
    np.exp(shifted, out=shifted)
    shifted /= np.sum(shifted, axis=0, keepdims=True)
    probs_5 = superclass_matrix @ shifted
    return probs_5.reshape(NUM_ANDA_CLASSES, h_out, w_out)


def probs_to_mask(
    probs_5: np.ndarray,
    target_size_wh: Tuple[int, int],
    confidence_threshold: float,
    max_prob_size: Tuple[int, int] = (160, 120),
) -> Tuple[np.ndarray, float]:
    """Reescala probabilidades [5, h, w] a (w, h) y aplica umbral de confianza."""
    target_w, target_h = int(target_size_wh[0]), int(target_size_wh[1])
    hwc = np.transpose(probs_5, (1, 2, 0))
    prob_w = min(target_w, int(max_prob_size[0]))
    prob_h = min(target_h, int(max_prob_size[1]))

    if (hwc.shape[1], hwc.shape[0]) != (prob_w, prob_h):
        hwc = cv2.resize(hwc, (prob_w, prob_h), interpolation=cv2.INTER_LINEAR)

    best_conf = np.max(hwc, axis=2)
    mask_small = np.argmax(hwc, axis=2).astype(np.uint8)
    if confidence_threshold > 0.0:
        mask_small = np.where(best_conf < confidence_threshold, np.uint8(CLASS_UNKNOWN), mask_small)
    mean_conf = float(np.mean(best_conf))

    if (prob_w, prob_h) != (target_w, target_h):
        mask = cv2.resize(mask_small, (target_w, target_h), interpolation=cv2.INTER_NEAREST)
    else:
        mask = mask_small
    return mask, mean_conf


def compute_class_ratios(mask: np.ndarray) -> Dict[str, float]:
    """Calcula la fracción de píxeles [0..1] de cada una de las 5 clases."""
    counts = np.bincount(mask.ravel(), minlength=NUM_ANDA_CLASSES)
    total = float(mask.size) if mask.size > 0 else 1.0
    return {key: round(float(counts[idx]) / total, 4) for idx, key in enumerate(CLASS_KEYS)}


def render_segmentation_rgb(
    frame_rgb: np.ndarray,
    mask: np.ndarray,
    overlay_alpha: float = 0.55,
    mirror: bool = False,
    show_legend: bool = True,
    show_hud: bool = True,
    hud_lines: Optional[Tuple[str, ...]] = None,
) -> np.ndarray:
    """Compone máscara de color sobre RGB, aplica espejo visual opcional y dibuja leyenda/HUD."""
    alpha = float(np.clip(overlay_alpha, 0.0, 1.0))
    color_rgb = CLASS_COLORS_RGB[mask]

    if alpha >= 0.999:
        vis_rgb = color_rgb.copy()
    elif alpha <= 0.001:
        vis_rgb = frame_rgb.copy()
    else:
        vis_rgb = cv2.addWeighted(frame_rgb, 1.0 - alpha, color_rgb, alpha, 0.0)

    if mirror:
        vis_rgb = cv2.flip(vis_rgb, 1)

    if not show_legend and not (show_hud and hud_lines):
        return vis_rgb

    vis_bgr = cv2.cvtColor(vis_rgb, cv2.COLOR_RGB2BGR)
    h_img, w_img = vis_bgr.shape[:2]

    if show_hud and hud_lines:
        box_w = min(w_img - 16, 360)
        box_h = 18 + 18 * len(hud_lines)
        panel = vis_bgr[8 : 8 + box_h, 8 : 8 + box_w]
        dark = np.zeros_like(panel)
        vis_bgr[8 : 8 + box_h, 8 : 8 + box_w] = cv2.addWeighted(panel, 0.35, dark, 0.65, 0.0)
        for i, line in enumerate(hud_lines):
            cv2.putText(
                vis_bgr,
                line,
                (16, 26 + i * 18),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.48,
                (245, 245, 245),
                1,
                cv2.LINE_AA,
            )

    if show_legend:
        legend_w = 175
        legend_h = 12 + 18 * NUM_ANDA_CLASSES
        x0 = max(8, w_img - legend_w - 8)
        y0 = max(8, h_img - legend_h - 8)
        roi = vis_bgr[y0 : y0 + legend_h, x0 : x0 + legend_w]
        dark = np.zeros_like(roi)
        vis_bgr[y0 : y0 + legend_h, x0 : x0 + legend_w] = cv2.addWeighted(roi, 0.35, dark, 0.65, 0.0)
        for idx, label in enumerate(CLASS_LABELS_ES):
            cy = y0 + 18 + idx * 18
            bgr = tuple(int(c) for c in CLASS_COLORS_BGR[idx])
            cv2.rectangle(vis_bgr, (x0 + 8, cy - 10), (x0 + 20, cy + 2), bgr, -1)
            cv2.rectangle(vis_bgr, (x0 + 8, cy - 10), (x0 + 20, cy + 2), (230, 230, 230), 1)
            cv2.putText(
                vis_bgr,
                label,
                (x0 + 26, cy),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.43,
                (245, 245, 245),
                1,
                cv2.LINE_AA,
            )

    return cv2.cvtColor(vis_bgr, cv2.COLOR_BGR2RGB)


class SegFormerSegmenter:
    """Segmentador SegFormer/ADE20K sobre ONNX Runtime CPU con agregación de 5 clases."""

    def __init__(
        self,
        model_path: str | Path,
        input_width: int = 320,
        input_height: int = 256,
        intra_op_threads: int = 4,
    ) -> None:
        self.model_path = Path(model_path)
        if not self.model_path.is_file():
            raise FileNotFoundError(
                f"No se encontró el modelo ONNX en {self.model_path}. Ejecuta './scripts/anda download-model'."
            )

        self.input_width = int(input_width)
        self.input_height = int(input_height)
        self.intra_op_threads = int(intra_op_threads)
        self._ema_probs: Optional[np.ndarray] = None

        opts = ort.SessionOptions()
        opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
        opts.enable_mem_pattern = True
        opts.enable_cpu_mem_arena = True
        opts.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
        opts.add_session_config_entry("session.intra_op.allow_spinning", "0")
        opts.add_session_config_entry("session.inter_op.allow_spinning", "0")
        if self.intra_op_threads > 0:
            opts.intra_op_num_threads = self.intra_op_threads
        opts.inter_op_num_threads = 1

        self.session = ort.InferenceSession(
            str(self.model_path),
            sess_options=opts,
            providers=["CPUExecutionProvider"],
        )
        self.input_name = self.session.get_inputs()[0].name
        self.output_name = self.session.get_outputs()[0].name

    def reset_temporal_state(self) -> None:
        self._ema_probs = None

    def preprocess(self, frame_rgb: np.ndarray) -> np.ndarray:
        """Preprocesa imagen RGB uint8 a tensor NCHW float32 normalizado."""
        if (frame_rgb.shape[1], frame_rgb.shape[0]) != (self.input_width, self.input_height):
            resized = cv2.resize(
                frame_rgb,
                (self.input_width, self.input_height),
                interpolation=cv2.INTER_LINEAR,
            )
        else:
            resized = frame_rgb

        arr = resized.astype(np.float32)
        arr *= _NORM_SCALE
        arr -= _NORM_BIAS
        nchw = np.transpose(arr, (2, 0, 1))[None, ...]
        return np.ascontiguousarray(nchw, dtype=np.float32)

    def segment(
        self,
        frame_rgb: np.ndarray,
        confidence_threshold: float = 0.50,
        temporal_alpha: float = 0.0,
    ) -> SegmentationResult:
        """Ejecuta segmentación completa y devuelve máscara 0..4 al tamaño original del frame."""
        t0 = time.perf_counter()
        tensor = self.preprocess(frame_rgb)
        t1 = time.perf_counter()

        logits = self.session.run([self.output_name], {self.input_name: tensor})[0]
        t2 = time.perf_counter()

        probs_5 = aggregate_logits_to_superclass_probs(logits)
        alpha = float(np.clip(temporal_alpha, 0.0, 0.9))
        if alpha > 0.0 and self._ema_probs is not None and self._ema_probs.shape == probs_5.shape:
            probs_5 = alpha * self._ema_probs + (1.0 - alpha) * probs_5
        if alpha > 0.0:
            self._ema_probs = probs_5
        else:
            self._ema_probs = None

        orig_h, orig_w = frame_rgb.shape[:2]
        mask, mean_conf = probs_to_mask(probs_5, (orig_w, orig_h), float(confidence_threshold))
        ratio_src = mask[::4, ::4] if orig_w > 160 and orig_h > 120 else mask
        ratios = compute_class_ratios(ratio_src)
        t3 = time.perf_counter()

        return SegmentationResult(
            mask=mask,
            mean_confidence=mean_conf,
            class_ratios=ratios,
            preprocess_ms=(t1 - t0) * 1000.0,
            inference_ms=(t2 - t1) * 1000.0,
            postprocess_ms=(t3 - t2) * 1000.0,
            total_ms=(t3 - t0) * 1000.0,
        )

"""Motor de segmentación semántica multi-modelo sobre ONNX Runtime CPU (sin dependencia de ROS)."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
import time
from typing import Dict, Optional, Tuple

import cv2
import numpy as np
import onnxruntime as ort

from anda_ar_perception.model_registry import (
    BUILTIN_MODEL_SPECS,
    DEFAULT_MODEL_ID,
    PerceptionModelSpec,
    PerceptionRuntimeConfig,
    PostprocessConfig,
    PreprocessConfig,
    infer_model_spec_from_path,
)
from anda_ar_perception.taxonomy import (
    ADE20K_ELEVATED_SURFACE_INDEX,
    ADE20K_ROCK_MOUNTAIN_INDEX,
    ADE20K_SAND_EARTH_INDEX,
    ADE20K_SAND_ID,
    ADE20K_WATER_INDEX,
    CLASS_COLORS_BGR,
    CLASS_COLORS_RGB,
    CLASS_FLOOR,
    CLASS_KEYS,
    CLASS_LABELS_ES,
    CLASS_OBSTACLE,
    CLASS_UNKNOWN,
    NUM_ANDA_CLASSES,
    SUPERCLASS_MATRIX,
)

IMAGENET_MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32)
IMAGENET_STD = np.array([0.229, 0.224, 0.225], dtype=np.float32)

_INTERP_FLAGS = {
    "linear": cv2.INTER_LINEAR,
    "area": cv2.INTER_AREA,
    "nearest": cv2.INTER_NEAREST,
}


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
    model_id: str = ""
    architecture: str = ""
    precision: str = ""
    input_width: int = 0
    input_height: int = 0


def aggregate_logits_with_safety_probs(
    logits: np.ndarray,
    superclass_matrix: np.ndarray = SUPERCLASS_MATRIX,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Convierte logits [C_ade, h, w] en (probs_5, water, elevated, sand, sand_earth, rock_mtn)."""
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
    probs_5 = (superclass_matrix @ shifted).reshape(NUM_ANDA_CLASSES, h_out, w_out)
    water_probs = np.sum(shifted[ADE20K_WATER_INDEX, :], axis=0).reshape(h_out, w_out)
    elevated_probs = np.sum(shifted[ADE20K_ELEVATED_SURFACE_INDEX, :], axis=0).reshape(h_out, w_out)
    sand_probs = shifted[ADE20K_SAND_ID, :].reshape(h_out, w_out)
    sand_earth_probs = np.sum(shifted[ADE20K_SAND_EARTH_INDEX, :], axis=0).reshape(h_out, w_out)
    rock_mtn_probs = np.sum(shifted[ADE20K_ROCK_MOUNTAIN_INDEX, :], axis=0).reshape(h_out, w_out)
    return probs_5, water_probs, elevated_probs, sand_probs, sand_earth_probs, rock_mtn_probs


def aggregate_logits_with_veto_probs(
    logits: np.ndarray,
    superclass_matrix: np.ndarray = SUPERCLASS_MATRIX,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Convierte logits [C_ade, h, w] en (probs_5, water_probs, elevated_surface_probs)."""
    probs_5, water_probs, elevated_probs, _, _, _ = aggregate_logits_with_safety_probs(
        logits, superclass_matrix=superclass_matrix
    )
    return probs_5, water_probs, elevated_probs


def aggregate_logits_to_superclass_probs(
    logits: np.ndarray,
    superclass_matrix: np.ndarray = SUPERCLASS_MATRIX,
) -> np.ndarray:
    """Convierte logits [C_ade, h, w] (o [1, C_ade, h, w]) en probabilidades [5, h, w]."""
    probs_5, _, _, _, _, _ = aggregate_logits_with_safety_probs(logits, superclass_matrix=superclass_matrix)
    return probs_5


def probs_to_mask(
    probs_5: np.ndarray,
    target_size_wh: Tuple[int, int],
    confidence_threshold: float,
    max_prob_size: Tuple[int, int] = (160, 120),
    floor_confidence_threshold: float = 0.0,
    water_probs: Optional[np.ndarray] = None,
    elevated_probs: Optional[np.ndarray] = None,
    frame_luma_u8: Optional[np.ndarray] = None,
    water_veto_threshold: float = 0.24,
    elevated_veto_threshold: float = 0.22,
    min_floor_luma: int = 16,
    sand_probs: Optional[np.ndarray] = None,
    sand_earth_probs: Optional[np.ndarray] = None,
    rock_mtn_probs: Optional[np.ndarray] = None,
) -> Tuple[np.ndarray, float]:
    """Reescala probabilidades [5, h, w] a (w, h) y aplica umbrales y vetos de seguridad de suelo."""
    target_w, target_h = int(target_size_wh[0]), int(target_size_wh[1])
    hwc = np.transpose(probs_5, (1, 2, 0))
    max_pw, max_ph = int(max_prob_size[0]), int(max_prob_size[1])
    if target_h > target_w and max_pw > max_ph:
        max_pw, max_ph = max_ph, max_pw
    elif target_w > target_h and max_ph > max_pw:
        max_pw, max_ph = max_ph, max_pw
    prob_w = min(target_w, max_pw)
    prob_h = min(target_h, max_ph)

    if (hwc.shape[1], hwc.shape[0]) != (prob_w, prob_h):
        hwc = cv2.resize(hwc, (prob_w, prob_h), interpolation=cv2.INTER_LINEAR)

    best_conf = np.max(hwc, axis=2)
    mask_small = np.argmax(hwc, axis=2).astype(np.uint8)
    conf_thr = float(confidence_threshold)
    if conf_thr > 0.0:
        mask_small = np.where(best_conf < conf_thr, np.uint8(CLASS_UNKNOWN), mask_small)

    floor_thr = float(floor_confidence_threshold)
    if floor_thr > 0.0 and floor_thr > conf_thr:
        floor_probs = hwc[:, :, CLASS_FLOOR]
        mask_small = np.where(
            (mask_small == CLASS_FLOOR) & (floor_probs < floor_thr),
            np.uint8(CLASS_UNKNOWN),
            mask_small,
        )

    wp = None
    if water_probs is not None and float(water_veto_threshold) > 0.0:
        wp = (
            cv2.resize(water_probs, (prob_w, prob_h), interpolation=cv2.INTER_LINEAR)
            if (water_probs.shape[1], water_probs.shape[0]) != (prob_w, prob_h)
            else water_probs
        )
        mask_small = np.where(
            (mask_small == CLASS_FLOOR) & (wp >= float(water_veto_threshold)),
            np.uint8(CLASS_UNKNOWN),
            mask_small,
        )

    if sand_earth_probs is not None:
        sep = (
            cv2.resize(sand_earth_probs, (prob_w, prob_h), interpolation=cv2.INTER_LINEAR)
            if (sand_earth_probs.shape[1], sand_earth_probs.shape[0]) != (prob_w, prob_h)
            else sand_earth_probs
        )
        has_water_ctx = wp is not None and float(np.mean(wp)) >= 0.020
        if has_water_ctx:
            mask_small = np.where(
                (mask_small == CLASS_FLOOR) & (sep >= 0.22),
                np.uint8(CLASS_UNKNOWN),
                mask_small,
            )

    if elevated_probs is not None and float(elevated_veto_threshold) > 0.0:
        ep = (
            cv2.resize(elevated_probs, (prob_w, prob_h), interpolation=cv2.INTER_LINEAR)
            if (elevated_probs.shape[1], elevated_probs.shape[0]) != (prob_w, prob_h)
            else elevated_probs
        )
        mask_small = np.where(
            (mask_small == CLASS_FLOOR) & (ep >= float(elevated_veto_threshold)),
            np.uint8(CLASS_OBSTACLE),
            mask_small,
        )

    if frame_luma_u8 is not None and int(min_floor_luma) > 0:
        luma = (
            cv2.resize(frame_luma_u8, (prob_w, prob_h), interpolation=cv2.INTER_AREA)
            if (frame_luma_u8.shape[1], frame_luma_u8.shape[0]) != (prob_w, prob_h)
            else frame_luma_u8
        )
        mask_small = np.where(
            (mask_small == CLASS_FLOOR) & (luma < int(min_floor_luma)),
            np.uint8(CLASS_UNKNOWN),
            mask_small,
        )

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
        box_w = min(w_img - 16, 390)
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
                0.46,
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


class OnnxSemanticSegmenter:
    """Segmentador semántico configurable multi-arquitectura sobre ONNX Runtime CPU."""

    def __init__(
        self,
        model_path: Optional[str | Path] = None,
        input_width: int = 0,
        input_height: int = 0,
        intra_op_threads: int = 4,
        *,
        config: Optional[PerceptionRuntimeConfig] = None,
        spec: Optional[PerceptionModelSpec] = None,
        preprocess: Optional[PreprocessConfig] = None,
        postprocess: Optional[PostprocessConfig] = None,
    ) -> None:
        if config is not None:
            self.spec = config.spec
            self.model_path = Path(config.model_path)
            self.input_width = int(config.input_width)
            self.input_height = int(config.input_height)
            self.intra_op_threads = int(config.intra_op_threads)
            self.preprocess_cfg = config.preprocess
            self.postprocess_cfg = config.postprocess
        else:
            if model_path is None:
                raise ValueError("Debes proporcionar 'config' o 'model_path'.")
            self.model_path = Path(model_path)
            inferred = spec or infer_model_spec_from_path(self.model_path) or BUILTIN_MODEL_SPECS[DEFAULT_MODEL_ID]
            self.spec = inferred
            self.input_width = int(input_width) if int(input_width) > 0 else inferred.default_width
            self.input_height = int(input_height) if int(input_height) > 0 else inferred.default_height
            self.intra_op_threads = int(intra_op_threads)
            self.preprocess_cfg = preprocess or inferred.preprocess
            self.postprocess_cfg = postprocess or inferred.postprocess_defaults

        if not self.model_path.is_file():
            raise FileNotFoundError(
                f"No se encontró el modelo ONNX en {self.model_path}. Ejecuta './scripts/anda download-model' "
                "o configura 'models_dir' / 'ANDA_MODELS_DIR'."
            )

        self._ema_probs: Optional[np.ndarray] = None
        mean = np.asarray(self.preprocess_cfg.mean, dtype=np.float32)
        std = np.asarray(self.preprocess_cfg.std, dtype=np.float32)
        self._norm_scale = (float(self.preprocess_cfg.scale) / std).astype(np.float32)
        self._norm_bias = (mean / std).astype(np.float32)
        self._interp_flag = _INTERP_FLAGS[self.preprocess_cfg.resize_interpolation]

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
        input_meta = self.session.get_inputs()[0]
        output_meta = self.session.get_outputs()[0]
        self.input_name = input_meta.name
        self.output_name = output_meta.name

        self._validate_onnx_io(input_meta.shape, output_meta.shape)

    def _validate_onnx_io(self, in_shape: list, out_shape: list) -> None:
        if len(in_shape) == 4:
            onnx_c, onnx_h, onnx_w = in_shape[1], in_shape[2], in_shape[3]
            if isinstance(onnx_c, int) and onnx_c != 3:
                raise ValueError(f"El modelo ONNX espera {onnx_c} canales de entrada; se requieren 3 (RGB/BGR).")
            if isinstance(onnx_h, int) and isinstance(onnx_w, int):
                if (onnx_w, onnx_h) != (self.input_width, self.input_height):
                    raise ValueError(
                        f"El modelo estático '{self.model_path.name}' espera entrada {onnx_w}x{onnx_h}, "
                        f"pero se configuró {self.input_width}x{self.input_height}."
                    )
        if len(out_shape) == 4:
            onnx_classes = out_shape[1]
            expected_classes = self.postprocess_cfg.num_model_classes
            if isinstance(onnx_classes, int) and onnx_classes != expected_classes:
                raise ValueError(
                    f"El modelo '{self.model_path.name}' produce {onnx_classes} clases, pero se requieren "
                    f"{expected_classes} (ADE20K completo; cabezas reducidas no habilitadas)."
                )

    def reset_temporal_state(self) -> None:
        self._ema_probs = None

    def _effective_input_size(self, orig_w: int, orig_h: int) -> Tuple[int, int]:
        """Adapta orientación de entrada cuando el modelo es dinámico y la imagen es vertical."""
        if self.spec.dynamic_input:
            if orig_h > orig_w and self.input_width > self.input_height:
                return self.input_height, self.input_width
            if orig_w > orig_h and self.input_height > self.input_width:
                return self.input_height, self.input_width
        return self.input_width, self.input_height

    def preprocess(self, frame_rgb: np.ndarray, target_size_wh: Optional[Tuple[int, int]] = None) -> np.ndarray:
        """Preprocesa imagen RGB uint8 según la configuración de la arquitectura a NCHW float32."""
        eff_w, eff_h = target_size_wh or self._effective_input_size(frame_rgb.shape[1], frame_rgb.shape[0])
        if (frame_rgb.shape[1], frame_rgb.shape[0]) != (eff_w, eff_h):
            resized = cv2.resize(
                frame_rgb,
                (eff_w, eff_h),
                interpolation=self._interp_flag,
            )
        else:
            resized = frame_rgb

        if self.preprocess_cfg.color_order == "bgr":
            resized = resized[..., ::-1]

        arr = resized.astype(np.float32)
        arr *= self._norm_scale
        arr -= self._norm_bias
        nchw = np.transpose(arr, (2, 0, 1))[None, ...]
        return np.ascontiguousarray(nchw, dtype=np.float32)

    def segment(
        self,
        frame_rgb: np.ndarray,
        confidence_threshold: Optional[float] = None,
        temporal_alpha: Optional[float] = None,
        floor_confidence_threshold: Optional[float] = None,
    ) -> SegmentationResult:
        """Ejecuta segmentación completa y devuelve máscara 0..4 al tamaño original del frame."""
        conf_thr = (
            float(self.postprocess_cfg.confidence_threshold)
            if confidence_threshold is None
            else float(confidence_threshold)
        )
        floor_thr = (
            float(self.postprocess_cfg.floor_confidence_threshold)
            if floor_confidence_threshold is None
            else float(floor_confidence_threshold)
        )
        raw_alpha = (
            float(self.postprocess_cfg.temporal_alpha)
            if temporal_alpha is None
            else float(temporal_alpha)
        )

        orig_h, orig_w = frame_rgb.shape[:2]
        eff_w, eff_h = self._effective_input_size(orig_w, orig_h)
        t0 = time.perf_counter()
        tensor = self.preprocess(frame_rgb, target_size_wh=(eff_w, eff_h))
        t1 = time.perf_counter()

        logits = self.session.run([self.output_name], {self.input_name: tensor})[0]
        t2 = time.perf_counter()

        probs_5, water_probs, elevated_probs, sand_probs, sand_earth_probs, rock_mtn_probs = (
            aggregate_logits_with_safety_probs(logits)
        )
        alpha = float(np.clip(raw_alpha, 0.0, 0.9))
        if alpha > 0.0 and self._ema_probs is not None and self._ema_probs.shape == probs_5.shape:
            probs_5 = alpha * self._ema_probs + (1.0 - alpha) * probs_5
        if alpha > 0.0:
            self._ema_probs = probs_5
        else:
            self._ema_probs = None

        frame_luma_u8 = cv2.cvtColor(frame_rgb, cv2.COLOR_RGB2GRAY) if frame_rgb.ndim == 3 else frame_rgb
        mask, mean_conf = probs_to_mask(
            probs_5,
            (orig_w, orig_h),
            conf_thr,
            max_prob_size=(self.postprocess_cfg.max_prob_width, self.postprocess_cfg.max_prob_height),
            floor_confidence_threshold=floor_thr,
            water_probs=water_probs,
            elevated_probs=elevated_probs,
            frame_luma_u8=frame_luma_u8,
            sand_probs=sand_probs,
            sand_earth_probs=sand_earth_probs,
            rock_mtn_probs=rock_mtn_probs,
        )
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
            model_id=self.spec.model_id,
            architecture=self.spec.architecture,
            precision=self.spec.precision,
            input_width=eff_w,
            input_height=eff_h,
        )


class SegFormerSegmenter(OnnxSemanticSegmenter):
    """Alias retrocompatible de OnnxSemanticSegmenter para scripts y pruebas existentes."""

    def __init__(
        self,
        model_path: str | Path,
        input_width: int = 320,
        input_height: int = 256,
        intra_op_threads: int = 4,
    ) -> None:
        super().__init__(
            model_path=model_path,
            input_width=input_width,
            input_height=input_height,
            intra_op_threads=intra_op_threads,
        )

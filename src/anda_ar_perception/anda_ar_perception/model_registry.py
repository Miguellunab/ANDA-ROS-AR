"""Registro de modelos, preprocesamiento, posprocesamiento y carga de configuración para anda_ar_perception."""

from __future__ import annotations

from dataclasses import dataclass, replace
import json
import os
from pathlib import Path
import re
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

import yaml

from anda_ar_perception.taxonomy import NUM_ADE20K_CLASSES

IMAGENET_MEAN: Tuple[float, float, float] = (0.485, 0.456, 0.406)
IMAGENET_STD: Tuple[float, float, float] = (0.229, 0.224, 0.225)

PADDLESEG_MEAN: Tuple[float, float, float] = (0.5, 0.5, 0.5)
PADDLESEG_STD: Tuple[float, float, float] = (0.5, 0.5, 0.5)

DEFAULT_MODEL_ID = "segformer_b0_int8"
SUPPORTED_COLOR_ORDERS = frozenset({"rgb", "bgr"})
SUPPORTED_INTERPOLATIONS = frozenset({"linear", "area", "nearest"})
SUPPORTED_NORMALIZATIONS = frozenset({"imagenet", "paddleseg", "custom"})

_TOP_LEVEL_CONFIG_KEYS = frozenset(
    {
        "schema_version",
        "model_id",
        "model_path",
        "models_dir",
        "input_width",
        "input_height",
        "intra_op_threads",
        "target_fps",
        "preprocess",
        "postprocess",
        "description",
        "notes",
    }
)
_PREPROCESS_CONFIG_KEYS = frozenset(
    {"color_order", "resize_interpolation", "scale", "mean", "std", "normalization"}
)
_POSTPROCESS_CONFIG_KEYS = frozenset(
    {
        "num_model_classes",
        "taxonomy",
        "max_prob_width",
        "max_prob_height",
        "confidence_threshold",
        "floor_confidence_threshold",
        "temporal_alpha",
    }
)


@dataclass(frozen=True)
class PreprocessConfig:
    """Parámetros de preprocesamiento por arquitectura."""

    color_order: str = "rgb"
    resize_interpolation: str = "linear"
    scale: float = 1.0 / 255.0
    mean: Tuple[float, float, float] = IMAGENET_MEAN
    std: Tuple[float, float, float] = IMAGENET_STD
    normalization: str = "imagenet"

    def __post_init__(self) -> None:
        if self.color_order not in SUPPORTED_COLOR_ORDERS:
            raise ValueError(
                f"color_order inválido: {self.color_order!r}. Usa {sorted(SUPPORTED_COLOR_ORDERS)}."
            )
        if self.resize_interpolation not in SUPPORTED_INTERPOLATIONS:
            raise ValueError(
                f"resize_interpolation inválido: {self.resize_interpolation!r}. "
                f"Usa {sorted(SUPPORTED_INTERPOLATIONS)}."
            )
        if self.normalization not in SUPPORTED_NORMALIZATIONS:
            raise ValueError(
                f"normalization inválido: {self.normalization!r}. Usa {sorted(SUPPORTED_NORMALIZATIONS)}."
            )
        if float(self.scale) <= 0.0:
            raise ValueError(f"scale debe ser > 0, recibido {self.scale}.")
        if len(self.mean) != 3 or len(self.std) != 3:
            raise ValueError("mean y std deben tener exactamente 3 canales.")
        if any(float(v) <= 0.0 for v in self.std):
            raise ValueError(f"Todos los valores de std deben ser > 0, recibido {self.std}.")


@dataclass(frozen=True)
class PostprocessConfig:
    """Parámetros de posprocesamiento sobre logits ADE20K y agregación 5 clases."""

    num_model_classes: int = NUM_ADE20K_CLASSES
    taxonomy: str = "ade20k_5class"
    max_prob_width: int = 160
    max_prob_height: int = 120
    confidence_threshold: float = 0.50
    floor_confidence_threshold: float = 0.0
    temporal_alpha: float = 0.0

    def __post_init__(self) -> None:
        if int(self.num_model_classes) != NUM_ADE20K_CLASSES:
            raise ValueError(
                f"Solo se admiten modelos ADE20K de {NUM_ADE20K_CLASSES} clases (no cabezas reducidas); "
                f"recibido num_model_classes={self.num_model_classes}."
            )
        if self.taxonomy != "ade20k_5class":
            raise ValueError(
                f"Solo se admite la taxonomía 'ade20k_5class'; recibido {self.taxonomy!r}."
            )
        if int(self.max_prob_width) <= 0 or int(self.max_prob_height) <= 0:
            raise ValueError(
                f"max_prob_width/height deben ser > 0, recibido {self.max_prob_width}x{self.max_prob_height}."
            )
        if not (0.0 <= float(self.confidence_threshold) < 1.0):
            raise ValueError(
                f"confidence_threshold debe estar en [0.0, 1.0), recibido {self.confidence_threshold}."
            )
        if not (0.0 <= float(self.floor_confidence_threshold) < 1.0):
            raise ValueError(
                "floor_confidence_threshold debe estar en [0.0, 1.0), "
                f"recibido {self.floor_confidence_threshold}."
            )
        if not (0.0 <= float(self.temporal_alpha) <= 0.9):
            raise ValueError(
                f"temporal_alpha debe estar en [0.0, 0.9], recibido {self.temporal_alpha}."
            )


@dataclass(frozen=True)
class PerceptionModelSpec:
    """Especificación inmutable de una variante de modelo de segmentación."""

    model_id: str
    display_name: str
    architecture: str
    precision: str
    dynamic_input: bool
    default_width: int
    default_height: int
    supported_resolutions: Tuple[Tuple[int, int], ...]
    output_stride: int
    filename_template: str
    preprocess: PreprocessConfig
    postprocess_defaults: PostprocessConfig
    license_note: str


@dataclass(frozen=True)
class PerceptionRuntimeConfig:
    """Configuración final resuelta para instanciar OnnxSemanticSegmenter y PerceptionNode."""

    spec: PerceptionModelSpec
    model_path: Path
    input_width: int
    input_height: int
    intra_op_threads: int
    target_fps: float
    preprocess: PreprocessConfig
    postprocess: PostprocessConfig
    config_file: Optional[Path] = None


_DEFAULT_POSTPROCESS = PostprocessConfig()

BUILTIN_MODEL_SPECS: Dict[str, PerceptionModelSpec] = {
    "segformer_b0_int8": PerceptionModelSpec(
        model_id="segformer_b0_int8",
        display_name="SegFormer-B0 INT8 (Referencia)",
        architecture="segformer_b0",
        precision="int8_dyn",
        dynamic_input=True,
        default_width=256,
        default_height=192,
        supported_resolutions=(),
        output_stride=4,
        filename_template="segformer-b0-ade20k-int8.onnx",
        preprocess=PreprocessConfig(
            color_order="rgb",
            resize_interpolation="linear",
            scale=1.0 / 255.0,
            mean=IMAGENET_MEAN,
            std=IMAGENET_STD,
            normalization="imagenet",
        ),
        postprocess_defaults=_DEFAULT_POSTPROCESS,
        license_note="NVIDIA Source Code License for SegFormer (solo investigación/no comercial)",
    ),
    "segformer_b0_fp32": PerceptionModelSpec(
        model_id="segformer_b0_fp32",
        display_name="SegFormer-B0 FP32",
        architecture="segformer_b0",
        precision="fp32",
        dynamic_input=True,
        default_width=256,
        default_height=192,
        supported_resolutions=(),
        output_stride=4,
        filename_template="segformer-b0-ade20k-fp32.onnx",
        preprocess=PreprocessConfig(
            color_order="rgb",
            resize_interpolation="linear",
            scale=1.0 / 255.0,
            mean=IMAGENET_MEAN,
            std=IMAGENET_STD,
            normalization="imagenet",
        ),
        postprocess_defaults=_DEFAULT_POSTPROCESS,
        license_note="NVIDIA Source Code License for SegFormer (solo investigación/no comercial)",
    ),
    "topformer_small_int8_qdq": PerceptionModelSpec(
        model_id="topformer_small_int8_qdq",
        display_name="TopFormer-Small INT8-QDQ",
        architecture="topformer_small",
        precision="int8_qdq",
        dynamic_input=False,
        default_width=320,
        default_height=256,
        supported_resolutions=((256, 192), (320, 256), (384, 288)),
        output_stride=8,
        filename_template="topformer_small_{width}x{height}_int8_qdq.onnx",
        preprocess=PreprocessConfig(
            color_order="rgb",
            resize_interpolation="linear",
            scale=1.0 / 255.0,
            mean=IMAGENET_MEAN,
            std=IMAGENET_STD,
            normalization="imagenet",
        ),
        postprocess_defaults=_DEFAULT_POSTPROCESS,
        license_note="Apache-2.0 (TopFormer/PaddleSeg; pesos entrenados en ADE20K)",
    ),
    "topformer_small_fp32": PerceptionModelSpec(
        model_id="topformer_small_fp32",
        display_name="TopFormer-Small FP32",
        architecture="topformer_small",
        precision="fp32",
        dynamic_input=False,
        default_width=320,
        default_height=256,
        supported_resolutions=((256, 192), (320, 256), (384, 288)),
        output_stride=8,
        filename_template="topformer_small_{width}x{height}_fp32.onnx",
        preprocess=PreprocessConfig(
            color_order="rgb",
            resize_interpolation="linear",
            scale=1.0 / 255.0,
            mean=IMAGENET_MEAN,
            std=IMAGENET_STD,
            normalization="imagenet",
        ),
        postprocess_defaults=_DEFAULT_POSTPROCESS,
        license_note="Apache-2.0 (TopFormer/PaddleSeg; pesos entrenados en ADE20K)",
    ),
    "seaformer_tiny_fp32": PerceptionModelSpec(
        model_id="seaformer_tiny_fp32",
        display_name="SeaFormer-Tiny FP32",
        architecture="seaformer_tiny",
        precision="fp32",
        dynamic_input=False,
        default_width=320,
        default_height=256,
        supported_resolutions=((256, 192), (320, 256), (384, 288)),
        output_stride=8,
        filename_template="seaformer_tiny_{width}x{height}_fp32.onnx",
        preprocess=PreprocessConfig(
            color_order="rgb",
            resize_interpolation="linear",
            scale=1.0 / 255.0,
            mean=PADDLESEG_MEAN,
            std=PADDLESEG_STD,
            normalization="paddleseg",
        ),
        postprocess_defaults=_DEFAULT_POSTPROCESS,
        license_note="Apache-2.0 en PaddleSeg; repo origen sin licencia explícita (ADE20K)",
    ),
    "segnext_tiny_fp32": PerceptionModelSpec(
        model_id="segnext_tiny_fp32",
        display_name="SegNeXt-Tiny FP32",
        architecture="segnext_tiny",
        precision="fp32",
        dynamic_input=False,
        default_width=256,
        default_height=192,
        supported_resolutions=((256, 192), (320, 256), (384, 288)),
        output_stride=8,
        filename_template="segnext_tiny_{width}x{height}_fp32.onnx",
        preprocess=PreprocessConfig(
            color_order="rgb",
            resize_interpolation="linear",
            scale=1.0 / 255.0,
            mean=IMAGENET_MEAN,
            std=IMAGENET_STD,
            normalization="imagenet",
        ),
        postprocess_defaults=_DEFAULT_POSTPROCESS,
        license_note="Apache-2.0 (SegNeXt/MMSegmentation; pesos entrenados en ADE20K)",
    ),
}


def get_model_spec(model_id: str) -> PerceptionModelSpec:
    """Devuelve la especificación registrada o lanza ValueError si no existe."""
    key = str(model_id).strip()
    if key not in BUILTIN_MODEL_SPECS:
        raise ValueError(
            f"model_id desconocido: {model_id!r}. Modelos disponibles: {sorted(BUILTIN_MODEL_SPECS)}."
        )
    return BUILTIN_MODEL_SPECS[key]


def list_model_ids() -> Tuple[str, ...]:
    """Lista ordenada de identificadores soportados."""
    return tuple(BUILTIN_MODEL_SPECS.keys())


def infer_model_spec_from_path(model_path: str | Path) -> Optional[PerceptionModelSpec]:
    """Infiere la especificación por nombre de archivo ONNX si coincide con los artefactos conocidos."""
    name = Path(model_path).name.lower()
    if not name:
        return None
    if re.search(r"(^|[_-])k[35]([_.-]|$)", name):
        raise ValueError(
            f"El archivo '{Path(model_path).name}' parece una cabeza reducida (k3/k5), "
            "que no está habilitada en esta fase. Usa modelos completos de 150 clases."
        )
    if "segformer-b0" in name or "segformer_b0" in name:
        if "fp32" in name:
            return BUILTIN_MODEL_SPECS["segformer_b0_fp32"]
        if "int8" in name:
            return BUILTIN_MODEL_SPECS["segformer_b0_int8"]
    if "topformer_small" in name or "topformer-small" in name:
        if "int8_qdq" in name and "conv" not in name:
            return BUILTIN_MODEL_SPECS["topformer_small_int8_qdq"]
        if "fp32" in name:
            return BUILTIN_MODEL_SPECS["topformer_small_fp32"]
    if "seaformer_tiny" in name or "seaformer-tiny" in name:
        if "fp32" in name:
            return BUILTIN_MODEL_SPECS["seaformer_tiny_fp32"]
    if "segnext_tiny" in name or "segnext-tiny" in name or "segnext" in name:
        if "fp32" in name:
            return BUILTIN_MODEL_SPECS["segnext_tiny_fp32"]
    return None


def load_config_file(path: str | Path) -> Dict[str, Any]:
    """Carga y valida un archivo de configuración YAML o JSON (schema_version: 1)."""
    cfg_path = Path(path)
    if not cfg_path.is_file():
        raise FileNotFoundError(f"No se encontró el archivo de configuración de percepción: {cfg_path}")

    raw_text = cfg_path.read_text(encoding="utf-8")
    suffix = cfg_path.suffix.lower()
    if suffix == ".json":
        data = json.loads(raw_text)
    elif suffix in {".yaml", ".yml"}:
        data = yaml.safe_load(raw_text)
    else:
        raise ValueError(f"Formato de configuración no soportado ({suffix}): usa .yaml, .yml o .json.")

    if not isinstance(data, dict):
        raise ValueError(f"El archivo {cfg_path} debe contener un objeto/diccionario en la raíz.")

    unknown_top = set(data.keys()) - _TOP_LEVEL_CONFIG_KEYS
    if unknown_top:
        raise ValueError(f"Claves desconocidas en {cfg_path}: {sorted(unknown_top)}")

    schema_version = data.get("schema_version")
    if schema_version != 1:
        raise ValueError(
            f"schema_version inválido o ausente en {cfg_path}: esperado 1, recibido {schema_version!r}."
        )

    if "preprocess" in data and data["preprocess"] is not None:
        if not isinstance(data["preprocess"], dict):
            raise ValueError(f"'preprocess' en {cfg_path} debe ser un objeto.")
        unknown_pre = set(data["preprocess"].keys()) - _PREPROCESS_CONFIG_KEYS
        if unknown_pre:
            raise ValueError(f"Claves desconocidas en 'preprocess' de {cfg_path}: {sorted(unknown_pre)}")

    if "postprocess" in data and data["postprocess"] is not None:
        if not isinstance(data["postprocess"], dict):
            raise ValueError(f"'postprocess' en {cfg_path} debe ser un objeto.")
        unknown_post = set(data["postprocess"].keys()) - _POSTPROCESS_CONFIG_KEYS
        if unknown_post:
            raise ValueError(f"Claves desconocidas en 'postprocess' de {cfg_path}: {sorted(unknown_post)}")

    return data


def _build_search_dirs(models_dir: str = "", extra_search_dirs: Sequence[str | Path] = ()) -> List[Path]:
    candidates: List[Path] = []
    if str(models_dir).strip():
        candidates.append(Path(str(models_dir).strip()))
    env_dirs = os.environ.get("ANDA_MODELS_DIR", "")
    for item in env_dirs.split(os.pathsep):
        if item.strip():
            candidates.append(Path(item.strip()))
    for item in extra_search_dirs:
        if str(item).strip():
            candidates.append(Path(str(item).strip()))
    for default_dir in ("/workspace/models", "/anda-models", "/ai-lab-onnx"):
        candidates.append(Path(default_dir))

    deduped: List[Path] = []
    seen = set()
    for p in candidates:
        key = str(p)
        if key not in seen:
            seen.add(key)
            deduped.append(p)
    return deduped


def resolve_model_path(
    spec: PerceptionModelSpec,
    width: int,
    height: int,
    model_path: str | Path = "",
    models_dir: str = "",
    extra_search_dirs: Sequence[str | Path] = (),
) -> Path:
    """Resuelve la ruta al archivo ONNX reutilizando directorios locales sin duplicar pesos."""
    explicit = str(model_path).strip()
    if explicit:
        p = Path(explicit)
        if not p.is_file():
            raise FileNotFoundError(f"No se encontró el modelo ONNX explícito en {p}")
        return p

    filename = spec.filename_template.format(width=int(width), height=int(height))
    search_dirs = _build_search_dirs(models_dir=models_dir, extra_search_dirs=extra_search_dirs)
    for directory in search_dirs:
        candidate = directory / filename
        if candidate.is_file():
            return candidate

    searched = ", ".join(str(d) for d in search_dirs)
    raise FileNotFoundError(
        f"No se encontró '{filename}' para model_id='{spec.model_id}' ({width}x{height}). "
        f"Rutas buscadas: [{searched}]. Configura 'models_dir', 'ANDA_MODELS_DIR' o 'model_path'."
    )


def _merge_preprocess(base: PreprocessConfig, overrides: Optional[Dict[str, Any]]) -> PreprocessConfig:
    if not overrides:
        return base
    kwargs: Dict[str, Any] = {}
    if "color_order" in overrides and overrides["color_order"] is not None:
        kwargs["color_order"] = str(overrides["color_order"]).lower()
    if "resize_interpolation" in overrides and overrides["resize_interpolation"] is not None:
        kwargs["resize_interpolation"] = str(overrides["resize_interpolation"]).lower()
    if "scale" in overrides and overrides["scale"] is not None:
        kwargs["scale"] = float(overrides["scale"])
    if "mean" in overrides and overrides["mean"] is not None:
        kwargs["mean"] = tuple(float(v) for v in overrides["mean"])
    if "std" in overrides and overrides["std"] is not None:
        kwargs["std"] = tuple(float(v) for v in overrides["std"])
    if "normalization" in overrides and overrides["normalization"] is not None:
        kwargs["normalization"] = str(overrides["normalization"]).lower()
    return replace(base, **kwargs)


def _merge_postprocess(base: PostprocessConfig, overrides: Optional[Dict[str, Any]]) -> PostprocessConfig:
    if not overrides:
        return base
    kwargs: Dict[str, Any] = {}
    for int_key in ("num_model_classes", "max_prob_width", "max_prob_height"):
        if int_key in overrides and overrides[int_key] is not None:
            kwargs[int_key] = int(overrides[int_key])
    if "taxonomy" in overrides and overrides["taxonomy"] is not None:
        kwargs["taxonomy"] = str(overrides["taxonomy"])
    for float_key in ("confidence_threshold", "floor_confidence_threshold", "temporal_alpha"):
        if float_key in overrides and overrides[float_key] is not None:
            kwargs[float_key] = float(overrides[float_key])
    return replace(base, **kwargs)


def _validate_resolution(spec: PerceptionModelSpec, width: int, height: int, has_explicit_path: bool) -> None:
    if width <= 0 or height <= 0:
        raise ValueError(f"Resolución inválida: {width}x{height}")
    if spec.dynamic_input:
        if width % 32 != 0 or height % 32 != 0:
            raise ValueError(
                f"'{spec.model_id}' requiere dimensiones múltiplos de 32; recibido {width}x{height}."
            )
    elif spec.supported_resolutions and not has_explicit_path:
        if (width, height) not in spec.supported_resolutions:
            supported = ", ".join(f"{w}x{h}" for w, h in spec.supported_resolutions)
            raise ValueError(
                f"'{spec.model_id}' tiene forma estática y solo soporta [{supported}]; "
                f"recibido {width}x{height}."
            )


def resolve_perception_config(
    *,
    model_id: str = "",
    model_path: str = "",
    models_dir: str = "",
    config_file: str | Path = "",
    input_width: int = 0,
    input_height: int = 0,
    intra_op_threads: int = 0,
    target_fps: float = -1.0,
    confidence_threshold: float = -1.0,
    floor_confidence_threshold: float = -1.0,
    temporal_alpha: float = -1.0,
    max_prob_width: int = 0,
    max_prob_height: int = 0,
    extra_search_dirs: Sequence[str | Path] = (),
) -> PerceptionRuntimeConfig:
    """Resuelve configuración completa con precedencia: preset < archivo < overrides explícitos."""
    file_data: Dict[str, Any] = {}
    resolved_cfg_path: Optional[Path] = None
    if str(config_file).strip():
        resolved_cfg_path = Path(str(config_file).strip())
        file_data = load_config_file(resolved_cfg_path)

    explicit_model_id = str(model_id).strip()
    file_model_id = str(file_data.get("model_id") or "").strip()
    effective_model_path = str(model_path).strip() or str(file_data.get("model_path") or "").strip()

    if explicit_model_id:
        spec = get_model_spec(explicit_model_id)
    elif file_model_id:
        spec = get_model_spec(file_model_id)
    elif effective_model_path:
        spec = infer_model_spec_from_path(effective_model_path) or get_model_spec(DEFAULT_MODEL_ID)
    else:
        spec = get_model_spec(DEFAULT_MODEL_ID)

    # Si solo se sobrescribe model_id por parámetro frente a un config_file previo sin cambiar resolución,
    # permitimos que input_width/height del config_file o del preset apliquen en orden: preset < archivo < override.
    width = int(input_width) if int(input_width) > 0 else int(file_data.get("input_width") or spec.default_width)
    height = int(input_height) if int(input_height) > 0 else int(file_data.get("input_height") or spec.default_height)
    threads = int(intra_op_threads) if int(intra_op_threads) > 0 else int(file_data.get("intra_op_threads") or 4)
    fps = float(target_fps) if float(target_fps) >= 0.0 else float(
        file_data["target_fps"] if file_data.get("target_fps") is not None else 8.0
    )

    if threads <= 0:
        raise ValueError(f"intra_op_threads debe ser > 0, recibido {threads}.")
    if fps < 0.0:
        raise ValueError(f"target_fps debe ser >= 0.0, recibido {fps}.")

    preprocess = _merge_preprocess(spec.preprocess, file_data.get("preprocess"))
    postprocess = _merge_postprocess(spec.postprocess_defaults, file_data.get("postprocess"))

    post_overrides: Dict[str, Any] = {}
    if float(confidence_threshold) >= 0.0:
        post_overrides["confidence_threshold"] = float(confidence_threshold)
    if float(floor_confidence_threshold) >= 0.0:
        post_overrides["floor_confidence_threshold"] = float(floor_confidence_threshold)
    if float(temporal_alpha) >= 0.0:
        post_overrides["temporal_alpha"] = float(temporal_alpha)
    if int(max_prob_width) > 0:
        post_overrides["max_prob_width"] = int(max_prob_width)
    if int(max_prob_height) > 0:
        post_overrides["max_prob_height"] = int(max_prob_height)
    postprocess = _merge_postprocess(postprocess, post_overrides)

    # Si model_path fue heredado del config_file pero se cambió model_id explícitamente sin dar model_path,
    # resolvemos la ruta del nuevo model_id para no mezclar pesos de otro modelo.
    if explicit_model_id and not str(model_path).strip() and file_model_id and explicit_model_id != file_model_id:
        effective_model_path = ""

    _validate_resolution(spec, width, height, has_explicit_path=bool(effective_model_path))

    effective_models_dir = str(models_dir).strip() or str(file_data.get("models_dir") or "").strip()
    resolved_model_path = resolve_model_path(
        spec=spec,
        width=width,
        height=height,
        model_path=effective_model_path,
        models_dir=effective_models_dir,
        extra_search_dirs=extra_search_dirs,
    )

    return PerceptionRuntimeConfig(
        spec=spec,
        model_path=resolved_model_path,
        input_width=width,
        input_height=height,
        intra_op_threads=threads,
        target_fps=fps,
        preprocess=preprocess,
        postprocess=postprocess,
        config_file=resolved_cfg_path,
    )

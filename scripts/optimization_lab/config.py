"""Configuraciones de ensayo y validación de la separación por recorrido."""

from optimization_lab.common import identifier

PERCEPTION = {
    "model_id": "", "perception_config_file": "", "models_dir": "",
    "target_fps": 10.0, "input_width": 256, "input_height": 192, "intra_op_threads": 2,
    "confidence_threshold": 0.50, "floor_confidence_threshold": 0.0, "temporal_alpha": 0.0,
}
TRACKER = {
    "max_features": 120, "min_init_features": 16, "min_inliers": 12, "min_inlier_ratio": 0.35,
    "replenish_threshold": 65, "reinit_timeout_s": 0.65, "max_keyframes": 8, "track_scale": 0.5,
}
V02 = {
    "camera_height_m": 1.20, "camera_pitch_deg": 30.0, "camera_roll_deg": 0.0,
    "auto_pitch_estimation": True,
    "longitud_m": 0.72, "grosor_cm": 3.5, "separacion_m": 0.42, "cantidad": 5,
    "start_dist_m": 0.28, "max_range_m": 3.20,
    "adaptive_sizing": True, "mask_timeout_ms": 1200.0, "min_floor_ratio": 0.06,
    "floor_erode_px": 4, "obstacle_dilate_px": 4, "unknown_dilate_px": 2,
    "strict_mask_clip": True, "subdivide_edges": 4, "cell_ttl_s": 8.0, "debug_fps": 8.0,
}
DEFAULTS = {"perception": PERCEPTION, "v02": V02, "tracker": TRACKER}


def resolve(matrix, key):
    identifier(key)
    entry = matrix[key]
    if matrix.get("baseline") != {} or set(entry) - {*DEFAULTS, "model", "backend", "opencv_threads"}:
        raise ValueError("baseline debe ser {}. Revisa las claves perception, v02, tracker, model o backend.")
    config = {}
    for section, defaults in DEFAULTS.items():
        changes = entry.get(section, {})
        if unknown := set(changes) - defaults.keys():
            raise ValueError(f"Parámetros desconocidos en {section}: {sorted(unknown)}")
        config[section] = {**defaults, **changes}
        for name, value in changes.items():
            if type(value) is not type(defaults[name]):
                raise ValueError(f"{section}.{name} requiere {type(defaults[name]).__name__}.")
    config["model"] = entry.get("model", "models/segformer-b0-ade20k-int8.onnx")
    config["has_explicit_model"] = "model" in entry
    backend = entry.get("backend")
    if backend:
        for field in ("package", "launch"):
            if not backend.get(field) or "/" in backend[field]:
                raise ValueError(f"backend.{field} requiere un nombre ROS local.")
        if not all(isinstance(value, str) for value in backend.get("arguments", {}).values()):
            raise ValueError("Los argumentos del backend deben ser cadenas.")
        if not backend.get("artifacts"):
            raise ValueError("Identifica al menos un archivo local en backend.artifacts.")
        if entry.get("perception") or "model" in entry:
            raise ValueError("El backend externo se configura mediante backend.arguments y backend.artifacts.")
    threads = entry.get("opencv_threads")
    if threads is not None and (backend or type(threads) is not int or not 1 <= threads <= 16):
        raise ValueError("opencv_threads acepta un entero entre 1 y 16 con los nodos ANDA nativos.")
    config["backend"] = backend
    if threads is not None:
        config["opencv_threads"] = threads
    return config


def check_groups(cases):
    groups = {}
    for case in cases:
        if case["split"] == "diagnostic":
            continue
        group = case["group"]
        if groups.setdefault(group, case["split"]) != case["split"]:
            raise ValueError(f"El recorrido {group} aparece en más de un split de evaluación.")

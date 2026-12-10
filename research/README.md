# Investigación técnica independiente — ANDA-ROS-AR

Esta carpeta reúne la investigación matemática, validación experimental y auditoría técnica independiente realizada en paralelo a la fase inicial de implementación del repositorio. Se mantiene separada del código operativo de ROS 2 (`src/`, `scripts/`, `docs/`).

## Contenido

- [Seguimiento sin marcadores para ANDA V0.2](markerless/README.md) — Geometría del suelo, escala y anclaje, revisión de VITURE Luma Ultra y ensayo reproducible.
- [`ANDA_ARUCO_RESEARCH_V1.md`](ANDA_ARUCO_RESEARCH_V1.md) — Informe técnico completo (estimación de pose, anclaje de líneas 3D, calibración, rendimiento, arquitectura ROS 2 e interfaz genérica para futura integración con VITURE Luma Ultra).
- [`ai_lab/`](ai_lab/) — **ANDA AI Lab (`research/ai-lab`)**: evaluación experimental reproducible de alternativas ligeras a `SegFormer-B0 INT8` (`EfficientViT-Seg-B1`, `TopFormer-Small`, `SegNeXt MSCAN-Tiny`, `SeaFormer-Tiny`) sobre 80 imágenes reales, cuantización INT8, cirugía de cabeza, auditoría de licencias y estrategia de entrenamiento ([`REPORT.md`](ai_lab/REPORT.md)).
- [`scripts/`](scripts/) — Scripts reproducibles sobre datos e imágenes sintéticas (`aruco_compat.py`, `exp1_pose_estimation.py`, `exp2_line_anchoring.py`, `exp3_calibration_validation.py`, `exp4_performance_benchmark.py`, `exp5_viture_interface_prototype.py`).
- [`outputs/`](outputs/) — Resultados numéricos (`*.json`), plantilla YAML compatible con `camera_info_manager` (`sample_camera_info.yaml`) y evidencias visuales (`*.png`).

## Reproducción rápida (dentro del contenedor `ros-jazzy`)

```bash
python3 research/scripts/exp1_pose_estimation.py
```

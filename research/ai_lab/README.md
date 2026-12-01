# ANDA AI Lab (`research/ai-lab`)

Laboratorio experimental independiente para evaluar alternativas ligeras a **SegFormer-B0 INT8 (ADE20K)** en CPU (con proyección a ARM64: Raspberry Pi 4 y Arduino UNO Q) sin alterar los paquetes de producción de ANDA V0.2.2 (`src/`).

## Estructura

- `Containerfile.export`: imagen derivada de `localhost/anda-ros-ar:jazzy` con PyTorch CPU, ONNX, `onnxscript`, `timm` y `matplotlib` para exportación y cuantización.
- `run_lab.sh`: lanzador en contenedores efímeros (`--rm`) separados del entorno de producción y de la webcam.
- `models_registry.py`: catálogo de modelos, preprocesamiento y metadatos de licencias.
- `dataset_mappings.py` y `fetch_datasets.py`: mapeos de taxonomía (ADE20K, SUN RGB-D, COCO-Stuff) a las 5 clases de ANDA y descarga estratificada reproducible.
- `export_models.py` + `arch/`: exportación a ONNX, cuantización INT8 (dinámica y estática QDQ), cirugía de cabeza (`150 → 5 / 3` clases) y verificación numérica/semántica.
- `evaluate_models.py`: evaluación unificada de exactitud, seguridad (falsos positivos de suelo sobre obstáculos/escaleras/personas) y colapso de taxonomía (`5 → 4 → 3 → 2`).
- `benchmark_runtime.py`: mediciones aisladas de latencia, FPS y RSS dentro de `localhost/anda-ros-ar:jazzy`.
- `visualize_comparisons.py`: paneles visuales comparativos y gráficas Pareto.
- `REPORT.md`: informe técnico completo, auditoría de licencias y estrategia de entrenamiento especializado.

## Reproducción rápida

```bash
./research/ai_lab/run_lab.sh build-image
./research/ai_lab/run_lab.sh fetch-datasets
./research/ai_lab/run_lab.sh export
./research/ai_lab/run_lab.sh eval
./research/ai_lab/run_lab.sh benchmark
./research/ai_lab/run_lab.sh visualize
./research/ai_lab/run_lab.sh test
```

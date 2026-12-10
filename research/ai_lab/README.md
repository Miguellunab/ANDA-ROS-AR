# ANDA AI Lab (`research/ai-lab`)

Laboratorio experimental independiente para evaluar alternativas ligeras a **SegFormer-B0 INT8 (ADE20K)** en CPU (con proyección a ARM64: Raspberry Pi 4 y Arduino UNO Q) sin alterar los paquetes de producción de ANDA V0.2.2 (`src/`).

> **Informe principal:** Consulta [REPORT.md](REPORT.md) para los resultados completos sobre 80 imágenes reales (ADE20K + SUN RGB-D + COCO-Stuff), benchmarks aislados de 78 variantes, auditoría de licencias comerciales y estrategia de entrenamiento especializado.

## Estructura

- [`REPORT.md`](REPORT.md): informe técnico completo, comparativas visuales, auditoría de licencias (código/pesos/datasets) y estrategia de entrenamiento futuro.
- [`Containerfile.export`](Containerfile.export): imagen derivada de `localhost/anda-ros-ar:jazzy` con PyTorch CPU, ONNX, `onnxscript`, `timm`, `pyarrow` y `matplotlib` para exportación y cuantización.
- [`run_lab.sh`](run_lab.sh): lanzador en contenedores efímeros (`--rm`) aislados del entorno de producción y de la webcam.
- [`models_registry.py`](models_registry.py): catálogo de modelos, preprocesamiento y metadatos de licencias.
- [`dataset_mappings.py`](dataset_mappings.py) y [`fetch_datasets.py`](fetch_datasets.py): mapeos de taxonomía (ADE20K, SUN RGB-D, COCO-Stuff) a las 5 clases de ANDA y descarga estratificada reproducible desde Parquet sin pérdida.
- [`arch/`](arch/) y [`export_models.py`](export_models.py): implementaciones PyTorch independientes (`efficientvit_b1`, `topformer_small`, `segnext_tiny`, `seaformer_tiny`), exportación ONNX FP32/INT8, cirugía de cabeza (`150 → 5 / 3` clases) y verificación numérica/semántica.
- [`evaluate_models.py`](evaluate_models.py): evaluación unificada de exactitud, seguridad (FP suelo sobre obstáculos/escaleras/personas) y colapso de taxonomía (`5 → 4 → 3 → 2`).
- [`benchmark_runtime.py`](benchmark_runtime.py): mediciones aisladas de latencia, FPS y RSS dentro de `localhost/anda-ros-ar:jazzy` con guarda de carga CPU.
- [`visualize_comparisons.py`](visualize_comparisons.py): paneles visuales comparativos y gráficas Pareto en `outputs/figures/`.
- [`test_ai_lab.py`](test_ai_lab.py): pruebas unitarias de mapeos, métricas y ablaciones.

## Reproducción paso a paso

```bash
./research/ai_lab/run_lab.sh build-image
./research/ai_lab/run_lab.sh fetch-datasets
./research/ai_lab/run_lab.sh export
./research/ai_lab/run_lab.sh eval
./research/ai_lab/run_lab.sh benchmark
./research/ai_lab/run_lab.sh visualize
./research/ai_lab/run_lab.sh test
```

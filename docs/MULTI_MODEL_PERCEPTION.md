# Percepción Multi-Modelo Intercambiable en ANDA V0.2.2

Este documento describe la interfaz de configuración y ejecución de `anda_ar_perception` y `anda_ar_v02` para intercambiar modelos de segmentación semántica mediante parámetros o archivos de configuración, sin modificar los algoritmos de seguimiento visual (`floor_tracker`), memoria espacial (`floor_memory`), reconstrucción geométrica (`ground_geometry`) ni planificación adaptativa (`adaptive_planner`).

---

## 1. Arquitectura de Contratos e Invariantes

Todos los modelos integrados deben cumplir el contrato de salida de ANDA:

- **Salida del modelo ONNX:** tensor `[1, 150, H_out, W_out]` (logits completos de ADE20K, 150 clases). Las cabezas reducidas (`k3`/`k5`, `C != 150`) quedan explícitamente rechazadas en esta etapa.
- **Taxonomía unificada de 5 clases (`/anda/semantic_mask`, `mono8`):**
  - `0`: `unknown` (desconocido / baja confianza)
  - `1`: `floor` (suelo transitable)
  - `2`: `wall` (pared / puerta / edificio)
  - `3`: `obstacle` (mueble / objeto / escalera / peldaño)
  - `4`: `person` (persona)
- **Validación en tiempo de carga (`OnnxSemanticSegmenter`):** verifica que las dimensiones estáticas del grafo ONNX coincidan con `input_width × input_height` y que el canal de salida sea `150`.

---

## 2. Modelos Registrados (`BUILTIN_MODEL_SPECS`)

| `model_id` | Arquitectura | Precisión | Forma | Resoluciones soportadas | Preprocesamiento (`RGB`) | Stride | Plantilla de archivo |
| --- | --- | --- | --- | --- | --- | ---: | --- |
| `segformer_b0_int8` *(Ref.)* | `segformer_b0` | `int8_dyn` | Dinámica | Múltiplos de 32 (def. `256×192`) | ImageNet (`mean=[0.485,0.456,0.406]`, `std=[0.229,0.224,0.225]`) | 4 | `segformer-b0-ade20k-int8.onnx` |
| `segformer_b0_fp32` | `segformer_b0` | `fp32` | Dinámica | Múltiplos de 32 (def. `256×192`) | ImageNet (`mean=[0.485,0.456,0.406]`, `std=[0.229,0.224,0.225]`) | 4 | `segformer-b0-ade20k-fp32.onnx` |
| `topformer_small_int8_qdq` | `topformer_small` | `int8_qdq` | Estática | `256×192`, `320×256`, `384×288` (def. `320×256`) | ImageNet (`mean=[0.485,0.456,0.406]`, `std=[0.229,0.224,0.225]`) | 8 | `topformer_small_{width}x{height}_int8_qdq.onnx` |
| `topformer_small_fp32` | `topformer_small` | `fp32` | Estática | `256×192`, `320×256`, `384×288` (def. `320×256`) | ImageNet (`mean=[0.485,0.456,0.406]`, `std=[0.229,0.224,0.225]`) | 8 | `topformer_small_{width}x{height}_fp32.onnx` |
| `seaformer_tiny_fp32` | `seaformer_tiny` | `fp32` | Estática | `256×192`, `320×256`, `384×288` (def. `320×256`) | **PaddleSeg** (`mean=[0.5,0.5,0.5]`, `std=[0.5,0.5,0.5]`) | 8 | `seaformer_tiny_{width}x{height}_fp32.onnx` |

---

## 3. Precedencia de Configuración y Resolución de Pesos

`resolve_perception_config(...)` aplica el siguiente orden estricto (de menor a mayor prioridad):

1. **Valores por defecto del preset** (`BUILTIN_MODEL_SPECS[model_id]`).
2. **Archivo externo YAML o JSON** (`perception_config_file`, validado contra `schema_version: 1` y [`config/perception/schema.json`](../config/perception/schema.json)).
3. **Overrides explícitos de ROS / launch** (cualquier argumento con valor activo: `model_id`/`perception_model`, `model_path`, `models_dir`, `input_width > 0`, `input_height > 0`, `intra_op_threads > 0`, `target_fps >= 0`, `confidence_threshold >= 0`, `floor_confidence_threshold >= 0`, `temporal_alpha >= 0`).

### Búsqueda de archivos `.onnx` (sin duplicar pesos)

Si `model_path` está vacío, el sistema busca `filename_template.format(width=input_width, height=input_height)` en orden:

1. `models_dir` (parámetro ROS o campo del YAML/JSON)
2. Variable de entorno `ANDA_MODELS_DIR` (lista separada por `:`; `./scripts/anda` monta automáticamente estas carpetas en solo lectura dentro del contenedor)
3. `/workspace/models`, `/anda-models`, `/ai-lab-onnx`

---

## 4. Parámetros de `anda_ar_perception` y `anda_v02.launch.py`

| Parámetro en `anda_v02.launch.py` | Parámetro en `perception_node` | Tipo | Descripción |
| --- | --- | --- | --- |
| `perception_model` | `model_id` | `str` | ID del modelo en `BUILTIN_MODEL_SPECS` (vacío = referencia `segformer_b0_int8`) |
| `perception_config_file` | `perception_config_file` | `str` | Ruta a preset `.yaml` o `.json` (`schema_version: 1`) |
| `models_dir` | `models_dir` | `str` | Directorio local donde residen los `.onnx` |
| `model_path` | `model_path` | `str` | Ruta directa opcional a un archivo `.onnx` |
| `perception_input_width` | `input_width` | `int` | Ancho de entrada (`0` = usar preset/config) |
| `perception_input_height` | `input_height` | `int` | Alto de entrada (`0` = usar preset/config) |
| `perception_threads` | `intra_op_threads` | `int` | Hilos intra-op de ONNX Runtime (`0` = usar preset/config) |
| `perception_target_fps` | `target_fps` | `float` | Frecuencia objetivo (`-1` = preset/config, `0` = máxima posible) |
| `perception_confidence_threshold` | `confidence_threshold` | `float` | Umbral global de confianza (`< umbral` → `unknown`) |
| `perception_floor_confidence_threshold` | `floor_confidence_threshold` | `float` | Umbral asimétrico solo para `floor` (`0` = igual al global; reduce FP de suelo sobre muebles/mesas sin borrar obstáculos) |
| `perception_temporal_alpha` | `temporal_alpha` | `float` | Factor EMA temporal de probabilidades `[0.0, 0.9]` |
| `reference_geometry` | *(en `anda_v02`)* | `bool` | Exporta `visible_line_geometry` en `/anda/v02_metrics` para Dataset Lab |

> [!NOTE]
> `target_fps`, `confidence_threshold`, `floor_confidence_threshold`, `temporal_alpha`, `overlay_alpha`, `undistort`, `mirror`, `show_hud` y `show_legend` son reconfigurables en caliente mediante `ros2 param set /anda_ar_perception ...`.

---

## 5. Telemetría Publicada (`/anda/perception_metrics`)

Cada mensaje JSON incluye campos trazables para automatización en Optimization Lab y Replay Lab:

- `model_id`, `architecture`, `precision`, `normalization`, `model_path`
- `input_width`, `input_height`, `intra_op_threads`, `target_fps`
- `preprocess_ms`, `inference_ms`, `postprocess_ms`, `total_ms`, `fps`, `dropped_frames`
- `cpu_pct`, `rss_mb`, `confidence_threshold`, `floor_confidence_threshold`, `temporal_alpha`, `mean_confidence`
- `class_ratios` (`unknown`, `floor`, `wall`, `obstacle`, `person`)
- `stamp_sec`, `stamp_ns`

---

## 6. Ejemplos de Uso y Contrato para Automatización (Codex Optimization Lab)

### Lanzamiento por preset YAML/JSON sin tocar V0.2.2

```bash
ros2 launch anda_ar_v02 anda_v02.launch.py \
  start_camera:=false gui:=false \
  perception_config_file:=/workspace/config/perception/topformer_small_int8_qdq_320x256.yaml \
  models_dir:=/ai-lab-onnx
```

### Lanzamiento por ID + overrides puntuales

```bash
ros2 launch anda_ar_v02 anda_v02.launch.py \
  start_camera:=false gui:=false \
  perception_model:=seaformer_tiny_fp32 \
  models_dir:=/ai-lab-onnx \
  perception_input_width:=320 perception_input_height:=256 \
  perception_threads:=2 perception_target_fps:=10.0 \
  perception_confidence_threshold:=0.50 \
  perception_floor_confidence_threshold:=0.65
```

### Esquema de automatización (`config/perception/schema.json`)

Cualquier generador automático de experimentos (por ejemplo **Optimization Lab**) debe producir un YAML o JSON con `schema_version: 1`:

```yaml
schema_version: 1
model_id: topformer_small_int8_qdq
input_width: 320
input_height: 256
intra_op_threads: 2
target_fps: 10.0
postprocess:
  num_model_classes: 150
  taxonomy: ade20k_5class
  confidence_threshold: 0.50
  floor_confidence_threshold: 0.65
  temporal_alpha: 0.0
```

Validación programática directa desde Python (sin nodo ROS):

```python
from anda_ar_perception.model_registry import resolve_perception_config
from anda_ar_perception.segmenter import OnnxSemanticSegmenter

cfg = resolve_perception_config(
    config_file="/workspace/config/perception/topformer_small_int8_qdq_320x256.yaml",
    models_dir="/ai-lab-onnx",
)
segmenter = OnnxSemanticSegmenter(config=cfg)
```

# ANDA AI Lab — Evaluación Experimental de Alternativas a SegFormer-B0 INT8

**Rama:** `research/ai-lab` (base: `development/v0.2.2`, commit `3ef3cb1`)  
**Runtime de verificación:** `localhost/anda-ros-ar:jazzy` (Python 3.12.3, ONNX Runtime 1.32.0 CPU, OpenCV 4.6.0, NumPy 1.26.4, `intra_op_num_threads=2`, `allow_spinning=0`)  
**Hardware medido:** AMD Ryzen 5 3500U (4C/8T, x86_64 AVX2, `loadavg_1m=1.49` al inicio), con análisis estructural de operadores para proyección a **ARM64 (Raspberry Pi 4 / Arduino UNO Q)**.

---

## 1. Veredicto Ejecutivo

> [!IMPORTANT]
> **¿Es `SegFormer-B0 INT8 (ADE20K)` realmente la mejor alternativa para ANDA?**  
> **Respuesta corta:** **Sí, solo como solución provisional *off-the-shelf* sin reentrenamiento** en ANDA V0.2.2 por su equilibrio excepcional en **seguridad sobre obstáculos/escaleras** y estabilidad ante cuantización dinámica. **No** es la mejor alternativa ni en **velocidad/eficiencia ARM64** ni en **viabilidad comercial**: pesa sobre él una licencia **no comercial (NVIDIA)** y resulta **4.2×–8.4× más lento** que arquitecturas móviles modernas diseñadas para CPU.

Los experimentos reales sobre **80 imágenes reales** (ADE20K interiores, exteriores, escaleras + SUN RGB-D + COCO-Stuff) y **78 ejecuciones aisladas** de benchmark demuestran tres conclusiones accionables:

1. **Conservar SegFormer-B0 INT8 en producción por ahora (V0.2.2):** En `256×192` ofrece `floor_iou = 0.777`, falsos positivos de suelo sobre obstáculos de apenas **`4.8%`**, sobre escaleras **`2.4%`**, detección de personas a nivel imagen del **`63%`** (`71%` en `320×256`), **`82.3 ms` (`12.15 FPS`)** y **`252.1 MiB`** de RSS. Ningún modelo evaluado *sin reentrenar* lo supera simultáneamente en seguridad + INT8 PTQ.
2. **El ganador en eficiencia CPU/ARM64 y licencia permisiva es `TopFormer-Small INT8-QDQ` (Apache-2.0):** A `320×256` alcanza **`19.6 ms` (`51.02 FPS` — 6.7× más rápido que SegFormer-B0 a `320×256` y 4.2× más rápido que SegFormer-B0 a `256×192`)**, **`199.1 MiB`** de RSS (`-53 MiB`), `3.37 MB` en disco, `floor_iou = 0.759`, `fp_obs = 4.6%`, `fp_stairs = 1.6%` y `person_image_recall = 71%`. A `256×192` baja a **`13.1 ms` (`76.18 FPS`)** (`floor_iou = 0.705`).
3. **El ganador en calidad bruta (pero bloqueado en FP32 sin QAT) es `SegNeXt MSCAN-Tiny` y `EfficientViT-Seg-B1`:** En FP32 `320×256`, `SegNeXt-Tiny` logra la mejor exactitud global (`mIoU4 = 0.750`, `floor_iou = 0.817`, `person_image_recall = 80%`) y `EfficientViT-B1` logra `floor_iou = 0.814` (`69.1 ms`, `14.48 FPS`, Apache-2.0). Sin embargo, **ambos sufren degradación severa con cuantización PTQ ingenua** (especialmente `SegNeXt-Tiny` por su cabeza NMF iterativa y `EfficientViT-B1` por su atención lineal `LiteMLA`, además de presentar `25.3%–34.2%` de FP en escaleras en `EfficientViT-B1`).

---

## 2. Panorama de Modelos Investigados y Criterios de Selección

Para evitar incompatibilidades con el pipeline de ANDA (`anda_ar_perception` espera salida compatible con superclases `unknown/floor/wall/obstacle/person` en ONNX Runtime CPU), se evaluaron más de una docena de familias ligeras y se filtraron con criterios estrictos:

| Familia / Modelo | Dataset origen | Estado en ANDA AI Lab | Motivo de inclusión / descarte |
| --- | --- | --- | --- |
| **SegFormer-B0** (`nvidia` / `Xenova`) | ADE20K (150) | **Referencia** | Baseline actual de ANDA V0.2.2 (`FP32` y `INT8` dinámico). Licencia NVIDIA **no comercial**. |
| **SegFormer-B1** (`nvidia` / `Xenova`) | ADE20K (150) | **Ancla misma familia** | Mide cuánto cuesta en CPU escalar SegFormer (`13.7M` params). |
| **EfficientViT-Seg-B1** (`mit-han-lab`) | ADE20K (150) | **Alternativa 1** | Híbrido CNN + atención lineal `LiteMLA`, `4.8M` params, `3.1G` MACs @ 512, **Apache-2.0** en código y pesos. |
| **TopFormer-Small** (`hustvl` / `PaddleSeg`) | ADE20K (150) | **Alternativa 2** | Diseñado específicamente para CPU ARM móvil (`3.1M` params, `1.2G` FLOPs @ 512), **Apache-2.0**. |
| **SegNeXt MSCAN-Tiny** (`MMSeg`) | ADE20K (150) | **Alternativa 3** | Atención puramente convolucional multi-escala + `LightHamHead` (`4.3M` params), sin atención cuadrática. |
| **SeaFormer-Tiny** (`fudan-zvg` / `PaddleSeg`) | ADE20K (150) | **Alternativa 4** | Atención axial comprimida para ARM (`1.7M` params, `0.6G` FLOPs @ 512). Flag de licencia en repo original. |
| `LRASPP` / `DeepLabV3 MobileNetV3` (`torchvision`) | COCO-VOC (21) | Descartado | Solo 21 clases (objetos + persona): **no incluye suelo, acera, pared ni escaleras**. |
| `BiSeNetV2` / `PIDNet` / `DDRNet` / `PP-LiteSeg` | Cityscapes / CamVid | Descartado | Sin pesos oficiales ADE20K/interiores; entrenados solo en conducción urbana (`road/sidewalk` sin muebles/interiores). |
| `Mask2Former-Swin` / `OneFormer` / `UPerNet-ConvNeXt` | ADE20K (150) | Descartado | `>28M–200M` params y decenas de GFLOPs; inviables en CPU ARM64 embebida en tiempo real. |

---

## 3. Diseño Experimental y Datasets Reales

Toda la evaluación se realizó en condiciones idénticas usando [`fetch_datasets.py`](fetch_datasets.py), [`dataset_mappings.py`](dataset_mappings.py) y [`evaluate_models.py`](evaluate_models.py) con **máscaras PNG sin pérdida** extraídas directamente de los shards Parquet originales (se detectó y evitó que la API `datasets-server` recomprimiera las máscaras en JPEG, lo que corrompía los IDs discretos de borde):

| Subconjunto | Origen | Imágenes | Propósito en ANDA AI Lab |
| --- | --- | ---: | --- |
| `ade20k_indoor` | `danjacobellis/scene_parse_150` (`validation`) | 20 | Pasillos, oficinas, salones, tiendas, cocinas (`>= 6%` suelo, 7+ con personas) |
| `ade20k_stairs` | `danjacobellis/scene_parse_150` (`validation`) | 8 | Escaleras, peldaños y mecánicas (IDs `53, 59, 96, 121`, `>= 2.5%` área) — prueba de seguridad de caída |
| `ade20k_outdoor` | `danjacobellis/scene_parse_150` (`validation`) | 20 | Calles, aceras, pasos peatonales, plazas, parques (`>= 8%` suelo, 8+ con personas) |
| `sunrgbd_indoor` | `wyrx/SUNRGBD_seg` (`test`, `uint8`) | 16 | Fuera de dominio (Kinect/RealSense interior real, NYUv2-37 mapeado a ANDA) |
| `cocostuff_ood` | `GATE-engine/COCOStuff164K` (`val`) | 16 | Fuera de dominio (8 interiores + 8 exteriores, IDs 0-indexados `0..181` verificados) |
| **Total Evaluación** | **3 datasets públicos reales** | **80** | **49 imágenes contienen personas (`>= 0.5%` del área válida)** |
| `calibration_ade20k` | `danjacobellis/scene_parse_150` (`validation`, disjunto) | 16 | Calibración INT8 estática QDQ (8 indoor + 8 outdoor, **cero solapamiento** con eval) |

### Verificación de Exportación y Paridad Numérica (`export_models.py`)

Cada arquitectura PyTorch independiente (`research/ai_lab/arch/`) cargó los pesos oficiales con verificación estricta y superó dos puertas antes de evaluarse (ver [`export_verification.json`](outputs/export_verification.json)):
- **Paridad PyTorch vs ONNX FP32:** `max_abs_diff <= 1.22e-4` y acuerdo de `argmax = 1.0000` (100%) en todos los modelos y resoluciones (`256×192`, `320×256`, `384×288`).
- **Compuerta semántica real (3 imágenes ADE20K):** todos superaron `floor_iou > 0.45` y `pixel_acc > 0.55` en FP32.

---

## 4. Resultados Cuantitativos Completos (80 Imágenes Reales + Runtime Aislado)

Mediciones a **`confidence_threshold = 0.50`** (valor por defecto de ANDA V0.2.2) e inferencia CPU aislada con `intra_op_num_threads=2`, `ORT_SEQUENTIAL`, `allow_spinning=0`, `cv2.setNumThreads(1)` sobre entrada de cámara `640×480` RGB.

### 4.1 Tabla Comparativa Principal (`256×192` y `320×256`)

| Modelo | Precisión | Res. | Tamaño (MB) | Total p50 (ms) | FPS p50 | RSS Pico (MiB) | Floor IoU ↑ | Floor FDR ↓ | FP Obst. ↓ | FP Escaleras ↓ | FP Persona ↓ | Person IoU ↑ | Person Img Recall ↑ | mIoU-4 ↑ |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| **SegFormer-B0 (Ref)** | `int8_dyn` | `256×192` | 4.21 | 82.3 | 12.15 | 252.1 | 0.777 | 0.104 | 0.048 | 0.024 | 0.057 | 0.539 | 0.63 | 0.676 |
| **SegFormer-B0 (Ref)** | `fp32` | `256×192` | 14.62 | 66.6 | 15.01 | 260.1 | 0.777 | 0.101 | 0.046 | 0.028 | 0.054 | 0.544 | 0.63 | 0.680 |
| **SegFormer-B0 (Ref)** | `int8_dyn` | `320×256` | 4.21 | 131.6 | 7.60 | 292.9 | 0.807 | 0.090 | 0.045 | 0.059 | 0.044 | 0.600 | 0.71 | 0.722 |
| **SegFormer-B1** | `int8_dyn` | `320×256` | 13.82 | 227.4 | 4.40 | 307.6 | **0.847** | 0.099 | 0.056 | 0.225 | 0.036 | **0.662** | **0.82** | 0.748 |
| **EfficientViT-B1** | `fp32` | `256×192` | 18.42 | 40.8 | 24.54 | 223.0 | 0.777 | 0.141 | 0.079 | 0.342 | 0.064 | 0.549 | 0.63 | 0.667 |
| **EfficientViT-B1** | `fp32` | `320×256` | 18.42 | 69.1 | 14.48 | 234.1 | 0.814 | 0.115 | 0.063 | 0.253 | 0.055 | 0.615 | 0.80 | 0.719 |
| **EfficientViT-B1** | `int8_qdq_conv` | `320×256` | 5.30 | 63.5 | 15.74 | 237.2 | 0.580 | 0.200 | 0.081 | 0.017 | 0.069 | 0.328 | 0.49 | 0.479 |
| **TopFormer-Small** | `fp32` | `256×192` | 11.58 | 13.2 | 75.84 | 206.8 | 0.737 | 0.115 | 0.056 | 0.205 | 0.041 | 0.477 | 0.69 | 0.649 |
| **TopFormer-Small** | `int8_qdq` | `256×192` | 3.37 | **13.1** | **76.18** | **194.7** | 0.705 | 0.158 | 0.087 | 0.104 | 0.042 | 0.464 | 0.71 | 0.605 |
| **TopFormer-Small** | `fp32` | `320×256` | 11.58 | 19.6 | 51.16 | 211.9 | 0.768 | 0.092 | **0.042** | 0.117 | **0.032** | 0.555 | 0.71 | 0.680 |
| **TopFormer-Small** | `int8_qdq` | `320×256` | 3.37 | **19.6** | **51.02** | **199.1** | 0.759 | 0.099 | 0.046 | **0.016** | 0.036 | 0.516 | 0.71 | 0.644 |
| **SegNeXt-Tiny** | `fp32` | `256×192` | 16.48 | 58.1 | 17.22 | 227.0 | 0.780 | 0.105 | 0.069 | 0.160 | 0.036 | 0.606 | 0.76 | 0.708 |
| **SegNeXt-Tiny** | `fp32` | `320×256` | 16.48 | 95.3 | 10.49 | 236.4 | 0.817 | **0.083** | 0.058 | 0.108 | **0.025** | 0.659 | 0.80 | **0.750** |
| **SegNeXt-Tiny** | `int8_qdq` | `320×256` | 5.52 | 117.1 | 8.54 | 248.0 | 0.223 | 0.408 | 0.095 | 0.004 | 0.037 | 0.000 | 0.00 | 0.144 |
| **SeaFormer-Tiny** | `fp32` | `256×192` | 6.42 | **9.2** | **109.30** | 199.4 | 0.725 | 0.134 | 0.064 | 0.041 | 0.039 | 0.493 | 0.65 | 0.628 |
| **SeaFormer-Tiny** | `fp32` | `320×256` | 6.42 | 14.7 | 68.11 | 205.4 | 0.784 | 0.114 | 0.059 | 0.091 | 0.039 | 0.581 | 0.73 | 0.691 |
| **SeaFormer-Tiny** | `int8_qdq` | `320×256` | **2.14** | 15.6 | 64.21 | 197.6 | 0.742 | 0.160 | 0.083 | 0.096 | 0.037 | 0.542 | 0.76 | 0.613 |

### 4.2 Desglose por Entorno (Interior vs Exterior vs Fuera de Dominio) a `320×256`

| Modelo (`320×256`) | ADE20K Indoor Floor IoU | ADE20K Outdoor Floor IoU | SUN RGB-D (OOD) Floor IoU | COCO-Stuff (OOD) Floor IoU |
| --- | ---: | ---: | ---: | ---: |
| `segformer_b0` (`int8_dyn`) | 0.670 | 0.894 | 0.869 | 0.738 |
| `segformer_b1` (`int8_dyn`) | **0.773** | **0.911** | 0.870 | **0.838** |
| `efficientvit_b1` (`fp32`) | 0.706 | 0.898 | 0.873 | 0.794 |
| `topformer_small` (`fp32`) | 0.656 | 0.872 | **0.874** | 0.612 |
| `topformer_small` (`int8_qdq`) | 0.604 | 0.863 | 0.839 | 0.649 |
| `segnext_tiny` (`fp32`) | 0.752 | 0.878 | 0.870 | 0.774 |
| `seaformer_tiny` (`fp32`) | 0.681 | 0.867 | 0.850 | 0.739 |
| `seaformer_tiny` (`int8_qdq`) | 0.666 | 0.850 | 0.796 | 0.675 |

**Observaciones clave por entorno:**
- En **exteriores estructurados** (`ade20k_outdoor`), casi todos superan `0.85–0.91` de IoU de suelo.
- La brecha real está en **interiores complejos** (`ade20k_indoor`: suelos con alfombras, mesas bajas, reflejos) y **COCO-Stuff OOD**: allí `SegNeXt-Tiny FP32` (`0.752`) y `EfficientViT-B1 FP32` (`0.706`) superan a `SegFormer-B0 INT8` (`0.670`), mientras que `TopFormer-Small INT8-QDQ` cae ligeramente en interiores (`0.604`) aunque generaliza muy bien a `SUN RGB-D` (`0.839`).
- **Riesgo en escaleras (`ade20k_stairs`):** `EfficientViT-B1 FP32` y `SegFormer-B1 INT8` confunden `22.2%–34.2%` de los píxeles de escalera/peldaño con suelo transitable, frente a solo `2.4%–5.9%` en `SegFormer-B0` y `1.6%` en `TopFormer-S INT8-QDQ 320×256` (aunque el `TopFormer-S FP32` tuvo `11.7%–20.5%`, mostrando sensibilidad del umbral).

---

## 5. Resoluciones, Cuantización INT8 y Proyección ARM64 (Raspberry Pi 4 / Arduino UNO Q)

### 5.1 Efecto de la Resolución (`256×192` → `320×256` → `384×288`)

| Modelo | Métrica | `256×192` | `320×256` | `384×288` | Ganancia `256→320` vs `320→384` |
| --- | --- | ---: | ---: | ---: | --- |
| `segformer_b0` (`int8_dyn`) | Latencia / Floor IoU / PersRec | `82.3 ms` / `0.777` / `0.63` | `131.6 ms` / `0.807` / `0.71` | `184.2 ms` / `0.820` / `0.82` | `+0.030` IoU (`+59.9%` lat) / `+0.013` IoU (`+40%` lat) |
| `topformer_small` (`int8_qdq`) | Latencia / Floor IoU / PersRec | `13.1 ms` / `0.705` / `0.71` | `19.6 ms` / `0.759` / `0.71` | `26.3 ms` / `0.707` / `0.73` | `+0.054` IoU (`+49.6%` lat) / `-0.052` IoU (saturación RF) |
| `seaformer_tiny` (`int8_qdq`) | Latencia / Floor IoU / PersRec | `9.9 ms` / `0.578` / `0.69` | `15.6 ms` / `0.742` / `0.76` | `18.2 ms` / `0.725` / `0.82` | **`+0.164`** IoU (`+57.6%` lat) / `-0.017` IoU |
| `efficientvit_b1` (`fp32`) | Latencia / Floor IoU / PersRec | `40.8 ms` / `0.777` / `0.63` | `69.1 ms` / `0.814` / `0.80` | `86.6 ms` / `0.825` / `0.84` | `+0.037` IoU (`+69.4%` lat) / `+0.011` IoU (`+25%` lat) |
| `segnext_tiny` (`fp32`) | Latencia / Floor IoU / PersRec | `58.1 ms` / `0.780` / `0.76` | `95.3 ms` / `0.817` / `0.80` | `126.1 ms` / `0.834` / `0.82` | `+0.037` IoU (`+64.0%` lat) / `+0.017` IoU (`+32%` lat) |

**Hallazgo práctico:** El salto **`256×192 → 320×256`** aporta una ganancia enorme en `TopFormer-S` (`+0.054` IoU) y `SeaFormer-T` (`+0.164` IoU) porque el stride del decoder (`1/8`) necesita `>=32×40` tokens para no perder objetos delgados/personas, manteniendo latencias de apenas **`15.6–19.6 ms`** (frente a `131.6 ms` de `SegFormer-B0`). En cambio, subir a `384×288` solo ayuda claramente a modelos entrenados multiescala pesados (`SegFormer-B0`, `SegNeXt-T`, `EfficientViT-B1`) a costa de perder fluidez. **Para `TopFormer-S` / `SeaFormer-T`, `320×256` es el punto óptimo.**

### 5.2 Diagnóstico Empírico de Cuantización INT8 (PTQ)

Probamos **tres métodos** de cuantización post-entrenamiento (PTQ) sobre cada modelo ([`export_models.py`](export_models.py)):

1. **INT8 Dinámico (`int8_dyn`, estilo Xenova):** Cuantiza pesos estáticos y calcula escalas de activación en tiempo real (`DynamicQuantizeLinear`).
   - En **x86_64 AVX2 sin VNNI** (Ryzen 5 3500U), **empeora la latencia** en todos los modelos (`SegFormer-B0`: `66.6 → 82.3 ms`; `TopFormer-S`: `13.2 → 28.5 ms`; `SegNeXt-T`: `58.1 → 144.6 ms`) debido al coste de cuantizar activaciones dinámicamente.
   - Además, en CNNs con `BatchNorm` no plegado o `GroupNorm`, destruye la precisión (`EfficientViT-B1`: `0.777 → 0.377`; `SegNeXt-T`: `0.817 → 0.379`).
2. **INT8 Estático QDQ completo (`int8_qdq`, calibrado con 16 imágenes disjuntas):**
   - **`TopFormer-Small` y `SeaFormer-Tiny` lo toleran muy bien a `320×256`:** `TopFormer-S` mantiene `floor_iou = 0.759` vs `0.768` FP32 (`-0.009`), baja el tamaño de **`11.58 MB → 3.37 MB` (-71%)** y reduce la RAM de `211.9 → 199.1 MiB`.
   - **`EfficientViT-B1` colapsa por completo (`floor_iou = 0.0004`):** la división de atención lineal `LiteMLA` (`Q(K^T V) / (sum + eps)`) sufre saturación/subdesbordamiento al cuantizar activaciones `uint8` en los tensores `MatMul` no acotados.
   - **`SegNeXt-Tiny` colapsa (`floor_iou = 0.05–0.22`):** su módulo `NMF2D` ejecuta 7 iteraciones multiplicativas `coef * num / (den + 1e-6)` que amplifican exponencialmente el error de cuantización.
3. **INT8 Estático QDQ selectivo solo sobre Convoluciones (`int8_qdq_conv`):**
   - Protege `LiteMLA` en FP32 dentro de `EfficientViT-B1`: evita el colapso total (`0.0004 → 0.580`), aunque en imágenes OOD con rango dinámico extremo sigue cayendo respecto a FP32 (`0.814 → 0.580`). En el conjunto de calibración ADE20K mantuvo `0.694–0.718`.

### 5.3 Proyección Arquitectónica a ARM64 (Raspberry Pi 4 Cortex-A72 y Arduino UNO Q 2 GB)

A partir del perfil real de operadores ONNX ([`onnx_op_profiles.json`](outputs/onnx_op_profiles.json)):

- **`SegFormer-B0 INT8`:** grafo de **1,832 nodos** (`190 Mul`, `164 Unsqueeze`, `130 Shape`, `110 Gather`, `96 Reshape`, `76 Transpose`, `62 DynamicQuantizeLinear`, `60 ReduceMean`) con resolución de salida `1/4` (`64×80`). En Cortex-A72 (Raspberry Pi 4, ARMv8.0 **sin** instrucción `sdot` de ARMv8.2), el tráfico de `Transpose`/`Reshape`/`DynamicQuantizeLinear` penaliza severamente el ancho de banda de memoria, explicando las cadencias de ~`3–6 Hz` documentadas en `docs/RASPBERRY_PI.md`.
- **`TopFormer-Small INT8-QDQ` (`320×256`):** grafo compacto de **594 nodos** (**3.1× menos nodos**, solo `69 Conv`, `8 MatMul`, `4 Softmax`), resolución `1/8` (`32×40`) y **`199.1 MiB` RSS / `3.37 MB`**. Incluso sin aceleración `sdot`, su conteo de operaciones (`1.2G FLOPs` @ 512 → ~`0.38G` @ 320×256) es ~7× menor que SegFormer-B0, proyectando holgadamente **10–20+ FPS reales en Raspberry Pi 4** y encajando cómodo dentro de los **2 GB de RAM** de Arduino UNO Q.
- **`SeaFormer-Tiny INT8-QDQ` (`320×256`):** **`2.14 MB`**, `867` nodos (`77 Conv`, atención axial 1D), **`15.6 ms` (64 FPS)** en x86_64 — la arquitectura más rápida evaluada.

---

## 6. Reducción de Categorías (`5→4→3→2`), Umbral de Confianza y Cirugía de Cabeza

Una pregunta central de ANDA AI Lab es si conviene **reducir las categorías reconocidas** (de 150 de ADE20K o de las 5 actuales de ANDA) o entrenar una cabeza especializada. Medimos dos ángulos complementarios:

### 6.1 Ablación Semántica al Colapsar Probabilidades (`5 → 4 → 3 → 2` clases a `320×256`)

| Modelo | 5 clases (`unk/floor/wall/obs/pers`) | 4 clases (`unk/floor/static/pers`) | 3 clases (`unk/floor/hazard`) | 2 clases (`non_floor/floor`, thr=0.0) |
| --- | --- | --- | --- | --- |
| `segformer_b0` (`int8_dyn`) | `unk=14.1%`, `w↔o=6.8%`, `fIoU=0.807` | `unk=10.6%` (`-3.5 pts`), `fIoU=0.807` | `unk=9.7%` (`-4.4 pts`), `fIoU=0.807`, `fpHaz=2.8%` | `fIoU=0.809`, `fpHaz=2.8%` |
| `topformer_small` (`int8_qdq`) | `unk=13.5%`, `w↔o=10.3%`, `fIoU=0.759` | `unk=9.5%` (`-4.0 pts`), `fIoU=0.759` | `unk=8.1%` (`-5.4 pts`), `fIoU=0.759`, `fpHaz=2.9%` | `fIoU=0.761`, `fpHaz=2.9%` |
| `efficientvit_b1` (`fp32`) | `unk=14.2%`, `w↔o=7.5%`, `fIoU=0.814` | `unk=11.2%` (`-3.0 pts`), `fIoU=0.814` | `unk=9.9%` (`-4.3 pts`), `fIoU=0.814`, `fpHaz=3.7%` | `fIoU=0.817`, `fpHaz=3.7%` |
| `segnext_tiny` (`fp32`) | `unk=12.1%`, `w↔o=6.5%`, `fIoU=0.817` | `unk=9.7%` (`-2.4 pts`), `fIoU=0.817` | `unk=9.1%` (`-3.0 pts`), `fIoU=0.817`, `fpHaz=3.3%` | `fIoU=0.822`, `fpHaz=3.3%` |

**¿Qué demuestra esta ablación?**
1. Entre **`6.5%` y `11.9%`** de los píxeles de obstáculos/paredes en modo 5-clases sufren confusión **`wall ↔ obstacle`** (p. ej. puerta/armario/zocalo), que es **irrelevante para la marcha segura** porque ambos bloquean el paso.
2. Al fusionar `wall + obstacle` en **4 clases** (`unknown, floor, static_obstacle, person`), la fracción de píxeles indecisos (`unknown` < 0.50) cae **`2.4–4.0` puntos porcentuales** sin perder ni 0.001 de `floor_iou` y **conservando `person`** (útil para el TTL dinámico `person_ttl_s=6.0s` y alertas de colisión con personas).
3. Fusionar `person` en **3 clases** solo reduce `unknown` un `0.6–1.4%` adicional pero elimina la distinción persona vs mueble estático. **4 clases es la taxonomía óptima para un modelo futuro entrenado para ANDA**, y mantener 3 clases es viable si el consumidor final solo requiere navegación libre/bloqueada.

### 6.2 Cirugía Real de Cabeza (`150 → 5 → 3` canales en ONNX)

Reemplazamos la última capa `Conv 1×1` de 150 salidas por 5 y 3 canales para medir el ahorro real en inferencia + postproceso (`softmax` + `probs_to_mask`):

| Modelo (`intra_op=2`) | 150 clases (Inf / Post / Total) | 5 clases (Inf / Post / Total) | 3 clases (Inf / Post / Total) | Ahorro Total |
| --- | ---: | ---: | ---: | ---: |
| `segformer_b0` `int8_dyn` `256×192` | `75.3 / 5.3 / 82.3 ms` | `74.8 / 1.5 / 77.5 ms` | `74.2 / 1.4 / 77.0 ms` | **`-6.4%`** (post `-74%`) |
| `efficientvit_b1` `int8_qdq` `256×192` | `33.7 / 2.3 / 37.3 ms` | `34.3 / 1.6 / 37.4 ms` | `34.4 / 1.5 / 37.4 ms` | ~`0%` (cuello en backbone) |
| `topformer_small` `int8_qdq` `256×192` | `9.5 / 2.3 / 13.1 ms` | `8.4 / 1.4 / 10.9 ms` | `8.6 / 1.2 / 11.4 ms` | **`-16.8%`** (`76 → 91 FPS`) |
| `topformer_small` `int8_qdq` `320×256` | `14.9 / 2.8 / 19.6 ms` | `14.3 / 1.6 / 18.1 ms` | `13.8 / 1.4 / 17.2 ms` | **`-12.2%`** (`51 → 58 FPS`) |

**Conclusión de cirugía de cabeza:** En el pipeline actual de 150 clases, la proyección matricial `(5, 150) @ probs` ya fue optimizada en V0.2.1 (`2.3–5.3 ms`). Reducir a 4–5 clases **ahorra `1.0–3.8 ms` de postproceso** (`~12–17%` en backbones rápidos como TopFormer) y elimina la necesidad de agrupar probabilidades de 150 clases durante el entrenamiento (permitiendo además entrenar con **pérdida asimétrica directa sobre las 4 clases de ANDA**).

### 6.3 Barrido de Umbral de Confianza (`0.00 → 0.75`)

| Modelo (`320×256`) | `thr=0.00` (fIoU / Rec / fpObs) | `thr=0.35` | `thr=0.50` (V0.2.2) | `thr=0.65` | `thr=0.75` |
| --- | --- | --- | --- | --- | --- |
| `segformer_b0` (`int8_dyn`) | `0.800 / 88.9% / 5.5%` | `0.801 / 88.9% / 5.5%` | **`0.807 / 87.7% / 4.5%`** | `0.801 / 83.8% / 2.5%` | `0.785 / 80.6% / 1.5%` |
| `topformer_small` (`int8_qdq`) | `0.751 / 84.7% / 6.5%` | `0.752 / 84.6% / 6.4%` | **`0.759 / 82.8% / 4.6%`** | `0.734 / 76.5% / 2.1%` | `0.700 / 71.5% / 1.1%` |
| `efficientvit_b1` (`fp32`) | `0.797 / 91.8% / 8.0%` | `0.799 / 91.8% / 7.9%` | `0.814 / 91.1% / 6.3%` | **`0.816 / 86.2% / 3.0%`** | `0.789 / 81.1% / 1.4%` |

Subir el umbral de `0.50` a `0.65` reduce prácticamente **a la mitad** los falsos positivos peligrosos de suelo sobre obstáculos (`4.5% → 2.5%` en SegFormer-B0; `4.6% → 2.1%` en TopFormer-S; `6.3% → 3.0%` en EfficientViT-B1) a costa de aumentar `unknown` del `~14%` al `~25–26%`. En `EfficientViT-B1`, `0.65` mejora incluso el `floor_iou` global (`0.816`).

---

## 7. Auditoría Independiente de Licencias para Comercialización

Para una **futura comercialización de ANDA**, se deben separar estrictamente **código fuente**, **pesos preentrenados descargados** y **datasets usados en entrenamiento/evaluación**.

### 7.1 Licencias de Código y Runtime

| Componente | Licencia | Riesgo Comercial | Notas |
| --- | --- | --- | --- |
| `onnxruntime`, `opencv`, `numpy` | MIT / Apache-2.0 / BSD-3 | **VERDE** | Aptos para distribución comercial cumpliendo avisos de copyright. |
| Arquitectura `SegFormer` (HF `transformers`) | Apache-2.0 (implementación HF) / NVIDIA Source Code License (repo `NVlabs/SegFormer`) | **AMARILLO / ROJO** | El código original de `NVlabs/SegFormer` prohíbe uso comercial; usar solo implementaciones limpias Apache-2.0 o evitar la arquitectura si se reutilizan pesos NVIDIA. |
| Arquitectura `EfficientViT` (`mit-han-lab/efficientvit`) | **Apache-2.0** | **VERDE** | Código limpio para uso comercial. |
| Arquitectura `TopFormer` (`hustvl/TopFormer` y `PaddleSeg`) | **Apache-2.0** | **VERDE** | Código limpio para uso comercial. |
| Arquitectura `SegNeXt` (`MMSegmentation`) | Apache-2.0 con nota en `Visual-Attention-Network/SegNeXt` | **AMARILLO** | El README original incluye *"For commercial use, please contact the authors"*, creando ambigüedad legal pese al archivo `LICENSE` Apache-2.0. |
| Arquitectura `SeaFormer` (`fudan-zvg/SeaFormer`) | Sin `LICENSE` en repo original / Apache-2.0 en `PaddleSeg` | **AMARILLO-RIESGO** | Ausencia de licencia explícita en el repositorio autor original. |

### 7.2 Licencias de Pesos Preentrenados Evaluados

| Pesos Evaluados | Fuente | Licencia de Pesos + Herencia Dataset | Riesgo Comercial |
| --- | --- | --- | --- |
| `segformer-b0/b1-ade20k` | `nvidia` / `Xenova` | **NVIDIA Source Code License (Non-Commercial)** + entrenados en ADE20K + ImageNet | **ROJO (Bloqueante)** — Prohibido uso comercial explícitamente. |
| `efficientvit_seg_b1_ade20k.pt` | `han-cai/efficientvit-seg` | Pesos marcados **Apache-2.0**, pero **entrenados con ADE20K** (+ pretraining ImageNet) | **AMARILLO** — El peso hereda revisión legal por haberse entrenado sobre ADE20K. |
| `topformer_small_ade20k.pdparams` | `PaddlePaddle/PaddleSeg` | **Apache-2.0** en PaddleSeg, pero **entrenado en ADE20K** (+ ImageNet) | **AMARILLO** — Misma salvedad por entrenamiento sobre ADE20K. |
| `segnext_mscan-t_ade20k.pth` | `open-mmlab/mmsegmentation` | Nota *"contact authors for commercial use"* + entrenado en ADE20K | **AMARILLO-ROJO** — Requiere autorización o reemplazo completo. |
| `seaformer_tiny_ade20k.pdparams` | `PaddlePaddle/PaddleSeg` | Sin licencia upstream en `fudan-zvg` + entrenado en ADE20K | **AMARILLO-RIESGO** — No recomendado para producto comercial. |

### 7.3 Licencias de Datasets (Entrenamiento vs Evaluación Interna)

| Dataset | Licencia / Términos | Uso en Evaluación Lab | Uso en Entrenamiento Comercial |
| --- | --- | --- | --- |
| **ADE20K** (`scene_parse_150`) | BSD-3-Clause (código/scripts); imágenes de SUN + Places bajo términos **MIT CSAIL investigación/educación** | **VERDE** (benchmark interno I+D) | **ROJO / RESTRINGIDO** — Evitar incluirlo en modelos comerciales sin licencia expresa. |
| **SUN RGB-D** | Uso académico/investigación (agrega NYU v2, B3DO, SUN3D con distintas licencias) | **VERDE** (benchmark OOD) | **AMARILLO-ROJO** — Revisar sub-licencias antes de entrenar producto. |
| **COCO-Stuff 164K** | Imágenes MS COCO bajo **Flickr Terms of Use** + anotaciones **CC-BY 4.0** | **VERDE** (benchmark OOD) | **AMARILLO** — CC-BY en anotaciones; revisar cumplimiento de términos de imágenes. |
| **Mapillary Vistas / OpenImages / Hypersim / Datos propios ANDA Replay Lab** | Varía (OpenImages CC-BY 4.0, Hypersim CC-BY 4.0 sintético fotorrealista, **Replay Lab = 100% propio**) | N/A | **VERDE** — Alternativa comercialmente limpia para entrenamiento propio. |

> [!WARNING]
> **Conclusión legal práctica:** Para comercializar ANDA en el futuro, **no basta con cambiar de archivo `.onnx`**: cualquier peso preentrenado descargado que haya sido entrenado sobre **ADE20K** (incluidos `EfficientViT-B1` y `TopFormer-Small`) debe tratarse como *prototipo I+D (Amarillo)* hasta reentrenarse desde pesos backbone permisivos (o desde cero / pretraining con dataset comercialmente limpio + **ANDA Replay Lab**). **`SegFormer-B0/B1` está en ROJO** por licencia directa del autor (NVIDIA).

---

## 8. Estrategia de Entrenamiento Especializado (Sin Entrenar Todavía)

Los resultados experimentales **sí justifican** entrenar posteriormente un modelo especializado para ANDA cuando se acerque la etapa pre-comercial o de optimización ARM64, pero **no a ciegas**:

1. **Arquitectura recomendada:** **`TopFormer-Small`** (si la prioridad es **15–30+ FPS en Raspberry Pi 4 / Arduino UNO Q** con Apache-2.0) o **`EfficientViT-Seg-B1`** (si se dispone de aceleración NPU/GPU ligera o ARMv8.2+ y se prioriza máximo detalle fino en interiores).
2. **Cabeza especializada de 4 clases (`unknown/border, floor, static_obstacle, person`):**
   - Nuestros experimentos muestran que fusionar `wall + obstacle` elimina `~3.0–4.0%` de píxeles `unknown` y evita desperdiciar capacidad en distinguir armario vs pared, mientras conserva la clase `person` necesaria para el TTL de seguridad en `anda_ar_occupancy` / `anda_ar_v02`.
   - Mantiene compatibilidad directa con la tubería ROS 2 (solo mapear `static_obstacle -> CLASS_OBSTACLE` o mantener 5 IDs en el mensaje `mono8`).
3. **Función de pérdida asimétrica orientada a seguridad:**
   - Ponderar **3×–5×** la penalización cuando un píxel de `obstacle`, `stairs` o `person` se predice como `floor` (FP peligroso), combinando `CrossEntropy` ponderada + `Focal/Lovász` o `Dice` sobre la clase `floor` y una máscara de peso extra en **bandas de escaleras/bordes inferiores** de objetos (donde V0.2/V0.2.2 ancla los contactos con el suelo).
4. **Destilación de conocimiento (Teacher → Student) + Curación de Datos:**
   - Usar un profesor de alta precisión offline (p. ej. `SegFormer-B4/B5` o `Mask2Former-Swin-L` o `SegNeXt-B` únicamente como generador de pseudo-etiquetas sobre frames sin etiquetar en fase interna, revisando términos de uso si se busca peso limpio, o directamente etiquetas limpias humanas/sintéticas) + mezcla de datos comercialmente trazables (p. ej. **OpenImages/COCO limpio + datos sintéticos `anda_sim`/Hypersim + secuencias reales grabadas con `ANDA Replay Lab`** de Codex en interiores reales con webcam/gafas).
   - Incluir explícitamente **escaleras, alfombras, suelos reflectantes, piernas/personas parciales y cambios de iluminación** (los puntos débiles observados en el benchmark).
5. **Quantization-Aware Training (QAT) desde el inicio:**
   - Nuestro experimento demostró que la PTQ ingenua degrada `EfficientViT-B1` (`0.814 → 0.580`) y `TopFormer-S` en interiores (`0.656 → 0.604`), mientras que **QAT** (en PyTorch `torch.ao.quantization` / `QDQ`) permite calibrar las escalas de activación de atención lineal y cabezas `Conv` durante las últimas `10–20%` épocas, alcanzando paridad `< 1%` frente a FP32 en **INT8 estático `QDQ`** listo para ARM64 NEON.
6. **Criterios cuantitativos Go/No-Go antes de reemplazar `SegFormer-B0 INT8` en producción:**
   - `floor_iou >= 0.80` global y `>= 0.72` en interiores + OOD (`ANDA Replay Lab` + `SUN RGB-D`).
   - `fp_floor_on_obstacle_rate <= 0.04` y `fp_floor_on_stairs_rate <= 0.03` (igual o más seguro que `SegFormer-B0`).
   - `person_image_recall >= 0.75`.
   - Latencia en contenedor `localhost/anda-ros-ar:jazzy` (`intra_op=2`) **<= 25 ms** en x86_64 y **>= 10 FPS sostenidos en Raspberry Pi 4** en modo INT8 QDQ, con `RSS <= 220 MiB`.

---

## 9. Comparativas Visuales y Gráficas

Los paneles muestran `RGB | Ground Truth ANDA | Modelos` en la fila superior y el **mapa de seguridad** en la fila inferior (**magenta = falso positivo peligroso de suelo sobre obstáculo, escalera, pared o persona**; verde = suelo correcto; cian = suelo omitido):

### Escenarios reales representativos (`320×256`)

![Comparativa interior ADE20K](outputs/figures/panel_ade20k_indoor_00.jpg)

![Comparativa escaleras ADE20K (estrés de seguridad)](outputs/figures/panel_ade20k_stairs_02.jpg)

![Comparativa exterior ADE20K con personas](outputs/figures/panel_ade20k_outdoor_00.jpg)

![Comparativa fuera de dominio SUN RGB-D interior](outputs/figures/panel_sunrgbd_indoor_00.jpg)

![Comparativa fuera de dominio COCO-Stuff interior](outputs/figures/panel_cocostuff_indoor_00.jpg)

### Efecto de resolución (`256×192` vs `320×256` vs `384×288`)

![Comparativa de resoluciones SegFormer-B0 vs EfficientViT-B1](outputs/figures/panel_resolution_comparison.jpg)

### Fronteras de Pareto y Ablaciones

![Pareto Floor IoU vs Latencia CPU](outputs/figures/pareto_floor_iou_vs_latency.png)

![Pareto Seguridad FP Obstáculos vs Latencia](outputs/figures/pareto_safety_fp_vs_latency.png)

![Ahorro por cirugía de cabeza 150 a 5 y 3 clases](outputs/figures/head_reduction_speedup.png)

![Curva umbral de confianza vs seguridad](outputs/figures/confidence_threshold_tradeoff.png)

---

## 10. Reproducibilidad y Artefactos Generados

- Scripts ejecutables en contenedores efímeros sin tocar `/dev/video*` ni los paquetes de producción (`src/`): [`run_lab.sh`](run_lab.sh), [`Containerfile.export`](Containerfile.export), [`fetch_datasets.py`](fetch_datasets.py), [`export_models.py`](export_models.py), [`evaluate_models.py`](evaluate_models.py), [`benchmark_runtime.py`](benchmark_runtime.py), [`visualize_comparisons.py`](visualize_comparisons.py).
- Resultados crudos y manifiestos versionados: [`dataset_manifest.json`](outputs/dataset_manifest.json), [`export_verification.json`](outputs/export_verification.json), [`onnx_op_profiles.json`](outputs/onnx_op_profiles.json), [`eval_summary.csv`](outputs/eval_summary.csv), [`eval_results.json`](outputs/eval_results.json), [`benchmark_summary.csv`](outputs/benchmark_summary.csv), [`benchmark_results.json`](outputs/benchmark_results.json).
- Pruebas unitarias (`pytest`): [`test_ai_lab.py`](test_ai_lab.py) junto a `src/anda_ar_perception/test/test_perception.py`.

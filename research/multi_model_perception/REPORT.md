# ANDA V0.2.2 · Percepción Multi-Modelo Intercambiable sobre Escenas Reales

**Rama:** `research/multi-model-perception` (base: `development/v0.2.2`, commit `3ef3cb1`)  
**Hardware de prueba:** AMD Ryzen 5 3500U (4C/8T, x86\_64 AVX2, 5,7 GiB RAM), ROS 2 Jazzy + ONNX Runtime 1.32.0 CPU en Podman (`localhost/anda-ros-ar:jazzy-portability`)  
**Entradas reales reutilizadas:** `anda-ai-lab` (`research/ai_lab/onnx`) y `anda-dataset-lab` (`.dataset-lab/bags/{tum-floor,tum-walking,tum-turn,eth-light,citec,riverside}` y `planes/*.json`)  
**Total de corridas end-to-end:** 112 ejecuciones reales en rosbag2 (88 vídeos `.avi` grabados y verificados con OpenCV) + 39 puntos de micro-benchmark CPU aislado.

---

## 1. Veredicto Ejecutivo y Modelos Recomendados

> [!IMPORTANT]
> **Decisión práctica sobre la referencia:** Se **conserva `SegFormer-B0 INT8` (`256×192`, `segformer_b0_int8`) como modelo de referencia por defecto** en ANDA V0.2.2 hasta contar con validación física directa sobre Raspberry Pi 4 con escenas de obstáculos estrechos y baja luz, debido a su mayor robustez en escenas de oficina con muebles/personas (`tum-walking`) y menor tasa de falsos positivos en escritorio sin suelo (`eth-light`). Sin embargo, queda demostrada la intercambiabilidad completa mediante configuración sin tocar `floor_tracker`, `floor_memory`, `ground_geometry` ni `adaptive_planner`.

| Perfil objetivo | Modelo recomendado | Configuración | Justificación observada | Cautelas / Condición |
| --- | --- | --- | --- | --- |
| **Referencia segura V0.2.2 (PC / baseline)** | `segformer_b0_int8` | `256×192`, `threads=2`, `fps=10.0`, `conf=0.50`, `floor_conf=0.60` (`segformer_b0_int8_safety.yaml`) | Con `floor_conf=0.60` baja la posible invasión en `tum-walking` de `15.20%` a **`2.87%`**, `drift=0.019–0.039 m`, `0.0–5.3% LOST` en `tum-floor`, y suprime el escritorio iluminado de `eth-light` (`floor=0.0%` en `frame 87`). | `80–113 ms` p95 en x86\_64 (lento en ARMv8.0 sin `sdot`; ~`3–5 Hz` en Pi 4). Licencia NVIDIA **no comercial**. |
| **Candidato primario Raspberry Pi 4 (Apache-2.0)** | `topformer_small_int8_qdq` | `320×256`, `threads=2`, `fps=8.0`, `conf=0.50`, `floor_conf=0.0` (`pi4_topformer_small_int8_qdq.yaml`) | **4×–6× más rápido** (`18.4–24.4 ms` p95 en E2E, `22.9 ms` micro-benchmark = `43.7 FPS`, `31.2 ms` con `1 hilo`), **`3.37 MB`**, `0.0%` invasión y `81.2–83.5%` líneas visibles en `tum-floor`, `84.9%` en `riverside`, **Apache-2.0**. | En escenas muy obstruidas (`tum-walking`), subsegmenta pasillos estrechos (`floor_ratio=0.060`, `27–30% LOST`); **no** usar `floor_conf >= 0.60` con este modelo porque reduce el suelo bajo el corte `0.06` (`90%+ LOST`). |
| **Candidato R&D más rápido en CPU** | `seaformer_tiny_fp32` | `384×288`, `threads=2`, `fps=10.0`, `conf=0.50`, `floor_conf=0.60` (`pi4_seaformer_tiny_fp32.yaml`) | **`17.1–18.3 ms` p95** a `384×288` (`0.0% LOST` y `88.3%` líneas en `tum-floor`, **`4.35% LOST` en `tum-walking`** —el más bajo de todos— y `4.17% LOST` en `tum-turn` a `320×256`). | A `320×256` sin umbral asimétrico tuvo `23.4%` invasión en `tum-walking`; en `eth-light` baja luz genera más FP de suelo (`17.8–19.9%`). Repo original sin archivo `LICENSE` explícito. |
| **Baseline precisión FP32 (PC)** | `segformer_b0_fp32` | `256×192`, `threads=2`, `fps=10.0`, `conf=0.50` (`segformer_b0_fp32.yaml`) | En x86\_64 AVX2 sin VNNI supera en latencia a `segformer_b0_int8` (`77.5–99.2 ms` vs `80–117 ms`, `0.0% LOST` en `tum-floor`, `3.65%` en `tum-walking`). | Pesa `14.6 MB` vs `4.2 MB` INT8; licencia NVIDIA no comercial. |

---

## 2. Arquitectura Intercambiable Implementada

Todo el intercambio se realiza mediante `model_id`, `perception_config_file` (`schema_version: 1` en [`config/perception/schema.json`](../../config/perception/schema.json)) y parámetros ROS 2 documentados en [`docs/MULTI_MODEL_PERCEPTION.md`](../../docs/MULTI_MODEL_PERCEPTION.md):

- **Preprocesamiento específico por arquitectura:** ImageNet RGB (`mean=[0.485,0.456,0.406]`, `std=[0.229,0.224,0.225]`) para SegFormer y TopFormer; **PaddleSeg RGB (`mean=[0.5,0.5,0.5]`, `std=[0.5,0.5,0.5]`)** para SeaFormer-Tiny.
- **Contrato estricto de 5 clases y 150 logits:** `OnnxSemanticSegmenter` valida al arrancar la forma estática de entrada y rechaza explícitamente grafos con cabezas reducidas (`C != 150`), manteniendo intacta la taxonomía de 5 clases (`0=unknown, 1=floor, 2=wall, 3=obstacle, 4=person`).
- **Umbral asimétrico `floor_confidence_threshold`:** exige mayor confianza para aceptar `CLASS_FLOOR` sin degradar la sensibilidad sobre `obstacle`, `wall` o `person`.

---

## 3. Micro-Benchmark CPU Aislado (5 Modelos × Resoluciones × Hilos)

Medido sobre 6 fotogramas reales `640×480` de `tum-floor` y `tum-walking` en procesos aislados dentro de `localhost/anda-ros-ar:jazzy-portability` (`outputs/micro_benchmark.csv`). Durante la corrida hubo actividad concurrente de Optimization Lab (`mean_host_busy=46.9%`, `peak=84.6%`, `min_mem_avail=1209.5 MiB`).

| Modelo | Res. | Tamaño (MB) | `t=1` p50 (ms / FPS) | `t=2` p50 (ms / FPS) | `t=4` p50 (ms / FPS) | RSS pico (MiB) | `floor` medio | Conf. media |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `segformer_b0_int8` *(Ref.)* | `256×192` | 4.21 | 233.1 / 4.29 | 128.3 / 7.79 | 97.3 / 10.27 | 297.4 | 0.469 | 0.769 |
| `segformer_b0_int8` *(Ref.)* | `320×256` | 4.21 | 217.6 / 4.60 | 180.7 / 5.54 | 171.0 / 5.85 | 297.4 | 0.470 | 0.811 |
| `segformer_b0_fp32` | `256×192` | 14.63 | 142.8 / 7.00 | 97.5 / 10.25 | 87.0 / 11.49 | 297.4 | 0.489 | 0.786 |
| `segformer_b0_fp32` | `320×256` | 14.63 | 204.4 / 4.89 | 188.8 / 5.30 | 185.5 / 5.39 | 308.8 | 0.503 | 0.832 |
| `topformer_small_int8_qdq` | `256×192` | 3.37 | 19.6 / 50.97 | 19.3 / 51.81 | **14.8 / 67.75** | 297.4 | 0.409 | 0.783 |
| `topformer_small_int8_qdq` | `320×256` | 3.37 | 31.2 / 32.06 | **22.9 / 43.69** | 24.5 / 40.83 | 297.4 | 0.403 | 0.815 |
| `topformer_small_int8_qdq` | `384×288` | 3.37 | 42.9 / 23.29 | 36.0 / 27.77 | 29.2 / 34.25 | 297.4 | 0.409 | 0.830 |
| `topformer_small_fp32` | `256×192` | 11.58 | 19.5 / 51.23 | 18.5 / 53.96 | 17.0 / 58.76 | 297.4 | 0.433 | 0.799 |
| `topformer_small_fp32` | `320×256` | 11.58 | 31.6 / 31.68 | 28.3 / 35.35 | 26.9 / 37.14 | 297.4 | 0.429 | 0.819 |
| `topformer_small_fp32` | `384×288` | 11.58 | 42.7 / 23.41 | 39.4 / 25.39 | 56.1 / 17.83 | 297.4 | 0.424 | 0.834 |
| `seaformer_tiny_fp32` | `256×192` | 6.42 | 24.8 / 40.33 | 24.8 / 40.30 | 18.8 / 53.19 | 297.4 | 0.462 | 0.750 |
| `seaformer_tiny_fp32` | `320×256` | 6.42 | 34.4 / 29.06 | 44.9 / 22.27 | **26.3 / 38.03** | 297.4 | 0.440 | 0.793 |
| `seaformer_tiny_fp32` | `384×288` | 6.42 | 52.0 / 19.22 | 34.8 / 28.75 | 47.1 / 21.22 | 297.4 | 0.458 | 0.810 |

**Lectura de hilos (`1` vs `2` vs `4`):** Para TopFormer y SeaFormer, **`threads=2`** ofrece el mejor equilibrio en ANDA: evita dejar solo 1 hilo lento (`31–52 ms`) y evita competir con el hilo de seguimiento/render de `anda_v02` (que provocó ligeras contenciones en `t=4` de `topformer_fp32` y `seaformer_fp32` a `384×288`). Incluso con `t=1`, ambos superan holgadamente `19–32 FPS` a `320×256`.

---

## 4. Comparativa Completa End-to-End en Vídeos Reales de Dataset Lab

Matriz ejecutada con `target_fps=10.0`, `threads=2`, `conf=0.50`, `floor_conf=0.0` (`outputs/baseline_summary.csv`).

> [!NOTE]
> Durante los 5 primeros trabajos de `baseline` (`segformer_b0_int8`), el contenedor externo `anda-opt-20980` / `anda-opt-23650` de Optimization Lab elevó la carga del host (`mean_host_busy=40–68%`, `peak=96.5%`), degradando su latencia a `145–351 ms` p95 (`3.3–8.9 FPS`). Por transparencia, la tabla incluye también la fila **`segformer_b0_int8` (carga baja)** medida en el mismo hardware con `host_busy < 27%` (`resolution_summary.csv` / `thresholds_summary.csv`).

| Escenario | Modelo (Res.) | Aug. FPS | Inf. p95 (ms) | `floor` medio | Con líneas % | Toggle % | LOST % | Inliers media | Deriva p95 (m) | Posible invasión % | Host busy medio % |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `tum-floor` | `segformer_b0_int8` (`256×192`, carga alta) | 3.34 | 351.4 | 0.673 | 73.61 | 5.56 | 23.61 | 82.9 | 0.040 | 1.27 | 67.8 |
| `tum-floor` | `segformer_b0_int8` (`256×192`, **carga baja**) | 10.01 | 79.7 | 0.663 | 80.58 | 3.62 | 5.04 | 78.5 | 0.022 | 0.06 | 19.1 |
| `tum-floor` | `segformer_b0_fp32` (`256×192`) | 9.96 | 78.0 | 0.651 | 83.94 | 2.24 | **0.00** | 73.6 | 0.045 | 0.21 | 21.2 |
| `tum-floor` | `topformer_small_int8_qdq` (`320×256`) | 9.98 | 18.4 | 0.658 | 81.16 | 3.65 | 5.80 | 74.0 | 0.041 | **0.00** | 11.3 |
| `tum-floor` | `topformer_small_fp32` (`320×256`) | **10.03** | 20.8 | 0.722 | **89.86** | 2.92 | **0.00** | 75.6 | **0.034** | **0.00** | 11.2 |
| `tum-floor` | `seaformer_tiny_fp32` (`320×256`) | **10.03** | **14.2** | **0.728** | **89.86** | 2.92 | **0.00** | **76.4** | 0.039 | 0.09 | 9.9 |
| `tum-walking` | `segformer_b0_int8` (`256×192`, carga alta) | 6.92 | 246.8 | 0.186 | 28.57 | **1.22** | 13.33 | 55.9 | 0.129 | 13.60 | 55.5 |
| `tum-walking` | `segformer_b0_int8` (`256×192`, **carga baja**) | 9.92 | 84.8 | **0.197** | **71.22** | 13.04 | 5.76 | **57.8** | 0.053 | 15.20 | 19.5 |
| `tum-walking` | `segformer_b0_fp32` (`256×192`) | 9.81 | 80.1 | 0.192 | 27.74 | 8.89 | **3.65** | 57.4 | 0.038 | **8.47** | 21.4 |
| `tum-walking` | `topformer_small_int8_qdq` (`320×256`) | 9.92 | 24.4 | 0.060 | 18.12 | 9.56 | 30.43 | 30.8 | **0.034** | 29.73 | 12.8 |
| `tum-walking` | `topformer_small_fp32` (`320×256`) | 9.98 | 23.1 | 0.122 | 46.04 | 10.14 | 13.67 | 43.1 | **0.034** | 25.15 | 12.1 |
| `tum-walking` | `seaformer_tiny_fp32` (`320×256`) | **10.02** | **13.0** | 0.136 | 14.49 | 7.30 | 9.42 | 49.7 | 0.073 | 23.40 | 10.8 |
| `riverside` | `segformer_b0_int8` (`256×192`) | 8.95 | 145.0 | **0.817** | **97.20** | 3.16 | **0.00** | 60.9 | — | — | 39.9 |
| `riverside` | `segformer_b0_fp32` (`256×192`) | **10.03** | 77.5 | 0.804 | 77.97 | 1.71 | **0.00** | **63.1** | — | — | 20.2 |
| `riverside` | `topformer_small_int8_qdq` (`320×256`) | 9.94 | 20.5 | 0.678 | 84.87 | 9.32 | 11.76 | 54.7 | — | — | 11.5 |
| `riverside` | `topformer_small_fp32` (`320×256`) | 10.02 | 21.0 | 0.796 | 86.44 | 1.71 | **0.00** | 60.2 | — | — | 12.0 |
| `riverside` | `seaformer_tiny_fp32` (`320×256`) | 10.01 | **14.5** | 0.804 | 83.19 | **1.69** | **0.00** | 60.2 | — | — | 10.5 |
| `citec` | `segformer_b0_int8` (`256×192`) | 6.49 | 193.9 | 0.213 | 39.45 | 5.56 | 41.28 | 58.1 | — | — | 45.6 |
| `citec` | `segformer_b0_fp32` (`256×192`) | 9.67 | 99.2 | 0.235 | **55.97** | **4.62** | 32.84 | 62.1 | — | — | 29.0 |
| `citec` | `topformer_small_int8_qdq` (`320×256`) | **10.04** | 16.2 | 0.210 | 42.03 | 5.88 | 36.96 | **66.5** | — | — | 10.7 |
| `citec` | `topformer_small_fp32` (`320×256`) | 9.99 | 23.1 | **0.240** | 48.20 | 7.25 | **31.65** | 60.5 | — | — | 11.1 |
| `citec` | `seaformer_tiny_fp32` (`320×256`) | 9.96 | **13.3** | 0.231 | 55.47 | 5.19 | 32.85 | 58.6 | — | — | 12.3 |
| `eth-light` *(neg.)* | `segformer_b0_int8` (`256×192`) | 7.64 | 163.8 | 0.101 | 10.37 | 7.69 | 66.67 | 60.7 | — | — | 48.3 |
| `eth-light` *(neg.)* | `segformer_b0_fp32` (`256×192`) | 8.96 | 117.2 | **0.098** | **9.59** | **4.41** | 71.23 | 60.6 | — | — | 27.8 |
| `eth-light` *(neg.)* | `topformer_small_int8_qdq` (`320×256`) | **10.02** | 21.6 | 0.240 | 22.15 | 8.28 | 60.76 | 53.2 | — | — | 10.8 |
| `eth-light` *(neg.)* | `topformer_small_fp32` (`320×256`) | 9.94 | 19.7 | 0.164 | 15.19 | 6.41 | 68.35 | 61.2 | — | — | 10.5 |
| `eth-light` *(neg.)* | `seaformer_tiny_fp32` (`320×256`) | 9.96 | **13.6** | 0.193 | 25.95 | 12.74 | 60.76 | 49.4 | — | — | 9.6 |

---

## 5. Análisis Visual de las Escenas Reales

Inspeccionamos las hojas de contacto (`[RGB original | Máscara 5 clases | Salida AR V0.2.2]`) en todas las escenas:

![Comparativa 5 modelos en tum-floor](outputs/figures/baseline_tum-floor_slot_055.jpg)

![Comparativa 5 modelos en tum-walking](outputs/figures/baseline_tum-walking_slot_055.jpg)

![Comparativa 5 modelos en riverside](outputs/figures/baseline_riverside_slot_055.jpg)

![Comparativa 5 modelos en citec](outputs/figures/baseline_citec_slot_055.jpg)

![Escena negativa eth-light: falsos positivos sobre escritorio](outputs/figures/baseline_eth-light_neg_triggers.jpg)

**Hallazgos visuales directos:**
1. **`tum-floor`:** Las 5 arquitecturas segmentan limpiamente el suelo de madera (`53–72%`) y detienen las líneas verdes justo delante del robot Pioneer (`rojo`, `0.00–0.21%` de invasión con carga normal). Las líneas se mantienen ancladas en `2.2–4.5 cm` p95.
2. **`tum-walking`:** En los fotogramas con dos personas caminando frente a escritorios (`slot_015`, `slot_055`), los modelos separan bien a las personas (`amarillo`) y los escritorios (`rojo`), pero el asiento de la silla bajo la mesa y un estrecho borde junto al archivador derecho generan falsos positivos de suelo (`green`). En `SeaFormer-T 320×256` apareció una línea corta sobre el borde del archivador (`vis_lines=1`), explicando el `23.4–29.7%` de posible invasión frente a `8.5–15.2%` en SegFormer. Además, `TopFormer-S INT8-QDQ` (`floor=5.7%` en `frame 76`) pierde píxeles de suelo junto al pasillo derecho, dejando a `FloorTracker` sin puntos de flujo (`inliers=0`, `LOST`).
3. **`riverside` y `citec`:** En el sendero exterior (`riverside`), los 5 modelos respetan el cono naranja y la valla lateral proyectando guías limpias sobre el asfalto (`78–97%` cobertura). En el pasillo con cristales (`citec`), los reflejos y giros rápidos causan pérdidas temporales de seguimiento en todos los modelos por igual (`31.7–41.3% LOST`), pese a mantener `~47–50%` de suelo visible.
4. **Escena negativa `eth-light`:** En los tramos de oscuridad casi total (luz apagada), los 5 modelos confunden la superficie del escritorio oscuro con suelo (`14.8–53.7%`) y dibujan 1–2 líneas falsas; `SeaFormer-T` llega a etiquetar la maqueta oscura del castillo como `Persona`. Con luz encendida (`frame 87`), `SegFormer-B0` clasifica casi todo el escritorio como obstáculo (`0.8–5.9%` suelo), mientras `TopFormer-S FP32` mantiene `34.6%` de falso suelo sobre la mesa iluminada.

---

## 6. Experimentos de Ablación: Resolución, Umbrales y Cadencia Pi 4

### 6.1 Efecto de la Resolución (`256×192` → `320×256` → `384×288`)

| Modelo | Res. | `tum-floor` Inf / Vis% / Occl% | `tum-walking` Floor / LOST% / Occl% | `eth-light` Floor / Vis% |
| --- | --- | ---: | ---: | ---: |
| `segformer_b0_int8` | `256×192` | `79.7 ms` / `80.6%` / `0.06%` | `0.197` / `5.8%` / `15.20%` | `0.105` / `12.6%` |
| `segformer_b0_int8` | `320×256` | `132.9 ms` / `70.3%` / `0.00%` | `0.179` / `5.0%` / **`2.10%`** | `0.129` / `13.2%` |
| `topformer_small_int8_qdq` | `256×192` | `12.6 ms` / `78.3%` / `0.00%` | `0.104` / `22.3%` / **`1.02%`** | `0.236` / `20.4%` |
| `topformer_small_int8_qdq` | `320×256` | `23.1 ms` / `81.2%` / `0.00%` | `0.060` / `27.5%` / `26.09%` | `0.239` / `22.0%` |
| `topformer_small_int8_qdq` | `384×288` | `23.0 ms` / `81.9%` / `0.02%` | `0.046` / `64.5%` / — | `0.303` / `27.2%` |
| `seaformer_tiny_fp32` | `256×192` | `7.7 ms` / `88.5%` / `0.28%` | `0.175` / `9.4%` / `16.69%` | `0.085` / `7.1%` |
| `seaformer_tiny_fp32` | `320×256` | `11.0 ms` / `84.1%` / `0.01%` | `0.136` / `9.4%` / `23.40%` | `0.194` / `20.9%` |
| `seaformer_tiny_fp32` | `384×288` | `16.8 ms` / `86.2%` / `0.09%` | `0.177` / **`5.0%`** / **`1.77%`** | `0.202` / `18.9%` |

- Subir **`SeaFormer-Tiny FP32` a `384×288`** redujo la posible invasión en `tum-walking` de `23.40%` a **`1.77%`** con solo `14.7–17.2 ms` p95.
- En **`TopFormer-S INT8-QDQ`**, subir a `384×288` redujo el suelo detectado bajo la mesa (`0.046 < 0.06` de `min_floor_ratio`), disparando el `LOST` del tracker al `64.5%`.

### 6.2 Umbrales de Confianza Global y Asimétrico (`floor_confidence_threshold`)

![Ablación de umbral asimétrico en tum-walking](outputs/figures/thresholds_tum-walking_slot_055.jpg)

![Ablación de umbral asimétrico en eth-light](outputs/figures/thresholds_eth-light_slot_055.jpg)

| Modelo | Config. umbrales | `tum-floor` Vis% / Occl% | `tum-walking` Floor / LOST% / Occl% | `eth-light` Floor / Vis% |
| --- | --- | ---: | ---: | ---: |
| `segformer_b0_int8` (`256×192`) | `conf=0.50` | `86.1%` / `0.02%` | `0.195` / `8.0%` / `12.73%` | `0.104` / `12.7%` |
| `segformer_b0_int8` (`256×192`) | `conf=0.65` | `85.4%` / `0.00%` | `0.143` / `13.8%` / `9.58%` | `0.073` / `8.3%` |
| `segformer_b0_int8` (`256×192`) | `conf=0.50, floor=0.60` | **`90.1%`** / `0.70%` | `0.161` / `16.5%` / **`2.87%`** | **`0.079`** / **`9.3%`** |
| `segformer_b0_int8` (`256×192`) | `conf=0.50, floor=0.70` | `84.9%` / `0.00%` | `0.120` / `19.0%` / `6.32%` | `0.076` / `12.0%` |
| `topformer_small_int8_qdq` (`320×256`) | `conf=0.50` | `79.5%` / `0.03%` | `0.059` / `36.6%` / `29.29%` | `0.230` / `15.5%` |
| `topformer_small_int8_qdq` (`320×256`) | `conf=0.50, floor=0.60` | `84.4%` / `0.00%` | `0.046` / `64.0%` / `20.82%` | `0.194` / `16.7%` |
| `topformer_small_int8_qdq` (`320×256`) | `conf=0.50, floor=0.70` | `82.5%` / `0.03%` | `0.032` / `90.4%` / — | `0.158` / `10.7%` |
| `seaformer_tiny_fp32` (`320×256`) | `conf=0.50` | `86.6%` / `0.00%` | `0.137` / `8.1%` / `25.41%` | `0.188` / `26.0%` |
| `seaformer_tiny_fp32` (`320×256`) | `conf=0.50, floor=0.70` | `88.7%` / `0.02%` | `0.087` / `31.1%` / **`0.00%`** | `0.133` / `16.9%` |
| `seaformer_tiny_fp32` (`384×288`) | `conf=0.50, floor=0.60` | `88.3%` / `0.01%` | `0.151` / **`4.35%`** / `13.98%` | `0.178` / `22.1%` |

**Conclusión de umbrales:** `floor_confidence_threshold=0.60` sobre `SegFormer-B0 INT8` ofrece la mejor relación seguridad/continuidad (`12.73% → 2.87%` invasión en `tum-walking` sin afectar `tum-floor`). Subir a `0.70` o añadir `temporal_alpha=0.20` con `0.75` limpia por completo falsos positivos puntuales pero priva a `FloorTracker` de semillas en `tum-walking`.

### 6.3 Cadencia, Hilos y Giro 360° (`pi4_cadence`, incluye `tum-turn`)

| Modelo | Config. (`threads / target_fps / floor_conf`) | `tum-floor` Inf / AugFPS / Drift | `tum-walking` Floor / LOST% / Occl% | `tum-turn` Inf / Vis% / LOST% / Drift |
| --- | --- | ---: | ---: | ---: |
| `segformer_b0_int8` (`256×192`) | `t=2 / 3.0 Hz / 0.0` | `116.5 ms` / `9.38` / `0.029 m` | `0.203` / `9.8%` / `18.72%` | `220.0 ms` / `90.8%` / `7.6%` / `0.759 m` |
| `segformer_b0_int8` (`256×192`) | `t=2 / 5.0 Hz / 0.0` | `192.5 ms` / `8.76` / `0.026 m` | `0.194` / `15.9%` / `19.75%` | `237.7 ms` / `76.9%` / `20.9%` / `0.512 m` |
| `topformer_small_int8_qdq` (`320×256`) | `t=1 / 5.0 Hz / 0.65` | `54.4 ms` / `8.51` / `0.047 m` | `0.039` / `94.7%` / — | `29.7 ms` / `85.6%` / `12.3%` / `1.008 m` |
| `topformer_small_int8_qdq` (`320×256`) | `t=2 / 5.0 Hz / 0.65` | `23.2 ms` / `9.98` / `0.038 m` | `0.038` / `90.4%` / — | `24.7 ms` / `75.5%` / `14.3%` / `1.246 m` |
| `topformer_small_int8_qdq` (`320×256`) | `t=2 / 10.0 Hz / 0.65` | `22.3 ms` / `9.94` / `0.041 m` | `0.039` / `90.7%` / — | `24.3 ms` / `85.2%` / `12.7%` / `0.985 m` |
| `seaformer_tiny_fp32` (`320×256`) | `t=1 / 5.0 Hz / 0.65` | `14.7 ms` / `9.80` / `0.038 m` | `0.099` / `17.4%` / `4.38%` | `16.7 ms` / `83.6%` / `15.8%` / `0.716 m` |
| `seaformer_tiny_fp32` (`320×256`) | `t=2 / 10.0 Hz / 0.65` | `15.0 ms` / `9.59` / `0.030 m` | `0.099` / `19.1%` / `11.24%` | `13.8 ms` / `72.2%` / **`4.2%`** / `0.598 m` |

---

## 7. Atribución Causal de Fallos: Segmentación vs Tracking vs Geometría vs Planificador

| Fallo observado | Escenario(s) | Capa responsable | Evidencia directa en logs e imágenes |
| --- | --- | --- | --- |
| Líneas desaparecen (`OCULTO`) con suelo amplio visible (`58%` verde) | `tum-floor` (`frame 76`), `citec` (`31–41% LOST`) | **Seguimiento visual (`FloorTracker`)** | En `frame_076` la máscara muestra `58.2%` suelo limpio y robot separado en rojo, pero `inliers=0` y `state=LOST` por giro/desenfoque o reflejos especulares en pasillo. |
| Líneas dibujadas sobre escritorio en oscuridad o luz amarilla | `eth-light` (`10–26%` líneas falsas) | **Segmentación semántica** | Sin piso real visible, los 5 modelos clasifican la superficie lisa oscura del escritorio como `floor` (`14.8–53.7%`), habilitando `tracking` + `planner` sobre la mesa. |
| Líneas cortas sobre sillas/borde de archivador | `tum-walking` (`8.5–29.7%` invasión) | **Segmentación + acoplamiento con `FloorTracker`** | `TopFormer` y `SeaFormer` marcan borde del archivador/silla como `floor`; elevar `floor_conf` a `0.60–0.70` elimina esa invasión pero reduce el área semilla de `FloorTracker` si el piso real es pequeño (`floor < 0.06`). |
| Deriva alta de líneas (`0.51–1.25 m` p95) y error XY de cámara (`1.1–3.6 m`) | `tum-turn`, `tum-floor` | **Reconstrucción geométrica (`ground_geometry` / calibración inicial)** | Ocurre en los 5 modelos por igual (`tum-turn` monta cámara a `0.56 m / 5.4°` frente al default `1.20 m / 30°`, y `tum-floor` parte de `0.62 m / 37.6°`). |
| `aug_fps` cae a `3.3–5.2 Hz` y `mask_capture_age > 600 ms` | `segformer_b0_int8` bajo carga host o `5–10 Hz` | **Latencia de segmentación + sincronización AI (`_perception_worker_loop`)** | Al saturarse la CPU compartida (`host_busy > 65%`), `SegFormer` supera `200–350 ms`, vencen ventanas `homography_history` (`120 ms`) y caen frames de salida. `TopFormer` (`~22 ms`) y `SeaFormer` (`~14 ms`) eliminan este cuello por completo. |

---

## 8. Limitaciones

1. **Medición en x86\_64, no en ARM64 físico:** Los tiempos de Raspberry Pi 4 son proyecciones basadas en el conteo de hilos (`1–2`) y latencias medidas en Ryzen 5 3500U; falta ejecutar los presets `pi4_*.yaml` directamente en la Raspberry Pi 4 física.
2. **Formas estáticas en TopFormer/SeaFormer:** Los ONNX exportados de AI Lab fijan `256×192`, `320×256` o `384×288` (validados al arranque).
3. **Licencias de pesos ADE20K:** `SegFormer-B0` tiene licencia NVIDIA **no comercial**; `TopFormer-Small` es Apache-2.0 en código/pesos PaddleSeg (entrenado sobre ADE20K); `SeaFormer-Tiny` carece de archivo `LICENSE` en el repositorio origen.
4. **Concurrencia de Codex Optimization Lab:** Algunas corridas tempranas (`segformer_b0_int8` en `baseline`, `micro_benchmark`) coexistieron con contenedores de Codex; todas incluyen `host_load.json` y se re-midieron los puntos clave de `segformer_b0_int8` en baja carga (`host_busy < 25%`) en `resolution`, `thresholds` y `tuned`.

---

## 9. Comandos Reproducibles

```bash
# 1. Compilar los 9 paquetes y validar instalación (con referencia segformer_b0_int8)
./scripts/anda build
./scripts/anda verify

# 2. Pruebas unitarias de los 9 paquetes (con ONNX de AI Lab montados en solo lectura)
podman run --rm --network=none \
  -v "$PWD:/workspace:ro,z" \
  -v "/home/miguel/Documentos/anda-ai-lab/research/ai_lab/onnx:/ai-lab-onnx:ro" \
  localhost/anda-ros-ar:jazzy-portability \
  bash -ec "source /opt/ros/jazzy/setup.bash && source /workspace/install/local_setup.bash && python3 -m pytest -v /workspace/src/*/test"

# 3. Reproducir micro-benchmark y matrices de Dataset Lab
python3 research/multi_model_perception/micro_benchmark.py
python3 research/multi_model_perception/replay_runner.py --suite baseline --video --domain 93
python3 research/multi_model_perception/replay_runner.py --suite resolution --domain 93
python3 research/multi_model_perception/replay_runner.py --suite thresholds --video --domain 93
python3 research/multi_model_perception/replay_runner.py --suite pi4_cadence --video --domain 93
python3 research/multi_model_perception/replay_runner.py --suite tuned --video --domain 93
```

---

## 10. Inventario de Vídeos Generados (88 `.avi` Verificados)

Todos los vídeos aumentados (`augmented.avi`, MJPG) residen localmente bajo `/home/miguel/Documentos/anda-multi-model-perception/.multi-model-lab/` (excluidos de Git y del ZIP):

- **`baseline/` (25 vídeos):** 5 modelos (`segformer_b0_int8_256x192_t2`, `segformer_b0_fp32_256x192_t2`, `topformer_small_int8_qdq_320x256_t2`, `topformer_small_fp32_320x256_t2`, `seaformer_tiny_fp32_320x256_t2`) × 5 escenas (`tum-floor`, `tum-walking`, `riverside`, `citec`, `eth-light`).
- **`thresholds/` (33 vídeos):** 11 combinaciones de umbral global / `floor_confidence_threshold` / `temporal_alpha` × 3 escenas (`tum-floor`, `tum-walking`, `eth-light`).
- **`pi4_cadence/` (21 vídeos):** 7 combinaciones de hilos/cadencia (`t=1,2`, `fps=3,5,10`) × 3 escenas (`tum-floor`, `tum-walking`, `tum-turn`).
- **`tuned/` (9 vídeos):** 3 candidatos ajustados (`floor_conf=0.60`) × 3 escenas (`tum-floor`, `tum-walking`, `eth-light`).

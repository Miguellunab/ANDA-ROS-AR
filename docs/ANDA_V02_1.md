# ANDA V0.2.1 — Optimización de latencia, adaptación espacial y exclusión de obstáculos

ANDA V0.2.1 (`development/v0.2.1`, derivada de `a7f8fdf`) optimiza el pipeline completo de ANDA V0.2 sin rediseñar su arquitectura ni romper las versiones anteriores (`anda-v0.1`, `anda-v0.2`). El foco principal es desacoplar el bucle visual de la inferencia de IA, multiplicar la fluidez en CPU y hardware embebido (Raspberry Pi 4 de 8 GB y Arduino UNO Q de 2 GB), mejorar la adaptación en espacios estrechos/amplios/con obstáculos y reforzar la exclusión de paredes, muebles, personas y regiones desconocidas.

## Mejoras principales respecto a V0.2 (`a7f8fdf`)

1. **Percepción semántica (`anda_ar_perception`) más rápida y sin inanición de CPU**:
   - Entrada de `SegFormer-B0 INT8` ajustada por defecto a `256×192` (relación exacta `4:3`, divisible entre 32) con `intra_op_threads=2`, `ORT_SEQUENTIAL`, arena de memoria reutilizable y **`allow_spinning=0`** en ONNX Runtime para evitar *busy-waiting* que asfixiaba el hilo de seguimiento visual en CPUs de 4 núcleos.
   - Preprocesamiento normalizado fusionado y cálculo in-place de *softmax* + proyección de superclases.
   - `probs_to_mask` evalúa `max/argmax` sobre probabilidades interpoladas a resolución intermedia (`160×120`, acuerdo `>98%` en escenas estructuradas) antes de reescalar a `640×480` con `INTER_NEAREST`.
   - Renderizado perezoso en `perception_node`: `render_segmentation_rgb` solo se ejecuta cuando `/anda/image_segmentation` tiene suscriptores activos (`cv2.setNumThreads(1)`).

2. **Desacoplamiento total entre IA, memoria espacial y visualización (`v02_node.py`)**:
   - `_on_semantic_mask` ya no bloquea el callback de cámara: deposita la máscara en un buffer de 1 slot y la procesa un hilo trabajador dedicado (`_perception_worker`).
   - El lazo de cámara (`QoS depth=1`, `cv2.setNumThreads(1)`) sigue la homografía y renderiza inmediatamente sin esperar a que termine cada inferencia de SegFormer.
   - La sincronización con `HomographyHistory` (`max_diff_ms=120`) solo usa la pose más reciente como respaldo si la cámara estuvo prácticamente quieta (`median_flow < 1.5 px` y edad `<= 180 ms`), evitando manchar la memoria espacial durante giros rápidos.

3. **Seguimiento óptico híbrido (`FloorTracker`) más veloz y estable**:
   - Flujo óptico Lucas-Kanade (`winSize=15×15`, `maxLevel=2`, hasta `120` puntos) y `CLAHE`/`GFTT` operan a media resolución (`320×240`, `track_scale=0.5`, error mediano de flujo `~0.11 px` en `640×480`), manteniendo la detección de keyframes y relocalización `ORB` a resolución completa para preservar precisión (`< 4.5 px`).
   - Filtrado semántico en **O(N)** (`sample_mask_via_homography`) que descarta puntos sobre `CLASS_WALL`, `CLASS_OBSTACLE`, `CLASS_PERSON` y `CLASS_UNKNOWN`, eliminando el `warpPerspective` redundante previo al tracker.
   - Recuperación más ágil (`reinit_timeout_s=0.65 s` tras pérdida prolongada con suelo confirmado).

4. **Memoria espacial (`FloorMemoryGrid`) y planificador adaptativo (`AdaptiveLinePlanner`)**:
   - Rejilla de `5 cm` (`160×160` celdas = `8.0 × 8.0 m`, `-47%` de celdas respecto a `220×220`), proyección acotada al *bounding box* métrico `cam_xy ± max_range_m` y al *frustum* antes de `projectPoints`, y caché de `summary()`.
   - Confirmación en la **1.ª máscara limpia** (`+0.60`), invalidación rápida de obstáculos (`+0.80`) y de zonas desconocidas (`floor_score *= 0.50`), más margen de seguridad longitudinal (`longitudinal_margin_m=0.05 m`).
   - Planificador:
     - Confirmación de rumbo durante **giros continuos** sin reiniciar infinitamente el temporizador cuando el giro mantiene el mismo sentido (`180 ms` normal, `100 ms` en giros rápidos `>= 32°`).
     - Adaptación real en espacios estrechos (`>= 0.22 m`), normales (`0.80 m`) y amplios (expansión progresiva hasta `1.15 m`).
     - Evasión de obstáculos centrales mediante `scan_lateral_band`, ubicando la línea en el corredor lateral libre más favorable.
     - Recorte inmediato cuando aparece un obstáculo (suavizado asimétrico).

5. **Renderizado AR y protección ante paralaje (`v02_renderer.py`)**:
   - `build_perception_masks` precalcula una sola vez por máscara IA la erosión de suelo, dilatación de obstáculos (`4 px`) y dilatación de zonas desconocidas (`2 px`).
   - Un solo `cv2.warpPerspective` por frame (`warp_binary_mask_between_frames`) en lugar de 4 en V0.2.
   - Erosión extra ante paralaje si la cámara se desplazó `> 0.30 m` o giró `> 16°` desde la última máscara IA, y ocultación inmediata si queda `< 1%` de suelo seguro o la máscara supera `mask_timeout_ms` (`1200 ms`).
   - Rechazo de astillas/fragmentos muy ocluidos (`< 35 px` o `< 28%` del polígono sin recortar) y mezcla de color entera `uint16`.

## Comparación de rendimiento antes y después

Mediciones ejecutadas en el contenedor `localhost/anda-ros-ar:jazzy` sobre el portátil de desarrollo (AMD Ryzen 5 3500U, 4 núcleos / 8 hilos, escalado CPU al ~66%).

### 1. Microbenchmarks aislados por etapa

| Componente / Etapa | V0.2 (`a7f8fdf`) | V0.2.1 (`development/v0.2.1`) | Mejora |
| --- | --- | --- | --- |
| SegFormer `int8` total (`pre / inf / post`) | `310.5 ms` (`2.6 / 241.5 / 66.4 ms`, `320×256 t=3`) | `100.3 ms` (`1.6 / 91.0 / 7.7 ms`, `256×192 t=2`) | **3.1×** más rápido (**8.6×** en postproceso) |
| SegFormer FPS sostenido (aislado) | `3.2 FPS` | `9.97 FPS` | **3.1×** |
| SegFormer RSS en memoria | `275.2 MiB` | `236.2 MiB` | **-39.0 MiB** |
| `FloorTracker` (`30 Hz` path) | `18.79 ms` | `6.08 ms` | **3.1×** |
| `FloorMemoryGrid.update` | `18.81 ms` (en hilo de cámara) | `5.49 ms` (en `_perception_worker` asíncrono) | **3.4×** + desacoplado |
| `AdaptiveLinePlanner` (estructura) | `4.67 ms` | `1.75 ms` | **2.7×** |
| Warpeo + máscara segura por frame | `10.31 ms` (`warp_filter` + `warp_render` + `build_safe_mask`) | `0.85 ms` (`warp_binary_mask_between_frames`) | **12.1×** |
| `render_v02_augmented_frame` + RGB | `4.10 ms` | `2.33 ms` | **1.8×** |

### 2. Prueba integrada concurrente ROS 2 (150 frames sintéticos a 30 FPS durante 5 s)

Ambas versiones ejecutando simultáneamente `perception_node` + `anda_v02_node` + publicador calibrado (`640×480`, `webcam.yaml`):

| Métrica en ejecución concurrente | V0.2 (`a7f8fdf`) | V0.2.1 (`development/v0.2.1`) | Mejora |
| --- | --- | --- | --- |
| Mensajes `/anda/perception_metrics` (5 s) | `1` | `33` (`6.40 FPS` en steady-state) | **> 6×** cadencia IA efectiva |
| Latencia de inferencia IA (`inference_ms`) | `950.1 ms` (contención CPU) | `126.3 ms` | **7.5×** |
| Latencia total IA (`total_ms`) | `1476.4 ms` | `137.1 ms` | **10.8×** |
| Tiempo de proceso V0.2 (`process_ms` / `p95`) | `215.7 ms` / `523.0 ms` | `26.2 ms` / `50.6 ms` | **8.2×** / **10.3×** |
| Frecuencia de salida observada (bajo carga) | `4.24 FPS` (`7` msgs) | `14.97 FPS` (`76` msgs) | **3.5×** |
| Antigüedad media de máscara (`mask_age_ms`) | `675.5 ms` | `74.1 ms` | **9.1×** menor desfase |
| Error medio de reproyección | `0.09 px` | `0.49 px` | Subpíxel (`< 1 px`) |
| RSS conjunto (`perception` + `v02`) | `274.8 + 195.9 MiB` | `285.8 + 195.9 MiB` | Estable (`< 485 MiB` totales) |

> [!NOTE]
> En una prueba adicional con `perception_target_fps:=8.0` sobre el mismo portátil con escalado térmico/batería, se observó mayor variabilidad de reloj CPU (`2.46 FPS` IA / `11.96 FPS` V0.2); se recomienda probar conectado a corriente y ajustar `perception_threads:=2` o `3` según el dispositivo.

## Beneficios para hardware embebido (Raspberry Pi 4 8 GB / Arduino UNO Q 2 GB)

- `allow_spinning=0` + `cv2.setNumThreads(1)` evitan la saturación de los 4 núcleos ARM compartidos entre cámara, ONNX Runtime y seguimiento óptico.
- El consumo combinado de RAM de ambos nodos permanece por debajo de `~485 MiB`, holgado para `2 GB` (Arduino UNO Q) y `8 GB` (Raspberry Pi 4).
- Las rutas de `256×192` para SegFormer y `320×240` para Lucas-Kanade reducen drásticamente el ancho de banda de memoria y la temperatura sostenida.

## Pruebas realizadas

- Compilación completa con `colcon build --symlink-install` de los 9 paquetes del workspace (`./scripts/anda build`).
- Suite `pytest` completa (`10/10` pruebas aprobadas):
  - `anda_ar_v02`: calibración inicial, anclaje visual sintético en movimiento (`< 3 px`), relocalización ORB (`< 4.5 px`), pasillo estrecho con recorte estricto (`0 px` sobre pared/persona/desconocido), recentrado de memoria, espacio amplio (`> 0.85 m`), giro continuo suave, evasión de obstáculo central e invalidación rápida de `CLASS_UNKNOWN`.
  - `anda_ar_perception`: taxonomía de seguridad ADE20K->ANDA, agregación de superclases, renderizado/espejo, inferencia real ONNX `256×192` y equivalencia del *fast-path* de `probs_to_mask` (`> 98%`).
- Benchmarks de microetapas y prueba E2E ROS 2 concurrente (150 fotogramas a 30 FPS).

## Limitaciones conocidas

1. **Validación física en campo pendiente para V0.2.1**: las pruebas de V0.2.1 se ejecutaron mediante benchmarks sintéticos y simulación ROS 2 headless dentro del contenedor; la evaluación con cámara real caminando en espacios interiores/exteriores queda lista para probar.
2. **Escala monocular dependiente de altura/inclinación inicial**: sin ArUco ni profundidad/IMU, las métricas reales (`80 cm`, `3–5 cm`) dependen de `camera_height_m` y `camera_pitch_deg`.
3. **Suposición de suelo plano (`Z = 0`) y necesidad de textura**: suelos totalmente lisos/reflectantes con `< 12` esquinas estables pasan a `LOST` (ocultando las líneas hasta relocalizar o reinicializar en `0.65 s`).
4. **Paralaje de objetos verticales altos**: la erosión adicional ante desplazamiento rápido mitiga el paralaje entre inferencias de IA, pero objetos altos muy cercanos sin sensor de profundidad siguen dependiendo de la actualización de SegFormer (`~100–137 ms`).
5. **Variación de FPS bajo ahorro de energía**: en portátiles desconectados de la corriente o con limitación térmica de CPU, tanto SegFormer como el lazo a 30 Hz reducen su frecuencia proporcionalmente.

## Comandos de uso (ANDA V0.2.1)

Desde la raíz del workspace (`development/v0.2.1`):

```bash
# 1. Compilar tras cambios
./scripts/anda build

# 2. Iniciar ANDA V0.2.1 (cámara + SegFormer 256x192 + tracker 320x240 + visor AR)
./scripts/anda v0.2.1

# Variantes útiles:
./scripts/anda v0.2.1 --mirror
./scripts/anda v0.2.1 --debug
./scripts/anda v0.2.1 --mirror --debug
./scripts/anda v0.2.1 --no-gui

# Ajustar altura/inclinación o parámetros de percepción al iniciar:
./scripts/anda v0.2.1 camera_height_m:=1.30 camera_pitch_deg:=32.0
./scripts/anda v0.2.1 perception_target_fps:=8.0 perception_threads:=2
```

Comandos en otra terminal mientras está activo:

```bash
# Abrir visor adicional si se inició con --no-gui o inspeccionar otro tópico:
./scripts/anda viewer /anda/image_augmented
./scripts/anda viewer /anda/debug_view

# Monitor de telemetría en vivo
./scripts/anda v0.2.1-monitor

# Reiniciar memoria espacial, tracker y líneas
./scripts/anda v0.2.1-reset

# Ajustes en caliente
./scripts/anda exec ros2 param set /anda_v02 mirror true
./scripts/anda exec ros2 param set /anda_v02 longitud_m 0.80
./scripts/anda exec ros2 param set /anda_v02 grosor_cm 4.0
```

### Detención completa y verificación de cámara libre

```bash
./scripts/anda stop
fuser -v /dev/video0
podman ps -a
```

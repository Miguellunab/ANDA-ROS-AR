# ANDA V0.2.5 · Espacios abiertos, orientación vertical real y ANDA Benchmark 01

Rama `development/v0.2.5` — parte de V0.2.4 (`007148c`) para adaptar ANDA a grabaciones reales en orientación vertical con perspectiva humana y pies visibles (`/home/miguel/Descargas/Video_referencia.mp4`, importado como `lab-benchmark-01`), resolver la ausencia de líneas en espacios abiertos despejados (`tum-turn` y salas amplias), reforzar el seguimiento planar sobre suelos blancos con poca textura sin inventario de IMU y publicar comparativas sincronizadas `1x` y `0.5x`.

## ANDA Benchmark 01 (`lab-benchmark-01`) e incertidumbre de calibración

- **Origen y formato**: `/home/miguel/Descargas/Video_referencia.mp4`, `50.83 s` (`1523` frames reales a `~29.96 fps`), formato vertical `9:16` importado sin deformación a `360x640` conservando timestamps exactos del flujo original (`first=0.000 s`, `last=50.800 s`, `dt` entre `0.033333 s` y `0.066667 s`).
- **Calibración estimada (sin reutilizar `calibration/webcam.yaml`)**:
  - Intrínsecos estimados para cámara de smartphone (~27 mm equivalente sobre sensor 9:16 reescalado a `360x640`): `fx=490.0`, `fy=490.0`, `cx=179.5`, `cy=319.5`, `D=[0, 0, 0, 0, 0]`.
  - **Incertidumbre documentada**: variación estimada de focal `fx/fy ±12%` (impacta escala longitudinal y profundidad absoluta en ~12%), altura de cámara estimada `1.25 m ± 0.15 m` respecto al suelo, e inclinación dinámica durante la marcha `~45°–52°`. La geometría monocular sigue dependiendo únicamente de visión RGB + homografía planar; no se sintetizaron datos IMU.

## Diagnóstico de los 5 modelos de percepción (`diagnose_models.py`)

Se evaluaron los 5 modelos disponibles (`segformer_b0_int8`, `segformer_b0_fp32`, `topformer_small_int8_qdq`, `topformer_small_fp32` y `seaformer_tiny_fp32`):

1. **Orientación de entrada en SegFormer dinámico (`segmenter.py`)**: `segformer_b0_int8` usaba entrada fija `256x192` horizontal y aplastaba frames verticales `360x640`. Al intercambiar automáticamente `(input_width, input_height)` a `192x256` en vertical cuando `dynamic_input=True`, la proporción media de suelo detectado en `lab-benchmark-01` subió de `16.0%` a `26.2%`, manteniendo `0.0%` de falsos positivos en `water-only` y `rock-face`.
2. **Descarte de `SeaFormer` y `TopFormer` como modelo por defecto**: `seaformer_tiny_fp32` (`89.2%`) y `topformer_small_fp32` (`99.9%`) clasifican erróneamente agua o superficies no transitables en `water-only` como suelo (`topformer_small_int8_qdq`: `80.7%`). Se mantiene **`segformer_b0_int8` (`192x256` en vertical, `256x192` en horizontal)** con `target_fps=9.0`, `confidence_threshold=0.50` y `floor_confidence_threshold=0.55`.
3. **Límite estructural detectado en IA**: en planos cercanos uniformes de baldosa blanca brillante (aprox. `4.8–8.0 s` y `16.0–20.8 s`) y en el umbral de salida con baldosa roja y tapete oscuro (`48.0–50.8 s`), todos los modelos evaluados confunden el suelo liso cercano con pared/estructura (`p_wall` entre `0.47` y `0.90`). Ante falta de evidencia confiable de suelo, ANDA oculta las líneas en lugar de dibujar a ciegas.

## Cambios principales en algoritmos

### 1. Percepción y geometría monocular vertical (`segmenter.py`, `ground_geometry.py`)
- **`segmenter.py` (`Segmenter`)**: intercambia automáticamente resolución de entrada y máscara temporal `probs_to_mask` a `192x256` cuando recibe frames verticales y `dynamic_input=True`.
- **`estimate_initial_pitch_deg`**: detecta vistas verticales inclinadas con pies/obstáculo en el borde inferior para estimar inclinación inicial dentro de `[38.0°, 54.0°]` (fallback `44.0°`), preservando `[8.0°, 34.0°]` para vistas frontales como `metro-light`.

### 2. Tracker planar robusto sobre suelo blanco y poca textura (`floor_tracker.py`, `floor_memory.py`)
- **`FloorTracker`**: preprocesado adaptativo (`min_target=260.0` → `270x480` en entrada `360x640`), CLAHE (`clipLimit=2.5`), segunda pasada de esquinas `goodFeaturesToTrack` con umbral suave (`0.001`) cuando faltan puntos sobre suelo blanco, y filtro ORB `fastThreshold=8` con hasta `12` keyframes.
- **Rescate rígido `SE(3)` (`refine_planar_pose_se3`)**: ante fallos de homografía planar (`cizalla_excesiva`, `error_reproyeccion_alto`, `alabeo_fuera_rango`, `salto_altura`, `salto_alabeo`, `cambio_escala_brusco`, `altura_fuera_rango`), recalcula la proyección rígida antes de caer en `LOST`, ampliando `h_hi = 1.55 * h_ref`.
- **Resiliencia a falsos positivos transitorios de `CLASS_WALL`**: solo descarta puntos LK sobre `CLASS_WALL` si sobreviven `>= min_active_req` puntos; `CLASS_PERSON` y `CLASS_OBSTACLE` mantienen filtrado estricto.
- **`FloorMemoryGrid`**: extiende alcance a `max_range_m=4.8`, baja `min_grazing_deg=5.0°` y suaviza el decaimiento cuando una lectura aislada de pared cae sobre suelo ya confirmado (`+0.65` bloqueo y `×0.45` confianza en lugar de borrado abrupto).

### 3. Generación en espacios abiertos, despeje de pies y giros (`adaptive_planner.py`, `v02_node.py`, `v02_renderer.py`)
- **Espacios abiertos sin paredes laterales**: `_extract_connected_corridor` deja de exigir pasillos estrechos y solo marca salto de corredor (`is_jump`) cuando el nuevo corredor no solapa con la referencia previa, existe barrera intermedia y supera `0.20 m` de desplazamiento lateral. `scan_lateral_band` busca dentro de `±1.80 m` centrado en el corredor activo y aplica suavizado lateral continuo (`0.55 * prev + 0.45 * c_off`).
- **Despeje cercano de los pies (`near_body_clearance_m=0.90`)**: evita que la aparición de los pies del usuario en el borde inferior aborte la búsqueda desde la fila `0` en cámaras portátiles inclinadas.
- **Cuota útil y estabilidad de giro**: `row_visible_fn` evita que filas recordadas fuera del frustum consuman el cupo de `max_lines=6`; se sincroniza `_active_traj` cuando el giro excede la banda muerta (`heading_deadzone_deg=16.0°`, `heading_confirm_ms=210.0 ms`, giro rápido `fast_turn_deg=28.0°` en `95.0 ms`) aunque algún tick previo tuviera candidatos vacíos (`traj_misaligned`).
- **Geometría de marcha**: `separacion_m=0.44`, `cantidad=6`, `longitud_m=0.72`, `grosor_cm=3.5`, `start_dist_m=0.28`, `max_range_m=4.20`.

## Resultados comparativos (`final_v025`)

| Caso | Split | Versión | Vis (%) | Líneas med. | Long. med. (m) | LOST (%) | Cambios tray. | h min (m) | h max (m) | Drift P95 (m) | Obst (%) | Neg (%) | Omisión (%) | FPS |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `lab-benchmark-01` | tune | V0.2.4 | 3.08 | 0.10 | 0.459 | 37.43 | 0 | 1.03 | 1.98 | — | — | — | 34.21 | 19.74 |
| `lab-benchmark-01` | tune | V0.2.5 | 37.90 | 1.43 | 0.434 | 32.26 | 4 | 0.71 | 1.56 | — | — | — | 8.93 | 27.65 |
| `tum-turn` | diagnostic | V0.2.4 | 48.87 | 1.39 | 0.730 | 2.26 | 7 | 0.79 | 1.20 | 0.274 | 0.00 | — | 20.13 | 8.09 |
| `tum-turn` | diagnostic | V0.2.5 | 72.60 | 3.49 | 0.914 | 0.00 | 8 | 1.10 | 1.22 | 0.215 | 0.00 | — | 5.37 | 9.62 |
| `riverside-path` | tune | V0.2.4 | 82.14 | 3.43 | 0.629 | 2.38 | 0 | 0.66 | 1.20 | — | — | — | 36.67 | 6.66 |
| `riverside-path` | tune | V0.2.5 | 82.91 | 3.28 | 0.514 | 11.11 | 0 | 0.66 | 1.20 | — | 0.00 | — | 4.17 | 9.78 |
| `metro-light` | holdout | V0.2.4 | 37.78 | 1.13 | 0.644 | 58.89 | 0 | 0.74 | 1.20 | — | — | — | 40.77 | 6.06 |
| `metro-light` | holdout | V0.2.5 | 35.48 | 1.69 | 0.730 | 62.10 | 0 | 0.79 | 1.61 | — | — | — | 5.38 | 9.70 |
| `water-only` | negative | V0.2.4 | 0.00 | 0.00 | 0.000 | 0.00 | 0 | — | — | — | — | 0.00 | 28.75 | 7.66 |
| `water-only` | negative | V0.2.5 | 0.00 | 0.00 | 0.000 | 0.00 | 0 | — | — | — | — | 0.00 | 6.25 | 9.73 |
| `rock-face` | negative | V0.2.4 | 0.00 | 0.00 | 0.000 | 0.00 | 0 | — | — | — | — | 0.00 | 26.67 | 7.43 |
| `rock-face` | negative | V0.2.5 | 0.00 | 0.00 | 0.000 | 0.00 | 0 | — | — | — | — | 0.00 | 12.50 | 9.04 |

### Desglose temporal en `lab-benchmark-01` (50.8 s) y `tum-turn`

- **Tramos donde mejoró claramente en `lab-benchmark-01`**:
  - `8.0–12.0 s`: V0.2.4 `0.0%` visible → V0.2.5 **`58.3%` (`8–10 s`) y `100.0%` (`10–12 s`, `6.13` líneas/frame)**.
  - `12.0–16.0 s`: V0.2.4 `3.4% / 0.0%` → V0.2.5 `30.0% / 20.0%`.
  - `20.0–26.0 s`: V0.2.4 `0.0%` continuo → V0.2.5 **`21.7%` (`20–22 s`), `56.7%` (`22–24 s`) y `58.3%` (`24–26 s`)**.
  - `28.0–34.0 s` (sala blanca amplia): V0.2.4 `0.0% / 0.0% / 10.0%` → V0.2.5 **`68.3%` (`28–30 s`), `86.7%` (`30–32 s`) y `86.7%` (`32–34 s`, `5.08–5.25` líneas/frame)**.
  - `38.0–46.0 s` (regreso y giro): V0.2.4 `25.4% / 3.3% / 0.0% / 0.0%` → V0.2.5 **`28.3%`, `47.5%`, `85.0%` (`42–44 s`) y `76.7%` (`44–46 s`)**.
- **Espacios abiertos en `tum-turn`**: mejora continua entre `2.0–10.0 s` (`35%→75%`, `15%→75%`, `25%→75%`, `70%→100%`) y `12.0–14.0 s` (`5.3%→60.0%`), bajando el `Drift P95` de `0.274 m` a `0.215 m` y eliminando `LOST` (`2.26%→0.00%`).
- **Problemas persistentes y componente responsable**:
  1. **`4.0–8.0 s`, `16.0–20.0 s` y `48.0–50.8 s` en `lab-benchmark-01`**: **Percepción IA (`SegFormer-B0 INT8`)** — plano cercano de baldosa blanca brillante o cambio a baldosa roja/tapete oscuro clasificado como muro (`flr` entre `0.3%` y `5.5%`), derivando en `esperando_relocalizacion` / `sin_corredor_libre`.
  2. **`0.0–4.0 s` y `34.0–38.0 s`**: **Planificador geométrico / erosión de obstáculos (`AdaptivePlanner` + `FloorMemoryGrid`)** — pasillos muy estrechos entre sillas/escritorios o fragmentación de la máscara durante giros bruscos (`sin_corredor_libre`, algún pico puntual de `alabeo_fuera_rango`).
  3. **Seguimiento `LOST` en suelo liso (`32.26%` en `lab-benchmark-01`, `62.10%` en `metro-light`)**: **Tracking RGB sin IMU (`FloorTracker`)** — sin señal inercial externa, desplazamientos rápidos sobre suelo blanco uniforme o desenfoque reducen inliers LK/ORB hasta pérdida temporal de postura (objetivo natural de Fast Pose Provider en su rama independiente).

## Comandos de ejecución y verificación

```bash
./scripts/anda build
./scripts/anda verify
ANDA_PROFILE=pc ./scripts/anda v0.2.5

# Pruebas unitarias y campaña comparativa de Optimization Lab
./scripts/optimization-lab build
./scripts/optimization-lab test
python3 research/v025/evaluate_v025.py --matrix research/v025/matrix_v025.json
```

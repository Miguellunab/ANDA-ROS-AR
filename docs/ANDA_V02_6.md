# ANDA V0.2.6 · Estabilidad espacial, referencias transversales y corredor secundario

Rama `development/v0.2.6` — parte de V0.2.5 (`3f02e99`) para recuperar la filosofía original de referencias espaciales persistentes transversales a la marcha, eliminar las líneas diagonales por deriva de alabeo/orientación de cabeza, hacer secundario al corredor completo frente al suelo confiable delante del usuario y reducir la dependencia de fluctuaciones instantáneas de SegFormer.

## Cambios principales

1. **Persistencia espacial e independencia por fila (`adaptive_planner.py`)**:
   - `_plan_trajectory_rows` evalúa cada fila de fase fija (`spacing_m = 0.44 m`, `min_length_m = 0.18 m`, `row_grace_s = 0.65 s`) directamente sobre la memoria espacial sin exigir un corredor completo conectado de inicio a fin.
   - El corredor se utiliza únicamente para evitar saltar barreras reales (bordillos/muros) o cruzar obstáculos transversales completos, no para ocultar globalmente todas las líneas cuando falta una fila cercana.
   - Cada `AnchoredLine` conserva su `line_id` y su posición en el mundo (`center_xy`); el recorte por obstáculo es inmediato y el crecimiento lateral es progresivo.

2. **Eliminación de diagonales innecesarias (`adaptive_planner.py`, `ground_geometry.py`, `floor_tracker.py`)**:
   - `_estimate_walking_heading` distingue el desplazamiento real de marcha (ventana `1.40 s`, umbral `0.22 m`) de las oscilaciones de la cabeza (`±35°`), manteniendo el rumbo estable en marcha recta (`heading_deadzone_deg = 19°`, `heading_confirm_ms = 550 ms`, giro rápido `38°` en `180 ms`).
   - `regularize_homography_roll` y el refinamiento `SE(3)` proactivo en `FloorTracker` frenan la deriva de alabeo y el colapso de altura (`Roll P95` en `lab-benchmark-01`: `32.3°` → `26.1°`, evitando inclinaciones falsas como la de `11.90 s`).

3. **Memoria espacial resiliente a parpadeos (`floor_memory.py`, `v02_node.py`)**:
   - `FloorMemoryGrid` diferencia suelo confirmado reciente (`floor_confirmed_s`, `wall_hits`), incertidumbre temporal (1 frame de `CLASS_WALL` o `CLASS_UNKNOWN` no borra suelo confirmado), obstáculos reales (`CLASS_OBSTACLE`/`CLASS_PERSON`, bloqueo inmediato) y regiones desconocidas.
   - `project_memory_masks` proyecta suelo recientemente confirmado (`<= 1.2 s`) como puente ante parpadeos de un fotograma de SegFormer, manteniendo exclusión estricta de obstáculos/personas y de la zona inferior inmediata de los pies.

4. **Inicialización y recuperación local (`floor_tracker.py`, `v02_node.py`)**:
   - Umbrales ajustados (`min_floor_ratio = 0.045`, `floor_erode_px = 3`, `obstacle_dilate_px = 3`, `unknown_dilate_px = 1`, `min_init_features = 12`, `reinit_timeout_s = 0.15 s`) manteniendo el modelo actual (`segformer-b0-ade20k-int8.onnx`) y los estados `LOST` sin falsas proyecciones cuando no hay pose confiable.

## Resultados comparativos (`1x` velocidad real)

| Caso | Split | Versión | 1ª línea (s) | Vis (%) | Líneas med. | Long. med. (m) | LOST (%) | Desap. | Cambios tray. | Vida ID med. (s) | Roll P95 (°) | Drift P95 (m) | Obst (%) | FPS |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `lab-benchmark-01` | tune | V0.2.5 | 8.47 | 37.90 | 1.43 | 0.434 | 32.26 | 20 | 4 | — | 32.3 | — | — | 27.65 |
| `lab-benchmark-01` | tune | V0.2.6 | **0.73** | **57.82** | **2.39** | 0.419 | **24.22** | **11** | **2** | 23.48 | **26.1** | — | — | 27.26 |
| `tum-turn` | diagnostic | V0.2.5 | 0.53 | 72.60 | 3.49 | 0.914 | 0.00 | 11 | 8 | — | 3.9 | 0.215 | 0.00 | 9.62 |
| `tum-turn` | diagnostic | V0.2.6 | **0.33** | **85.71** | 3.24 | 0.925 | 0.00 | **6** | **4** | 1.10 | 5.4 | **0.184** | **0.00** | 9.81 |

### Tramos críticos en `lab-benchmark-01`

- **`0–15 s`**: `vis = 35.3%`, primera línea válida a los **`0.73 s`** (en V0.2.5 tardaba `8.47 s`).
- **`34–38 s`**: `vis = 85.1%`, `5.68` líneas/frame, `LOST = 0.0%`, `no_floor = 0.0%` (V0.2.5 caía completamente por `sin_corredor_libre`).
- **Segundos inspeccionados**:
  - **`2.43 s`**: persiste `OCULTO: esperando_relocalizacion` (`LOST`) tras caída previa sobre baldosa uniforme con baja fracción de suelo segmentado por SegFormer (`~3.3–5.5%`) entre silla y mesa.
  - **`8.83 s`**: `ACTIVO (6 lin)` bien espaciadas y sin pisar el pie ni la silla.
  - **`9.20 s`**: `ACTIVO (1 lin)` frente a `OCULTO: sin_corredor_libre` en V0.2.5; la supresión del 24% inferior en el puente de memoria redujo las líneas en ese frame puntual de parpadeo.
  - **`11.90 s`**: `ACTIVO (6 lin)` transversales a la marcha (`roll = -10.23°`, `heading = 63.8°`), eliminando las diagonales extremas de V0.2.5 (`roll = -31.89°`).
  - **`14.13 s`**: persiste `OCULTO: esperando_relocalizacion` (`LOST`); la cámara apunta de frente a la puerta negra y la mesa con `0.0%` de suelo visible para SegFormer.
  - **`35.50 s`**: el frame exacto `35.50 s` quedó omitido por emparejamiento de latencia en el replay, pero los fotogramas inmediatos `35.47 s` y `35.53 s` están `ACTIVO (6 lin)` rectos y centrados (V0.2.5 estuvo oculto todo el tramo `34.9–37.8 s`).

## Fallos persistentes y límites actuales

1. En `0–5 s` y `13–14.4 s`, la combinación de textura mínima sobre baldosa blanca y fracción muy baja de suelo detectado por `SegFormer-B0 INT8` provoca todavía pérdidas temporales `LOST` (`24.22%` en `lab-benchmark-01`).
2. `2.43 s` y `14.13 s` permanecen ocultos por estado `LOST` (sin pose confiable ni suelo segmentado suficiente); este límite depende de añadir una señal de pose independiente (como Fast Pose Provider en su rama separada).

## Comandos de ejecución y verificación

```bash
./scripts/anda build
./scripts/anda verify
ANDA_PROFILE=pc ./scripts/anda v0.2.6

# Pruebas unitarias y evaluación comparativa en streaming
./scripts/optimization-lab build
./scripts/optimization-lab test
python3 research/v026/evaluate_v026.py --campaign final_v026 --cases lab-benchmark-01 tum-turn --export-dir /home/miguel/Documentos/ANDA-V026-Comparativas
```

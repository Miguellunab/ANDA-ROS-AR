# Informe Técnico de Investigación Multisensorial Offline — ANDA V0.3.1 (VITURE Luma Ultra)

**Fecha:** 2026-12-08  
**Rama Git:** `research/multisensor-benchmark` (basada en `development/v0.3.1` `3a0c306` + grabador multisensorial `8abfef4`)  
**Worktree:** `/Volumes/HumanDev/ANDA/worktrees/multisensor-benchmark`  
**Resultados y Vídeos locales:** `/Volumes/HumanDev/ANDA/Results/Multisensor-Benchmark`  
**Reproducción CLI:** `./scripts/anda-multisensor-benchmark --all`  
**Modo:** 100% offline, lectura estricta (`mode=ro`, `PRAGMA query_only=ON`) sobre SQLite3 originales intactos, sin gafas conectadas y sin entrenamiento neuronal.

---

## 1. Resumen Ejecutivo y Mapa de Entregables

Se reprodujeron y analizaron de forma independiente las cuatro capturas reales realizadas con las **VITURE Luma Ultra** (`134,763` muestras IMU a ~1000 Hz, `8,052` consultas de pose actual + `8,052` predictivas a ~60 Hz, `3,352` callbacks `pose_vio`, `3,333` imágenes RGB `1920×1080` y `3,368` callbacks estéreo grayscale `640×480` con `3,367` pares `L0|R0` completos).

### Hallazgos Críticos de Ingeniería

1. **Error documental en `pose_vio` del SDK 2.4.3 (`XRPoseCallback`):** El encabezado `viture_device_carina.h` documenta 7 floats `[px, py, pz, qw, qx, qy, qz]`, pero el binario entrega **los primeros 7 floats de una matriz de transformación 4×4** (`||v[0:3]|| = 1.000`, `float[3] = 0.0`, `||v[4:7]|| = 1.000`, `|v0·v1| <= 1.5e-5` en las `3,352` muestras). Falta toda la traslación; la rotación incremental entre cuadros coincide con `pose_current` en **`0.15°–0.31°`** de mediana.
2. **Valor real de `pose_predicted` (`12 ms`):** Carina predice **únicamente rotación** (`0.000 mm` de diferencia posicional instantánea respecto a `pose_current`). En rotación, reduce el error p95 a `t + 12 ms` unas **14×–22×** (de `0.72°–1.20°` sin predicción a **`0.053°–0.055°`**), con sobreimpulso (`overshoot`) de solo `0.03%–0.20%`.
3. **Sesgo "Gafas ≠ Cuerpo" en `B01` (arco de cuello):** Girar la cabeza sin caminar (`0.00 m` reales) genera en `pose_current` un recorrido acumulado de **`2.509 m`** (`1.784 m` en `SpatialFloorCore`, `2.78%` de falsos positivos `is_moving`), con correlación `r = 0.752` frente a `|ω_yaw|` y radio efectivo de cuello **`r_cuello ≈ 16.1 cm`**. Nuestro filtro **solo movimiento (IMU 100 Hz + 6DoF compensado)** reduce B01 a **`0.00%` marcha, `0.000 m` y `0` pasos falsos**.
4. **Firma táctil de ajuste manual de gafas en `B03`:** El acomodo manual en `B03` se distingue de la marcha por **jerk IMU de alta frecuencia (`p99 = 1,930–2,480 m/s³`, picos hasta `3,859 m/s³`)** junto a oclusión unilateral de la cámara derecha `R0` por la mano (`t = 8.01–8.37 s`, verificado visualmente). El detector lo aísla en `1.78–2.63 s`, `5.77–6.62 s` y `7.18–8.95 s`, evitando pasos o giros falsos.
5. **Cámaras estéreo grayscale sin calibración pública:** El SDK 2.4.3 no expone intrínsecos, distorsión, baseline ni extrínsecos. Los pares crudos presentan un **desalineamiento epipolar vertical de `14.3–14.9 px` (`p95 = 19.6–23.0 px`)**, sesgo fotométrico L/R de hasta `-13.1` niveles y fuerte distorsión gran angular (~170–180°). `StereoBM` crudo falla (`6.0%` disparidad válida), mientras que **cuasi-rectificación proyectiva + ROI inferior `320×120` (`StereoBM` `4.61 ms` / `StereoSGBM` `12.47 ms` en 1 hilo)** ejecutada a **2–5 Hz** cabe cómodamente en el presupuesto del **Arduino UNO Q (2 GB RAM)**.

### Mapa de Artefactos Generados en `/Volumes/HumanDev/ANDA/Results/Multisensor-Benchmark`

| Sesión | Vídeo Tiempo Real (`1.0x`, `25 fps`) | Vídeo Cámara Lenta (`0.25x`, `10 ms/frame`) | Datos / Gráficas |
| --- | --- | --- | --- |
| **B01** (`25.00 s`) | `P01_B01_Cabeza_Estatica/P01_B01_v031_realtime.mp4` | `P01_B01_slowmo_startup_gap.mp4` (`0.0–2.5s`), `P01_B01_slowmo_headscan_fov.mp4` (`9.0–14.0s`) | `v031_replay_metrics.json`, `signal_analysis.json`, `P01_B01_Cabeza_Estatica_signals_timeline.png` |
| **B02** (`25.00 s`) | `P01_B02_Caminata_Frente/P01_B02_v031_realtime.mp4` | `P01_B02_slowmo_turn_realign.mp4` (`14.5–19.5s`) | `v031_replay_metrics.json`, `signal_analysis.json`, `P01_B02_Caminata_Frente_signals_timeline.png` |
| **B03** (`25.00 s`) | `P01_B03_Caminata_Abajo/P01_B03_v031_realtime.mp4` | `P01_B03_slowmo_glasses_adjustment.mp4` (`5.0–9.5s`) | `v031_replay_metrics.json`, `signal_analysis.json`, `P01_B03_Caminata_Abajo_signals_timeline.png` |
| **B04** (`60.00 s`) | `P01_B04_Caminata_Natural/P01_B04_v031_realtime.mp4` | `P01_B04_slowmo_pause_headscan_turn.mp4` (`43.0–49.0s`) | `v031_replay_metrics.json`, `signal_analysis.json`, `P01_B04_Caminata_Natural_signals_timeline.png` |
| **Estéreo** | `Stereo_Experiments/P01_B03_B04_stereo_comparison.mp4` (`16.00 s`) | — | `stereo_experiments_summary.json`, `stereo_methods_comparison_grid.png` |
| **Globales** | — | — | `Charts/01_bev_trajectories_comparison.png`, `Charts/02_forensics_vio_pred_neck_b03.png`, `Charts/03_stereo_epipolar_and_benchmark.png` |

---

## 2. Integridad del Dataset y Hallazgos del Hardware / SDK

| Sesión | Duración | IMU (Hz) | Pose Cur / Pred (Hz) | Estables (`status=0`) | Latencia Consulta Pose (med / p95) | RGB (`25 Hz` nom.) | Gap RGB Máx (host / sdk) | Estéreo `pair0` | VSync (Hz) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| **P01_B01** | `25.001 s` | `24,989` (`999.52`) | `1,487` (`59.48`) | `94.22%` (`0–1.634s` lost) | `12.50 / 42.08 µs` | `612` (`24.48 Hz`) | **`398.17 ms`** (`sdk=80 ms`, `Δseq=1`) | `625 / 625` | `3,000` (`120.00`) |
| **P01_B02** | `25.001 s` | `24,942` (`997.64`) | `1,488` (`59.52`) | `98.66%` (`0–0.417s` lost) | `12.46 / 44.03 µs` | `615` (`24.60 Hz`) | `171.24 ms` (`sdk=40 ms`, `Δseq=1`) | `623 / 624` (`1` `mask=1`) | `2,997` (`119.88`) |
| **P01_B03** | `25.001 s` | `24,924` (`996.92`) | `1,490` (`59.60`) | `98.72%` (`0–0.468s` lost) | `12.23 / 43.38 µs` | `618` (`24.72 Hz`) | `141.51 ms` (`sdk=80 ms`, `Δseq=1`) | `623 / 623` (jump frame 0) | `2,995` (`119.80`) |
| **P01_B04** | `60.001 s` | `59,908` (`998.45`) | `3,587` (`59.78`) | `98.66%` (`0–1.001s` lost) | `12.04 / 44.21 µs` | `1,488` (`24.80 Hz`) | **`365.52 ms`** (`sdk=80 ms`, `Δseq=1`) | `1,496 / 1,496` | `7,201` (`120.01`) |

### Anomalías Reales Descubiertas (Preservadas sin Ocultar en Vídeos y Análisis)

1. **Desacoplo reloj USB/host vs reloj cámara RGB en huecos >250 ms:** En `B01` (`t = 0.213 s`, `host_gap = 398.17 ms`) y `B04` (`t = 0.172 s`, `host_gap = 365.52 ms`), `sdk_ns` solo avanzó `80.0 ms` con `Δseq = 1`. Son retenciones en el despacho USB inicial, no pérdidas del sensor; los vídeos preservan los tiempos reales y muestran `GAP RGB +XXX ms`.
2. **Arranque Carina (`status=1`):** Todas las sesiones tardan **`0.42–1.63 s`** en estabilizar VIO (`status=0`), sin pérdidas intermedias posteriores.
3. **Estéreo `mask=1` en `B02` y salto `sdk_time` en `B03`:** `B02` tiene 1 frame sin `R0` (`mask=1`), y `B03` arranca con `sdk_time=319.1309` antes de saltar a `3172876.3889`. Es obligatorio alinear por `host_ns` y verificar `mask & 3 == 3`.
4. **Discrepancia `pose_vio` (SDK 2.4.3):** `XRPoseCallback` entrega `[m00, m01, m02, 0.0, m10, m11, m12]` (matriz 4×4 truncada, sin traslación). Su rotación relativa frame-a-frame coincide con `pose_current` en **`0.15°–0.31°`**.

---

## 3. Evaluación del Núcleo Espacial ANDA V0.3.1 sobre Datos Reales

| Sesión | Calib. Prov. (`t`) | Distancia V0.3.1 | IDs Únicos | Deriva Software Mundial | Pitch Min / Max | Visibilidad Gafas (`pitch ≥ 15°`) | Visibilidad RGB (`pitch ≥ 15°`) | Motivos de Ocultación en Frames RGB |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| **B01** | `1.658 s` | **`1.784 m`** *(falsa)* | `12` | `0.0000 mm` | `4.1° / 88.0°` | `92.2%` | `95.5%` | `VISIBLE`: 520, `LOOKING_AWAY`: 43, `TRACKING_LOST`: 29, `LOOKING_UP`: 20 |
| **B02** | `0.558 s` | `8.983 m` | `109` | `0.0000 mm` | `20.7° / 40.6°` | `72.7%` | `87.7%` | `VISIBLE`: 444, `LOOKING_AWAY`: 166, `TRACKING_LOST`: 4, `OUT_OF_FOV_OTHER`: 1 |
| **B03** | `0.468 s` | `7.990 m` | `115` | `0.0000 mm` | `55.7° / 89.9°` | **`100.0%`** | **`100.0%`** | `VISIBLE`: 612, `TRACKING_LOST`: 6 |
| **B04** | `1.007 s` | `20.210 m` | `216` | `0.0000 mm` | `27.5° / 84.5°` | `93.6%` | `97.0%` | `VISIBLE`: 1379, `LOOKING_AWAY`: 95, `TRACKING_LOST`: 14 |

- **Fortalezas:** Cero bloqueos inesperados por IA, `100%` de visibilidad mirando abajo en `B03`, sincronización RGB-Pose mediana de `8.37–8.77 ms`.
- **Limitaciones:** Inmutabilidad de coordenadas en RAM no equivale a anclaje físico real (calibraciones RGB/óptica nominales y `z_floor` provisional), y `SpatialHeadingTracker` confunde arcos de giro de cabeza en `B01` con `1.784 m` de marcha.

---

## 4. Análisis de Señales de Movimiento (Sin Cámara RGB)

### 4.1 Pose Predictiva (`12 ms`) vs Pose Actual (`0 ms`)

| Sesión | Dif. Posición Instantánea (med / max) | Dif. Rotación Instantánea (med / p95) | Error Posición `t+12ms` ZOH vs Pred (med) | Error Rotación `t+12ms` ZOH vs Pred (med) | Error Rotación `t+12ms` ZOH vs Pred (p95) | Mov. Rápido (`>41°/s`) ZOH vs Pred | Overshoot Rotación |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| **B01** | `0.000 / 0.236 mm` | `0.437° / 1.258°` | `1.242 / 1.242 mm` | `0.421° → 0.016°` | `1.197° → 0.053°` | `0.687° → 0.029°` | `0.07%` |
| **B02** | `0.000 / 1.276 mm` | `0.206° / 0.887°` | `4.737 / 4.728 mm` | `0.196° → 0.014°` | `0.852° → 0.055°` | `0.785° → 0.043°` | `0.20%` |
| **B03** | `0.000 / 0.645 mm` | `0.217° / 0.755°` | `4.010 / 4.006 mm` | `0.209° → 0.013°` | `0.724° → 0.054°` | `0.838° → 0.034°` | `0.07%` |
| **B04** | `0.000 / 0.767 mm` | `0.244° / 1.128°` | `4.478 / 4.467 mm` | `0.234° → 0.016°` | `1.085° → 0.055°` | `0.761° → 0.036°` | `0.03%` |

### 4.2 Ejes IMU, Arco Cervical, Ajuste Manual en `B03` y Detector de Marcha/Pausas/Pasos

- **Calibración IMU→Cuerpo:** Rotación fija `+90°` en Z (`X_body ≈ -Y_imu`, `Y_body ≈ +X_imu`, `Z_body ≈ +Z_imu`), residual giroscópico frente a 6DoF de `0.033–0.037 rad/s`, ruido estático `0.075–0.126 m/s²` y `0.026–0.062 rad/s`.
- **Arco de cuello (`B01`):** `r = 0.752` entre `v_xy` y `|ω_yaw|`, brazo efectivo `r_cuello = 16.12 cm`.
- **Ajuste manual en `B03`:** `jerk_p99` de `1,630–2,480 m/s³` (picos `3,859 m/s³`) en `1.78–2.63 s`, `5.77–6.62 s` y `7.18–8.95 s`, acompañado de oclusión manual sobre `R0` (`t = 8.01–8.37 s`).

| Sesión | V0.3.1 `is_moving` | Propuesta `WALKING` | Propuesta `HEAD_SCAN` / `PAUSE` / `HANDLING` | Dist. Bruta → Comp. | Pasos Detectados | Cadencia / Long. Paso | Pausas / Giros Cuerpo | CPU (`ms/s`) / RAM |
| --- | ---: | ---: | --- | ---: | ---: | --- | --- | ---: |
| **B01** | `2.78%` *(falso)* | **`0.00%`** | `84.51%` / `15.49%` / `0.00%` | `2.51 m → 0.00 m` | **`0`** | `N/A` | `1` pausa (`23.35s`) / `0` giros | `18.5 ms/s` / `4.39 MB` |
| **B02** | `78.47%` | `85.63%` | `6.27%` / `8.11%` / `0.00%` | `9.37 m → 8.60 m` | `25` | `73.2 ppm` / `0.344 m` | `1` pausa (`2.60s`) / `2` giros | `16.9 ms/s` / `4.38 MB` |
| **B03** | `68.73%` | `71.11%` | `7.48%` / `7.27%` / **`14.14%`** | `8.22 m → 6.47 m` | `19` | `67.8 ppm` / `0.341 m` | `3` pausas + `3` ajustes / `1` giro | `20.1 ms/s` / `4.38 MB` |
| **B04** | `65.27%` | `76.04%` | `16.25%` / `7.71%` / `0.00%` | `21.23 m → 18.97 m` | `65` | `99.2 ppm` / `0.292 m` | `5` pausas (`44.1–48.5s` max) / `7` giros | `16.2 ms/s` / `10.53 MB` |

---

## 5. Investigación de Cámaras Estéreo Grayscale y Visión Clásica

- **Sin calibración pública en SDK 2.4.3:** Ninguna función pública entrega intrínsecos, distorsión o extrínsecos. Todos los cálculos estéreo se mantienen en píxeles relativos.
- **Calidad y geometría:** FOV compartida empírica `33.0%–47.8%`, `dx_med = 117.5–123.3 px`, desfase vertical crudo `dy_med = 14.3–14.9 px` (`p95 = 19.6–23.0 px`), sesgo L/R `-2.4` a `-13.1`, sobreexposición `8.6%–13.2%`, y riesgo de oclusión unilateral (`R0` tapada en `B03` al tocar las gafas). La cuasi-rectificación reduce `|dy|` p95 a `1.69–1.86 px`.

| Método | Resolución | Latencia 1-hilo Mac (med / p95) | Latencia Multi | RAM Pico Python | Cobertura / Inliers | Est. UNO Q 1-Core | CPU UNO Q @ 5 Hz | CPU UNO Q @ 2 Hz |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| **M1 Raw StereoBM** | `640×480` | `32.30 / 35.19 ms` | `8.27 ms` | `2.93 MB` | `6.00%` | `~210 ms` | `105.0%` | `42.0%` |
| **M2 Rect StereoBM** | `640×480` | `37.82 / 49.43 ms` | `9.75 ms` | `3.52 MB` | `11.27%` | `~246 ms` | `122.9%` | `49.2%` |
| **M2 Rect StereoBM** | `320×240` | `7.76 / 9.07 ms` | `6.43 ms` | `1.03 MB` | `16.60%` | `~50.5 ms` | `25.2%` | `10.1%` |
| **M2 Rect StereoBM ROI** | **`320×120`** | **`4.61 / 6.01 ms`** | `3.69 ms` | **`0.73 MB`** | `9.00%` | **`~30.0 ms`** | **`15.0%`** | **`6.0%`** |
| **M3 Rect StereoSGBM** | `640×480` | `152.07 / 163.37 ms` | `136.52 ms` | `3.52 MB` | `26.76%` | `~989 ms` | `494.2%` | `197.7%` |
| **M3 Rect StereoSGBM** | `320×240` | `23.82 / 25.88 ms` | `21.04 ms` | `1.03 MB` | **`27.86%`** | `~155 ms` | `77.4%` | `31.0%` |
| **M3 Rect StereoSGBM ROI** | **`320×120`** | **`12.47 / 15.36 ms`** | `11.96 ms` | **`0.73 MB`** | `24.30%` | **`~81.0 ms`** | **`40.5%`** | **`16.2%`** |
| **M4 Sparse Epipolar** | `320×240` | `23.80 / 35.61 ms` | `12.87 ms` | **`0.45 MB`** | `41.5 pts` | `~155 ms` *(C++ <15ms)* | `77.3%` | `30.9%` |
| **M5 SGBM + v-Disparity** | `320×240` | `71.52 / 83.81 ms` | `30.24 ms` | `1.40 MB` | `27.86%` (`28/28` fit) | `~465 ms` | `232.4%` | `93.0%` |

---

## 6. Recomendaciones Priorizadas para ANDA V0.3.2

1. **[P0] Integrar `ImuGaitAnalyzer` en `SpatialFloorCore`:** Compensación de arco cervical (`r = 0.13 m`) + compuerta `jerk_p99 > 850 m/s³` para congelar la pista durante ajustes de gafas y pausas.
2. **[P0] Calibración física `cv2.fisheye` + extrínsecos `T_L_R` / `T_stereo_rgb` / `T_rgb_carina`:** Requisito previo indispensable para convertir disparidad relativa en altura/distancia métrica real.
3. **[P1] Corrección visual desacoplada a `2–5 Hz` en ROI `320×120`:** LUT `fisheye` precalculada + igualación L-R + `StereoBM`/`SGBM` + v-Disparity para corregir suavemente `z_floor` y atenuar/recortar únicamente las líneas con obstáculo persistente (sin borrar nunca todas las referencias).
4. **[P1] Ajuste en `capture.mm`:** Guardar los 16 floats de `XRPoseCallback` para documentar la matriz VIO completa.

# ANDA — rumbo robusto en marcha lenta (`research/robust-walking-heading`)

> Ninguna versión de ANDA está clínicamente validada. Lo de abajo son métricas offline sobre grabaciones, no resultados clínicos.

Base: commit `38779ae` (`development/v0.3.4-preview`; código de las pruebas físicas del 10-dic-2026, salvo cambios sin commitear de otro worktree que no tocan el rumbo).

## Diagnóstico (medido)
En `session_20261210_101825`, 15–33 s, la cabeza oscila lateralmente rms 30 mm (pico-pico 138 mm) a 0.5 Hz (zancada ≈ 2 s). La ventana fija de 0.45 s usa el desplazamiento extremo a extremo; error angular ≈ 2A·|sin(πW/T)|/(v·W) ≈ 26° con v≈0.28 m/s. Se confirma la hipótesis de Antigravity con un matiz: importa la fase de la ventana respecto a la zancada; una ventana de una zancada cancela el balanceo.

## Cambio
- `heading_estimator.py`: desplazamiento sobre ~1 zancada (periodo desde la cadencia IMU; 1.9 s por defecto sin IMU), ventana adaptativa, incertidumbre angular `sigma`. ≈24 µs/tick (≈0.07 % de un núcleo a 30 Hz), solo numpy.
- `spatial_core.py`: realinea si la desviación > max(25°, 2.5·sigma) se sostiene 0.35 s, más vía rápida (media zancada) para giros netos. No exige la cabeza. Se conservan modos estable/híbrido, anclaje al mundo, transiciones progresivas, OLED y audio. No se toca Carina ni las gafas.
- Volver al comportamiento anterior: `spatial_dev.heading_estimator: legacy`.
- Parámetros (`spatial_dev`): `heading_estimator`, `heading_sway_amp_m`, `heading_default_stride_s`, `heading_confirm_s`, `heading_sigma_k`, `heading_fine_min_dev_deg`, `heading_fast_sigma_k`, `heading_head_agree_deg`, `heading_head_assist_dev_deg` (0 = off).

## Resultados (replay de las grabaciones originales; antes = legacy, después = gait_cycle)
El replay legacy reproduce las realineaciones registradas en vivo (hasta 0.1 s). Sesiones recortadas antes de su primera pérdida de tracking. "Error vs ref." es contra el rumbo medio no causal de los mismos datos: **no es verdad-terreno**.

## Conjuntos principales

| Conjunto | Variante | Marcha (s) | Trayecto (m) | Realineaciones | Innecesarias | Vaivenes | Giro total pista (°/m) | Error vs ref. (rms °) | Giros reales | Respuesta mediana (s) |
|---|---|---|---|---|---|---|---|---|---|---|
| S2 problemática (101825) 0-39.5 s | antes (legacy) | 27 | 11.0 | 16 | 4 | 11 | 80 | 25.7 | 2 | 1.7 |
| S2 problemática (101825) 0-39.5 s | despues (gait_cycle) | 27 | 11.0 | 7 | 0 | 1 | 43 | 27.4 | 2 | 2.2 |
| S2 marcha lenta 15-33 s | antes (legacy) | 17 | 5.2 | 12 | 5 | 9 | 96 | 22.3 | 0 | — |
| S2 marcha lenta 15-33 s | despues (gait_cycle) | 17 | 5.2 | 4 | 0 | 1 | 42 | 20.8 | 0 | — |
| S1 (101643) 0-48.5 s | antes (legacy) | 34 | 12.7 | 16 | 4 | 8 | 69 | 32.7 | 5 | 0.3 |
| S1 (101643) 0-48.5 s | despues (gait_cycle) | 34 | 12.7 | 14 | 0 | 5 | 52 | 27.8 | 5 | 0.4 |
| B01 Cabeza estática | antes (legacy) | 4 | 1.3 | 2 | 0 | 0 | 112 | 77.3 | 1 | 3.2 |
| B01 Cabeza estática | despues (gait_cycle) | 4 | 1.3 | 0 | 0 | 0 | 0 | 33.6 | 1 | -2.0 |
| B02 Caminata recta | antes (legacy) | 19 | 8.9 | 9 | 1 | 3 | 59 | 25.0 | 4 | 1.7 |
| B02 Caminata recta | despues (gait_cycle) | 19 | 8.9 | 8 | 1 | 3 | 50 | 47.3 | 4 | 1.7 |
| B03 Caminata abajo | antes (legacy) | 20 | 7.3 | 11 | 1 | 3 | 78 | 20.0 | 4 | 0.5 |
| B03 Caminata abajo | despues (gait_cycle) | 20 | 7.3 | 7 | 0 | 1 | 55 | 47.1 | 4 | 2.2 |
| B04 Caminata natural | antes (legacy) | 1 | 0.7 | 2 | 1 | 0 | 185 | — | 0 | — |
| B04 Caminata natural | despues (gait_cycle) | 1 | 0.7 | 1 | 0 | 0 | 178 | — | 0 | — |

## Otras sesiones físicas (recortadas antes de su primera pérdida de tracking)

| Conjunto | Variante | Marcha (s) | Trayecto (m) | Realineaciones | Innecesarias | Vaivenes | Giro total pista (°/m) | Error vs ref. (rms °) | Giros reales | Respuesta mediana (s) |
|---|---|---|---|---|---|---|---|---|---|---|
| i…20261209_161436 | antes (legacy) | 31 | 18.2 | 14 | 1 | 4 | 41 | 27.2 | 7 | 0.7 |
| i…20261209_161436 | despues (gait_cycle) | 31 | 18.2 | 12 | 0 | 3 | 33 | 28.5 | 7 | 0.7 |
| i…20261209_161855 | antes (legacy) | 20 | 10.4 | 10 | 1 | 4 | 46 | 21.9 | 4 | 0.7 |
| i…20261209_161855 | despues (gait_cycle) | 20 | 10.4 | 7 | 0 | 0 | 37 | 24.6 | 4 | 1.1 |
| i…20261210_081807 | antes (legacy) | 36 | 17.6 | 15 | 0 | 4 | 48 | 26.2 | 8 | 0.5 |
| i…20261210_081807 | despues (gait_cycle) | 36 | 17.6 | 16 | 0 | 3 | 49 | 28.1 | 8 | 0.9 |
| i…20261210_081917 | antes (legacy) | 53 | 21.8 | 20 | 1 | 7 | 48 | 27.2 | 9 | 0.5 |
| i…20261210_081917 | despues (gait_cycle) | 53 | 21.8 | 18 | 0 | 4 | 41 | 30.8 | 9 | 0.7 |
| i…20261210_090021 | antes (legacy) | 40 | 18.7 | 18 | 3 | 6 | 52 | 24.1 | 8 | 0.5 |
| i…20261210_090021 | despues (gait_cycle) | 40 | 18.7 | 21 | 0 | 5 | 50 | 26.4 | 8 | 0.7 |
| i…20261210_090137 | antes (legacy) | 41 | 8.3 | 15 | 4 | 10 | 114 | 27.8 | 3 | 1.0 |
| i…20261210_090137 | despues (gait_cycle) | 41 | 8.3 | 16 | 4 | 9 | 90 | 24.9 | 3 | 0.7 |
| i…20261210_093711 | antes (legacy) | 24 | 12.9 | 19 | 5 | 13 | 75 | 23.8 | 7 | 0.8 |
| i…20261210_093711 | despues (gait_cycle) | 24 | 12.9 | 11 | 1 | 2 | 37 | 24.4 | 7 | 1.2 |
| i…20261209_120354 | antes (legacy) | 11 | 10.1 | 6 | 0 | 0 | 30 | 17.2 | 3 | -1.2 |
| i…20261209_120354 | despues (gait_cycle) | 11 | 10.1 | 6 | 0 | 0 | 28 | 32.4 | 3 | 6.0 |
| i…20261209_120707 | antes (legacy) | 62 | 30.8 | 38 | 1 | 9 | 75 | 38.1 | 16 | 1.1 |
| i…20261209_120707 | despues (gait_cycle) | 62 | 30.8 | 36 | 3 | 9 | 67 | 43.2 | 16 | 1.3 |


## Lectura honesta
- Medido: menos realineaciones, 0 innecesarias en las sesiones problemáticas y menos vaivenes (S2: 16→7 y 11→1; 15–33 s: 12→4).
- Medido: peor seguimiento en trayectorias continuamente curvas (B02/B03 error 25→47° y 20→47°; respuesta 0.5→2.2 s en B03), arranque de marcha más lento (~1.3 s vs ~0.3 s) y ≈0.6 s más en el giro brusco de S2.
- Hipótesis: que A=0.05 m sirva a pacientes con Parkinson; requiere pruebas físicas.
- B01/B04 casi sin marcha (poca evidencia).

## Reproducir
```bash
W=/Volumes/HumanDev/ANDA/worktrees/robust-walking-heading
PYTHONPATH="/Volumes/HumanDev/ANDA/anda_env/v030_pydeps:$W/src/anda_ar_v03:$W/src/anda_ar_v02:$W/src/anda_ar_lines:$W/src/anda_ar_perception" \
  /Volumes/HumanDev/ANDA/anda_env/ros2_ws/.pixi/envs/default/bin/python3 -m anda_ar_v03.heading_compare eval --out <dir>
```
Vídeo: mismo comando con `video --t0 12 --t1 38 --out <mp4>`. Pruebas: `test_robust_walking_heading.py` más regresión v0.3.0–v0.3.4 (dos pruebas sintéticas antiguas se alargaron porque el estimador nuevo necesita ~1 zancada).

# Informe de evaluación · ANDA V0.2.3

Evaluación automatizada realizada con [`evaluate_v023.py`](evaluate_v023.py) y [`matrix_v023.json`](matrix_v023.json) dentro de `Optimization Lab` (`ROS 2 Jazzy`) sobre 10 escenas reales:

- **Tune**: `riverside-path`, `citec-lobby`
- **Holdout (reservadas)**: `zurich-alley`, `metro-light`
- **Diagnostic (TUM RGB-D y ETH con profundidad / verdad terreno cuando disponible)**: `tum-moving-floor`, `tum-people`, `tum-turn`, `eth-light`
- **Negative (prohibido dibujar líneas)**: `water-only`, `rock-face`

Archivos de datos ligeros reproducibles:
- [final_summary.csv](final_summary.csv) / [final_summary.json](final_summary.json)
- [multimodel_summary.csv](multimodel_summary.csv) / [multimodel_summary.json](multimodel_summary.json)

## Resultados V0.2.2 (`3ef3cb1`) vs V0.2.3 (`segformer_safety`)

| Caso | Split | Versión | Vis (%) | Líneas med. | Longitud med. (m) | Toggle (%) | LOST (%) | Drift P95 (m) | Occl (%) | Obst (%) | Neg (%) | FPS | Lat P95 (ms) | Reproj (px) | Switches |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `riverside-path` | tune | V0.2.2 | 81.08 | 2.79 | 0.591 | 0.96 | 0.00 | — | — | — | — | 9.31 | 48.14 | 1.19 | 0 |
| `riverside-path` | tune | V0.2.3 | 90.27 | 4.66 | 0.655 | 6.60 | 2.65 | — | — | 0.00 | — | 9.38 | 54.73 | 1.18 | 1 |
| `citec-lobby` | tune | V0.2.2 | 27.33 | 0.61 | 0.471 | 17.53 | 71.43 | — | — | — | — | 9.36 | 50.10 | 1.05 | 0 |
| `citec-lobby` | tune | V0.2.3 | 49.37 | 1.99 | 0.736 | 21.62 | 44.30 | — | — | 0.00 | — | 9.02 | 81.79 | 1.34 | 2 |
| `zurich-alley` | holdout | V0.2.2 | 39.85 | 0.40 | 0.612 | 3.12 | 41.35 | — | — | — | — | 9.56 | 49.50 | 1.01 | 0 |
| `zurich-alley` | holdout | V0.2.3 | 60.98 | 0.94 | 0.759 | 10.00 | 25.20 | — | — | 0.00 | — | 8.82 | 69.28 | 1.11 | 1 |
| `metro-light` | holdout | V0.2.2 | 14.96 | 0.24 | 0.520 | 23.20 | 82.68 | — | — | — | — | 9.87 | 69.59 | 0.32 | 0 |
| `metro-light` | holdout | V0.2.3 | 33.33 | 1.32 | 0.677 | 40.17 | 62.60 | — | — | — | — | 9.47 | 84.49 | 0.70 | 1 |
| `tum-moving-floor` | diagnostic | V0.2.2 | 78.68 | 1.98 | 0.674 | 3.01 | 4.41 | — | — | — | — | 9.72 | 41.82 | 1.04 | 0 |
| `tum-moving-floor` | diagnostic | V0.2.3 | 73.33 | 3.01 | 0.935 | 7.69 | 2.22 | 0.054 | 0.00 | 0.00 | — | 9.65 | 75.87 | 1.14 | 4 |
| `tum-people` | diagnostic | V0.2.2 | 51.85 | 0.60 | 0.407 | 15.38 | 7.41 | — | — | — | — | 9.59 | 37.39 | 0.89 | 0 |
| `tum-people` | diagnostic | V0.2.3 | 66.92 | 1.01 | 0.282 | 11.81 | 3.76 | 0.730 | 0.47 | 0.62 | — | 9.53 | 49.85 | 0.86 | 0 |
| `tum-turn` | diagnostic | V0.2.2 | 78.87 | 2.37 | 0.592 | 3.68 | 4.93 | — | — | — | — | 9.57 | 55.40 | 0.92 | 0 |
| `tum-turn` | diagnostic | V0.2.3 | 60.14 | 2.86 | 0.948 | 13.77 | 4.90 | 0.478 | 0.26 | 0.27 | — | 9.53 | 50.77 | 1.03 | 8 |
| `water-only` | negative | V0.2.2 | 9.09 | 0.39 | 0.571 | 9.33 | 58.44 | — | — | — | 9.09 | 9.87 | 45.71 | 0.40 | 0 |
| `water-only` | negative | V0.2.3 | 0.00 | 0.00 | 0.000 | 0.00 | 0.00 | — | — | — | 0.00 | 9.74 | 12.86 | — | 0 |
| `rock-face` | negative | V0.2.2 | 0.00 | 0.00 | 0.000 | 0.00 | 0.00 | — | — | — | 0.00 | 9.82 | 9.24 | — | 0 |
| `rock-face` | negative | V0.2.3 | 0.00 | 0.00 | 0.000 | 0.00 | 0.00 | — | — | — | 0.00 | 9.74 | 10.84 | — | 0 |
| `eth-light` | diagnostic | V0.2.2 | 17.31 | 0.20 | 0.429 | 5.88 | 66.67 | — | — | — | — | 9.70 | 40.57 | 1.03 | 0 |
| `eth-light` | diagnostic | V0.2.3 | 15.69 | 0.51 | 0.597 | 6.12 | 56.21 | — | — | — | — | 9.36 | 56.55 | 1.18 | 0 |

## Evaluación comparativa de modelos (`SegFormer` vs `SeaFormer 384` vs `TopFormer FP32`)

| Caso | Config | Vis (%) | Líneas med. | LOST (%) | Drift P95 (m) | Occl (%) | Obst (%) | Neg (%) | FPS |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `riverside-path` | `segformer_safety` | 90.27 | 4.66 | 2.65 | — | — | 0.00 | — | 9.38 |
| `riverside-path` | `seaformer_384` | 36.44 | 1.86 | 14.41 | — | — | 0.00 | — | 9.94 |
| `riverside-path` | `topformer_fp32` | 91.53 | 4.50 | 2.54 | — | — | 0.00 | — | 9.68 |
| `zurich-alley` | `segformer_safety` | 60.98 | 0.94 | 25.20 | — | — | 0.00 | — | 8.82 |
| `zurich-alley` | `seaformer_384` | 61.48 | 0.98 | 17.78 | — | — | 0.00 | — | 9.34 |
| `zurich-alley` | `topformer_fp32` | 61.36 | 1.04 | 22.73 | — | — | 0.00 | — | 9.33 |
| `tum-moving-floor` | `segformer_safety` | 73.33 | 3.01 | 2.22 | 0.054 | 0.00 | 0.00 | — | 9.65 |
| `tum-moving-floor` | `seaformer_384` | 73.19 | 2.36 | 0.72 | 0.118 | 0.02 | 0.02 | — | 9.91 |
| `tum-moving-floor` | `topformer_fp32` | 90.55 | 3.17 | 0.00 | 0.190 | 0.00 | 0.00 | — | 9.60 |
| `tum-turn` | `segformer_safety` | 60.14 | 2.86 | 4.90 | 0.478 | 0.26 | 0.27 | — | 9.53 |
| `tum-turn` | `seaformer_384` | 96.48 | 5.18 | 2.11 | 1.162 | 1.41 | 1.91 | — | 9.42 |
| `tum-turn` | `topformer_fp32` | 82.19 | 3.92 | 2.05 | 0.537 | 0.37 | 0.84 | — | 9.66 |
| `water-only` | `segformer_safety` | 0.00 | 0.00 | 0.00 | — | — | — | 0.00 | 9.74 |
| `water-only` | `seaformer_384` | 18.57 | 0.87 | 2.86 | — | — | — | 18.57 | 9.12 |
| `water-only` | `topformer_fp32` | 17.33 | 0.92 | 52.00 | — | — | — | 17.33 | 9.02 |

### Diagnóstico de iteraciones clave
1. **Descarte de `solvePnPRefineLM` en `FloorTracker`**: en secuencias públicas con intrínsecos aproximados degradaba altura, cabeceo y alabeo; sustituido por normalización `G2N` con chequeo de ortogonalidad y altura admisible `[0.22, 3.8] m`.
2. **Frustum dinámico y componente conectado mayor**: evita líneas deformadas por distorsión radial y astillas aisladas al recortar contra la máscara semántica.
3. **Veto de agua turbia + umbral asimétrico `0.58` en `SegFormer-B0 INT8`**: elimina el `9.09 %` de falsas líneas de V0.2.2 en `water-only` sin penalizar `riverside-path` (`90.27 %` Vis), mientras `seaformer_384` y `topformer_fp32` siguen filtrando falsas detecciones sobre agua (`18.57 %` y `17.33 %`).

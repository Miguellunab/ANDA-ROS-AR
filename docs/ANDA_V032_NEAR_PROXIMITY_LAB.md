# ANDA V0.3.2 — Regla de Proximidad sobre Distribución Espacial Fija

**Rama:** `research/near-proximity-lab` (basada en `research/progressive-heading-lab` @ `a27c078`)  
**Worktree:** `/Volumes/HumanDev/ANDA/worktrees/near-proximity-lab`  
**Perfil experimental:** [`config/v032/near_proximity_exp_profile.yaml`](file:///Volumes/HumanDev/ANDA/worktrees/near-proximity-lab/config/v032/near_proximity_exp_profile.yaml)  
**Resultados y vídeos comparativos:** `/Volumes/HumanDev/ANDA/Results/V032-Near-Proximity-Lab/`

---

## 1. Diagnóstico del Problema

Al analizar `P01_B04_Caminata_Natural` con la configuración progresiva previa (`step_spacing_m = 0.42 m`, `start_dist_m = 0.25 m`, `display_optics.hfov_deg = 44.5°`, `rgb_camera.nominal_hfov_deg = 72.0°`, `eye_height_m = 2.15 m`):

1. **Salto sistemático de `row 0` en cada pista nueva y realineación:** Las filas fijas se calculaban en `s_k = (r + 0.5) * 0.42 = 0.21, 0.63, 1.05... m`. Como `0.21 m < start_dist_m (0.25 m)`, `first_row` arrancaba siempre en `row 1 (0.63 m)`. Con inclinación natural de cabeza (`pitch = 75°..84°`), el borde inferior de las pantallas OLED (`44.5°` HFOV) proyecta en el suelo hasta `-0.32..+0.05 m`, dejando hasta **87–88% de la zona inferior del OLED vacía** (~88% de todos los huecos excesivos en `B04`).
2. **Desalineación de fase respecto al borde inferior OLED:** Con `pitch ≈ 57°..65°`, la rejilla fija `0.21, 0.63, 1.05 m` podía fallar por unos centímetros el borde inferior proyectable del OLED (p. ej. `0.67 m`), saltando la primera referencia visible a `0.99..1.05 m`.
3. **Bug de opacidad congelada en `r_idx < first_row` (`spatial_core.py`):** Filas recién creadas cerca del borde inferior dejaban de avanzar su `fade_in` si el usuario avanzaba `>= 1 mm` antes de completar la transición.
4. **Escalonamiento innecesario fuera del OLED:** En `in_turn_wave`, las filas situadas por debajo del borde inferior OLED consumían turnos de `spawn_order`, retrasando la aparición de la primera fila visible.

---

## 2. Regla de Proximidad Implementada (Sin Deslizamiento ni Persecución)

- **Geometría pura OLED vs RGB (`pose_buffer.py`):**
  - `display_floor_near_bound_along_track(...)`: calcula la intersección cerrada `[d_lo, d_hi]` de la recta del suelo en la dirección de marcha con el frustum OLED (`display_optics`, independiente del FOV RGB de `72°`).
  - `project_display_floor_footprint_world(...)` y `project_rgb_floor_footprint_world(...)`: proyectan el contorno real de OLED y RGB al suelo para su visualización en BEV.
- **Fase fija por pista (`SpatialTrack.phase_offset_m` en `spatial_core.py`):**
  - Al crear o realinear una pista (`_reset_track` / `_transition_track`), se fija una única vez:
    `phase_offset_m = max(near_min_dist_m, d_lo) % step_spacing_m` (con margen inferior `near_display_margin_frac = 0.05`).
  - Todas las filas de la pista permanecen sobre la red fija `s_k = phase_offset_m + r * step_spacing_m`. Las líneas creadas son **100% inmóviles en mundo** (`0.00000 mm` deriva, `0.00000°` ángulo); al inclinar la cabeza o acercarse, las filas cercanas se generan sobre la misma red sin perseguir el borde inferior de pantalla.
- **Parámetros configurables (`SpatialDevConfig` en `calibration.py`):**
  - `near_proximity_enabled: bool = False` (desactivado por defecto para preservar exactamente el comportamiento previo; activado en `near_proximity_exp_profile.yaml` y con `SpatialFloorCore.toggle_near_proximity()`).
  - `near_min_dist_m: float = 0.12`
  - `near_display_margin_frac: float = 0.05`
- **Visualización diferenciada OLED vs RGB (`dev_dashboard.py`):**
  - `compose_preview_dashboard(..., highlight_projection_area=True)` atenúa la zona exterior vista solo por cámara RGB (`72°`), destaca el área proyectable OLED (`44.5°`) y su límite inferior en ámbar tanto en la vista RGB como en el mapa BEV, y reporta `1aRef`, `LimOLED` y espacio desaprovechado.

---

## 3. Resultados Reales en `P01_B04_Caminata_Natural` (y Regresión `P01_B01`)

| Métrica (`P01_B04`, 59.98 s) | Estable ANTES | Estable DESPUÉS | Híbrido Exp ANTES | Híbrido Exp DESPUÉS |
| --- | ---: | ---: | ---: | ---: |
| Deriva mundo (`mm` / `°`) | `0.00000 / 0.00000` | `0.00000 / 0.00000` | `0.00000 / 0.00000` | `0.00000 / 0.00000` |
| Wipes abruptos | `0` | `0` | `0` | `0` |
| Realineaciones `Mov/Mir (T/F)` | `21/0 (0/0)` | `21/0 (0/0)` | `19/3 (3/0)` | `19/3 (3/0)` |
| 1ª ref. visible en pista (med / p90, m) | `0.506 / 0.902` | **`0.459 / 0.885`** | `0.534 / 0.910` | **`0.479 / 0.914`** |
| 1ª ref. en realineación (med, m) | `0.623` | **`0.461`** | `0.624` | **`0.342`** |
| % altura OLED inf. vacía (med / p95 / máx) | `13.1% / 48.0% / 87.4%` | **`10.7% / 30.9% / 40.3%`** | `13.9% / 65.8% / 88.4%` | **`13.9% / 32.7% / 40.4%`** |
| Ticks con `>35%` OLED inf. vacío | `8.6%` | **`1.7%`** | `13.4%` | **`2.4%`** |
| Espacio útil desaprovechado (med / p90, m) | `0.109 / 0.340` | **`0.047 / 0.288`** | `0.117 / 0.377` | **`0.051 / 0.299`** |
| Ticks con hueco `> 0.42 m` | `99 (3.2%)` | **`15 (0.5%)`** | `229 (7.3%)` | **`26 (0.8%)`** |

En `P01_B01_Cabeza_Estatica`, las 4 variantes mantienen `0.00%` marcha, `0.00000 mm` deriva y `0/0` anticipaciones.

---

## 4. Reproducción

```bash
# Pruebas unitarias (desde /Volumes/HumanDev/ANDA/worktrees/near-proximity-lab)
PYTHONPATH="/Volumes/HumanDev/anda_env/v030_pydeps:$PWD/src/anda_ar_v03:$PWD/src/anda_ar_v02:$PWD/src/anda_ar_lines:$PWD/src/anda_ar_perception" \
/Volumes/HumanDev/anda_env/ros2_ws/.pixi/envs/default/bin/pytest -q src/anda_ar_v03/test/

# Laboratorio comparativo ANTES vs DESPUÉS en B04
PYTHONPATH="/Volumes/HumanDev/anda_env/v030_pydeps:$PWD/src/anda_ar_v03:$PWD/src/anda_ar_v02:$PWD/src/anda_ar_lines:$PWD/src/anda_ar_perception" \
/Volumes/HumanDev/anda_env/ros2_ws/.pixi/envs/default/bin/python3 -m anda_ar_v03.lab_near_proximity
```

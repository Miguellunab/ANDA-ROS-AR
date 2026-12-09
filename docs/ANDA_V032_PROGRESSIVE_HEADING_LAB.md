# ANDA V0.3.2 Lab — Transición Progresiva, Modo Híbrido y Frecuencia del Filtro Causal

**Rama:** `research/progressive-heading-lab` (basada en `development/v0.3.2-preview` @ `13ec84d`)  
**Worktree:** `/Volumes/HumanDev/ANDA/worktrees/progressive-heading-lab`  
**Perfil experimental:** [`config/v032/progressive_heading_exp_profile.yaml`](file:///Volumes/HumanDev/ANDA/worktrees/progressive-heading-lab/config/v032/progressive_heading_exp_profile.yaml)  
**Resultados y vídeos:** `/Volumes/HumanDev/ANDA/Results/V032-Progressive-Heading-Lab/`

---

## 1. Arquitectura de la Renovación Progresiva (`spatial_core.py`)

Para evitar que toda la pista desaparezca o se reconstruya de golpe en un giro, preservando al 100% el anclaje métrico al suelo (`0.00000 mm` de deriva y `0.00000°` de rotación):

- `SpatialLine` incorpora `local_opacity`, `is_retiring`, `spawn_delay_s` y `retire_duration_s`. Sus coordenadas mundiales (`center_xy`, `tangent_xy`, `normal_xy`) permanecen **inmutables** durante toda su vida útil.
- Al cambiar de rumbo (`SpatialFloorCore._transition_track`), cuando `progressive_transition=True`:
  - Las líneas activas previas pasan a `_retiring_lines` con duración adaptativa según relevancia espacial:
    - Zona de paso cercana (`d <= 1.80 m`, `|u_new| <= 0.70 m`, adelante): `retire_fade_near_s = 0.95 s`.
    - Líneas lejanas/desalineadas: `retire_fade_far_s = 0.55 s` (`0.45 s` si `d > 2.5 m`).
    - Líneas ya rebasadas (`< behind_retire_m`): `<= 0.28 s`.
    - Solapamiento 2D (`segment_2d_distance <= 0.22 m`) con una línea nueva entrante: acelera a `retire_fade_overlap_s = 0.42 s` (cross-dissolve limpio).
  - La nueva `SpatialTrack` genera sus filas de forma escalonada de cerca hacia lejos (`line_spawn_stagger_s = 0.05 s`, `line_fade_in_s = 0.35 s`).
- Con `progressive_transition=False` (V0.3.2 Preview original), `_transition_track` delega directamente en `_reset_track`, manteniendo retrocompatibilidad exacta.

---

## 2. Ajuste del Modo Híbrido Experimental

Parámetros añadidos a `SpatialDevConfig` (defaults conservan intacto V0.3.2 Preview) y activados en `progressive_heading_exp_profile.yaml`:

- `gaze_anticipate_pause_min_s: 0.35` (vs `0.45`)
- `gaze_anticipate_deg: 30.0` (vs `28.0`)
- `gaze_anticipate_hold_s: 0.55` (vs `0.65`)
- `gaze_anticipate_max_omega_rads: 0.45` con `gaze_anticipate_use_short_omega: true` (ventana corta `0.18 s` en lugar de `0.45 s`)
- `gaze_anticipate_max_gyr_rms: 0.85` (vs `0.45`, tolerando pequeños ajustes de pitch al mirar el suelo)
- `gaze_anticipate_cone_deg: 14.0` (vs `12.0`)
- `gaze_anticipate_require_down_gaze: true` (rechaza miradas horizontales por encima de `down_gaze_exit_deg`)
- `gaze_anticipate_soft_decay_rate: 1.5` (decaimiento suave en lugar de reset brusco si el usuario sigue mirando en el mismo cono)

---

## 3. Verificación Causal sobre `P01_B01..B04`

Ejecutar desde el worktree:
```bash
PYTHONPATH="/Volumes/HumanDev/anda_env/v030_pydeps:$PWD/src/anda_ar_v03:$PWD/src/anda_ar_v02:$PWD/src/anda_ar_lines:$PWD/src/anda_ar_perception" \
/Volumes/HumanDev/anda_env/ros2_ws/.pixi/envs/default/bin/python3 -m anda_ar_v03.lab_progressive_heading
```

Principales mediciones reales (detalles completos en `/Volumes/HumanDev/ANDA/Results/V032-Progressive-Heading-Lab/REPORT.md`):
- **`P01_B01_Cabeza_Estatica`**: `0.00%` marcha, `0.000 m` distancia, `0.00000 mm` deriva y `0` falsas anticipaciones en las 4 variantes.
- **`P01_B03_Caminata_Abajo`**: wipes abruptos `8 -> 0`, saltos visuales `10 -> 0` (`jump_max 8.00 -> 1.12`), supervivencia media en giro `0.00 -> 3.09` líneas.
- **`P01_B04_Caminata_Natural`**: wipes abruptos `12/13 -> 0`, saltos visuales `20 -> 0` (`jump_max 9.00 -> 1.14`), anticipaciones reales en híbrido `1/0 -> 3/0` (`t=8.98s`, `t=15.93s`, `t=54.17s`; adelanto medio `1.85 s`, error medio `6.3°`).
- **Frecuencia filtro causal (`60 Hz` vs `~30.3 Hz`)**: confirmado en `v03_node.py` (`plan_period=0.033s`, `CausalBiquad fs=60.0`), reduciendo `az_rms` mediano ~`27–31%` y `walking_pct` ~`3.7–5.0%` en `B02..B04`; `fs=30.303` restaura prácticamente el comportamiento de `60 Hz`.

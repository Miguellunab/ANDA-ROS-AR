# ANDA V0.2.4 · Guía cercana de marcha, persistencia de corredor y estabilidad temporal

Rama `development/v0.2.4` — parte de V0.2.3 (`ed7bce7`) para alinear el comportamiento visual y geométrico de ANDA con un sistema de asistencia inmediata a la marcha, con líneas cercanas, separación natural, orientación transversal inicial, persistencia del corredor activo y comparativas sincronizadas a velocidad real (`1x` y `0.5x`).

## Cambios principales

### 1. Escala monocular y pitch inicial (`ground_geometry.py`, `floor_tracker.py`, `floor_memory.py`)
- **`estimate_initial_pitch_deg`**: elimina el salto discreto a `default_pitch_deg` cuando el borde superior de suelo está muy alto (`v_top <= 0.06 * h`), reduce el sobre-offset (`+7.5°`, o `+4.5°` si `v_top <= 0.06 * h`) y amplía el rango inferior a `[8.0°, 34.0°]`, evitando estirar la separación en secuencias mirando al frente (`zurich-alley`, `metro-light`).
- **Regularización suave de altura (`regularize_homography_height`)**: cuando la altura recuperada de la homografía se sale de `[0.84, 1.18] * camera_height_m`, aplica un ajuste progresivo (`blend=0.25`) sobre la proyección rígida `SE(3)` validando siempre el error de reproyección (`err_reg <= max(6.0, reproj_err_px + 1.4)`), y acota el rango aceptado a `[max(0.35, 0.55*h_ref), min(3.2, 1.65*h_ref)]`. Esto evita el colapso de escala monocular a `0.41 m` visto en `riverside-path` V0.2.3.
- **Memoria cercana confiable (`FloorMemoryGrid`)**: reduce el alcance por defecto a `max_range_m=4.2 m` y eleva el ángulo rasante mínimo a `min_grazing_deg=6.0°`.

### 2. Guía cercana, orientación transversal y persistencia del corredor (`adaptive_planner.py`, `v02_node.py`)
- **Parámetros configurables de marcha inmediata**:
  - `separacion_m=0.42` (antes `0.60`), `cantidad=5` (antes `6`), `longitud_m=0.72` (antes `0.80`), `grosor_cm=3.5` (antes `4.0`), `start_dist_m=0.28` (antes `0.40`), `max_range_m=3.20` (antes `5.50`).
  - `PlannerConfig`: `min_length_m=0.22`, `max_length_m=1.00`, `max_start_gap_m=2.60`.
- **Dirección inmediata de marcha y primera línea transversal (`_estimate_walking_heading`)**: combina desplazamiento reciente en ventana (`0.25–0.85 s`, `>= 0.25 m`) con la mirada cuando concuerdan dentro de `35°`; las líneas de `GroundTrajectory` se construyen estrictamente normales a `heading_xy`, manteniendo la primera línea transversal al avance inmediato.
- **Persistencia e histéresis de corredor (`_extract_connected_corridor`)**:
  - Mantiene referencia lateral del corredor activo (`corridor_u_ref`, `corridor_span_ref`) y elimina el sesgo por anchura que premiaba saltar a superficies adyacentes más anchas (como la carretera en `riverside-path`).
  - Limita el offset de arranque (`corridor_max_start_offset_m=0.45 m`) y la deriva lateral por paso (`max_lateral_step_m=0.06 m` por `ds=0.15 m`).
  - Si aparece una barrera lateral o un salto de corredor (`> 0.42 m` o sin solape tras barrera), oculta las líneas (`[]`) salvo que la cámara se acerque (`<= 0.38 m`) y el nuevo corredor persista `>= 0.60 s` (`corridor_switch_confirm_s`).
  - Ocultación inmediata (`opacity=0.0` sin fade lento) si `CELL_BLOCKED` invade una línea activa en `_merge_with_grace`.
- **Estabilidad ante rotaciones de cabeza**: amplía zona muerta e histéresis (`heading_deadzone_deg=18.0°`, `heading_confirm_ms=280.0 ms`, `fast_turn_deg=36.0°`, `fast_turn_confirm_ms=130.0 ms`), separa actualización de proyección pura de replanificación estructural (`rotated_enough >= 8.0°`), y usa cross-fade (`init_prog=0.30`) en cambios de trayectoria.
- **Cola de salida (`/anda/image_augmented`)**: `depth=2` (`BEST_EFFORT`) en `v02_node.py` para evitar descartes de frames ya renderizados bajo carga de grabación.

### 3. Vídeos comparativos a velocidad real y distinción de estados (`media.py`, `evaluate_v024.py`)
- **`compute_frame_schedule`**: genera flujo CFR a `30 fps` respetando los timestamps exactos de `rosbag2` a `1x` y `0.5x`.
- **`format_panel_status` y `render_missing_frame`**: distingue visualmente `SIN SALIDA (frame omitido)` (panel atenuado con banda naranja) frente a `OCULTO: <motivo>` (frame RGB intacto donde ANDA decidió no dibujar líneas) y `ACTIVO (<N> lin)`.

## Comandos de ejecución

```bash
# 1. Compilar y verificar instalación
./scripts/anda build
./scripts/anda verify

# 2. Ejecutar ANDA V0.2.4 en PC (parámetros configurables)
ANDA_PROFILE=pc ./scripts/anda v0.2.4
ANDA_PROFILE=pc ./scripts/anda v0.2.4 separacion_m:=0.45 cantidad:=5 longitud_m:=0.72 start_dist_m:=0.28 max_range_m:=3.20

# 3. Monitor y reinicio desde otra terminal
./scripts/anda v0.2.4-monitor
./scripts/anda v0.2.4-reset

# 4. Pruebas unitarias y evaluación comparativa V0.2.3 vs V0.2.4 (1x y 0.5x)
./scripts/optimization-lab build
./scripts/optimization-lab test
python3 research/v024/evaluate_v024.py
```

## Resultados comparativos V0.2.3 (`ed7bce7`) vs V0.2.4

| Caso | Split | Versión | Vis (%) | Líneas med. | Long. med. (m) | LOST (%) | Cambios tray. | h min (m) | Drift P95 (m) | Occl (%) | Obst (%) | Neg (%) | FPS |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `riverside-path` | tune | V0.2.3 | 90.27 | 4.66 | 0.655 | 2.65 | 1 | 0.41 | — | — | 0.00 | — | 9.38 |
| `riverside-path` | tune | V0.2.4 | 87.72 | 3.99 | 0.627 | 5.26 | 0 | 0.66 | — | — | 0.00 | — | 9.42 |
| `zurich-alley` | holdout | V0.2.3 | 60.98 | 0.94 | 0.759 | 25.20 | 1 | 0.52 | — | — | 0.00 | — | 8.82 |
| `zurich-alley` | holdout | V0.2.4 | 53.68 | 1.21 | 0.779 | 18.38 | 0 | 0.66 | — | — | 0.00 | — | 9.84 |
| `metro-light` | holdout | V0.2.3 | 33.33 | 1.32 | 0.677 | 62.60 | 1 | 0.93 | — | — | — | — | 9.47 |
| `metro-light` | holdout | V0.2.4 | 31.45 | 1.02 | 0.682 | 64.52 | 0 | 0.69 | — | — | — | — | 9.58 |
| `tum-turn` | diagnostic | V0.2.3 | 60.14 | 2.86 | 0.948 | 4.90 | 8 | 1.03 | 0.478 | 0.26 | 0.27 | — | 9.53 |
| `tum-turn` | diagnostic | V0.2.4 | 39.04 | 1.29 | 0.830 | 2.05 | 3 | 1.07 | 0.333 | 0.00 | 0.00 | — | 9.78 |
| `citec-lobby` | tune | V0.2.3 | 49.37 | 1.99 | 0.736 | 44.30 | 2 | 0.84 | — | — | 0.00 | — | 9.02 |
| `citec-lobby` | tune | V0.2.4 | 46.95 | 1.63 | 0.779 | 48.78 | 1 | 0.68 | — | — | 0.00 | — | 9.57 |
| `water-only` | negative | V0.2.3 | 0.00 | 0.00 | 0.000 | 0.00 | 0 | — | — | — | — | 0.00 | 9.74 |
| `water-only` | negative | V0.2.4 | 0.00 | 0.00 | 0.000 | 0.00 | 0 | — | — | — | — | 0.00 | 10.00 |
| `rock-face` | negative | V0.2.3 | 0.00 | 0.00 | 0.000 | 0.00 | 0 | — | — | — | — | 0.00 | 9.74 |
| `rock-face` | negative | V0.2.4 | 0.00 | 0.00 | 0.000 | 0.00 | 0 | — | — | — | — | 0.00 | 9.57 |

## Limitaciones pendientes y compromisos observados

1. **Reducción de cobertura lejana por diseño (`tum-turn` Vis `60.14 % -> 39.04 %`, `zurich-alley` `60.98 % -> 53.68 %`)**: al reducir `max_range_m` a `3.20 m` y exigir confirmación de giro (`280 ms`) e histéresis de corredor (`0.60 s`), las zonas donde no hay suelo cercano confiable dentro de `3.20 m` dejan de recibir líneas lejanas proyectadas. A cambio, en `tum-turn` caen `Drift P95` (`0.478 -> 0.333 m`), `Occl` (`0.26 -> 0.00 %`), `Obst` (`0.27 -> 0.00 %`), `LOST` (`4.90 -> 2.05 %`) y `Cambios tray.` (`8 -> 3`).
2. **Seguimiento visual en escenas con desenfoque/contraluz (`metro-light` `64.52 % LOST`, `citec-lobby` `48.78 % LOST`)**: sin IMU ni odometría externa, el flujo óptico LK y ORB siguen perdiendo correspondencias sobre suelos muy homogéneos o con desenfoque rápido. Queda preparado para acoplarse con la interfaz rápida de orientación basada en IMU en desarrollo paralelo.
3. **Calibración monocular aproximada**: aunque la regularización suave de altura frena el colapso extremo (`0.41 -> 0.66 m` en `riverside-path`), la escala métrica absoluta en vídeos sin intrínsecos conocidos sigue dependiendo de `camera_height_m` e inclinación estimada.
4. **Pendiente de validación con el nuevo vídeo indoor de laboratorio**: cuando se incorpore mediante `./scripts/optimization-lab import`, deberá verificarse con sus intrínsecos reales y la tabla de velocidad real `1x`/`0.5x`.

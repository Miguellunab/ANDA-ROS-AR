# ANDA V0.1 — Sistema Integrado de Realidad Aumentada

ANDA V0.1 integra en un único flujo ejecutable la captura calibrada de cámara, el posicionamiento espacial 6DoF mediante ArUco, la segmentación semántica en tiempo real (SegFormer-B0 INT8), el mapa dinámico de ocupación y obstáculos (`anda_ar_occupancy`), el planificador mundial de corredor (`anda_ar_algorithm`) y la proyección AR sobre vídeo real (`anda_ar_system`).

## Arquitectura y flujo de datos

```text
/camera/image_raw + /camera/camera_info  (v4l2_camera, 640x480 @ 30 FPS)
   ├──▶ anda_aruco_pose       ──▶ /anda/camera_pose, /anda/tracking_valid, /anda/image_debug
   ├──▶ anda_ar_perception    ──▶ /anda/semantic_mask, /anda/image_segmentation (~6-8 Hz INT8)
   │                                    │
   │                                    ▼
   │                            anda_ar_occupancy ──▶ /anda/occupancy_map (0.05 m/celda, 6x6 m)
   │                                    │
   └──────────────────────────▶ anda_v01 (AndaV01Node)
                                        ├──▶ /anda/image_augmented (líneas verdes + HUD)
                                        ├──▶ /anda/lineas (MarkerArray en marker_0)
                                        ├──▶ /anda/plan_map_image (mapa superior + líneas)
                                        ├──▶ /anda/debug_view (mosaico 2x2 de depuración)
                                        └──▶ /anda/v01_metrics (JSON)
```

Los paquetes previos (`anda_ar_camera`, `anda_ar_pose`, `anda_ar_lines`, `anda_ar_perception`, `anda_ar_floor`, `anda_ar_occupancy` y `anda_ar_algorithm`) se conservan intactos e independientes.

## Compatibilidad de ocupación, rejillas y coordenadas

- **Mapeo estricto de estados (`OccupancyGridAdapter`)**:
  - `0` (`STATE_FREE`) → subcelda libre.
  - `>= 65` (`90` obstáculo, `95` pared, `100` persona) → `Celda.OCUPADA` (`100`).
  - `-1` (`STATE_UNKNOWN`), `50` (`STATE_OCCLUDED` / incierto) o fuera del mapa → `Celda.DESCONOCIDA` (`-1`).
  - Prioridad por huella rectangular: `OCUPADA` si **cualquier** muestra cae en obstáculo/pared/persona; `LIBRE` únicamente si **todas** las muestras están dentro del mapa y confirmadas como `0`; `DESCONOCIDA` en cualquier otro caso.
- **Puente multirresolución con rotación (`0.05 m` → `0.16 m`)**:
  - `anda_ar_algorithm` consulta celdas de `0.16 × 0.16 m` y huellas de línea de `0.067 × hasta 3.20 m` alineadas con la dirección de marcha.
  - `OccupancyGridAdapter.clasificar()` muestrea cada rectángulo rotado con paso `0.65 × resolution_m` (`0.0325 m`) y margen interior `eps` en los bordes, garantizando cobertura completa de toda subcelda de `0.05 m` sin invadir celdas vecinas por error de redondeo.
- **Sistema de coordenadas**:
  - El marco mundial es `marker_0` (`+X` derecha, `+Y` avance, `+Z` arriba, suelo en `Z = ground_plane_z`).
  - `extract_camera_pose()` extrae traslación y eje óptico `+Z_cam` en mundo; si la cámara apunta casi verticalmente hacia abajo (`||fwd[:2]|| < 0.15`), usa `-Y_cam` en XY para evitar giros erráticos de rumbo.
  - `FlatSurfaceAdapter` devuelve `origin.position.z` del `OccupancyGrid`.

## Sincronización temporal y caducidad

- **Emparejamiento imagen-pose (`PoseSyncBuffer`)**: cada imagen `/camera/image_raw` se empareja con su pose exacta (o interpolada/cercana dentro de `max_render_pose_diff_ms = 25 ms`, espera máxima `pose_sync_wait_ms = 45 ms`).
- **Desaparición inmediata al perder seguimiento**: si `/anda/tracking_valid` es `false` o expira `pose_timeout_ms` (`350 ms`), `AndaV01Node` reinicia `MotorLineas`, elimina los marcadores en `/anda/lineas` y oculta las líneas al instante.
- **Tolerancia a la cadencia de SegFormer sin parpadeo**: `map_timeout_ms = 1500 ms` permite trabajar con la frecuencia real de SegFormer-B0 INT8 en CPU (`~6–8 Hz`, retraso `~120–250 ms`) sin parpadeos ni reinicios de IDs, invalidando automáticamente las líneas si el mapa deja de actualizarse durante `> 1.5 s`.
- **Sellos no monótonos**: el nodo mantiene monotonía efectiva frente a publicaciones de decaimiento o reinicio de `anda_ar_occupancy` (`now_ros`) frente a actualizaciones de máscara (`mask.header.stamp`), validando la frescura real tanto por sello como por reloj monotónico de recepción.

## Comandos de uso

Desde `/home/miguel/Documentos/ANDA-ROS-AR`:

```bash
# Compilar todos los paquetes (solo tras cambios o primera vez)
./scripts/anda build

# Inicio normal (cámara + pose + percepción + ocupación + V0.1 + visor AR)
./scripts/anda v0.1

# Con modo espejo visual (voltea imagen AR y percepción manteniendo HUD legible)
./scripts/anda v0.1 --mirror

# Con visualizaciones de depuración (abre además el mosaico 2x2 /anda/debug_view)
./scripts/anda v0.1 --debug

# Combinación completa: espejo + depuración
./scripts/anda v0.1 --mirror --debug

# Modo sin ventanas gráficas (headless)
./scripts/anda v0.1 --no-gui
```

Comandos auxiliares mientras `anda v0.1` está activo (en otra terminal):

```bash
# Monitor de consola en tiempo real
./scripts/anda v0.1-monitor

# Reiniciar el mapa acumulado y el planificador de líneas
./scripts/anda v0.1-reset

# Cambiar parámetros en caliente sin reiniciar
./scripts/anda exec ros2 param set /anda_v01 mirror true
./scripts/anda exec ros2 param set /anda_v01 fuente_rumbo mirada
./scripts/anda exec ros2 param set /anda_v01 show_axes true
./scripts/anda exec ros2 param set /anda_v01 separacion_m 0.55
```

### Detención completa y verificación de liberación de la webcam

```bash
./scripts/anda stop
fuser -v /dev/video0
podman ps -a
```

`./scripts/anda stop` detiene y elimina el contenedor `anda-ros-ar` y comprueba con `fuser` que `/dev/video0` haya quedado libre.

## Limitaciones conocidas de ANDA V0.1

1. **Dependencia temporal de ArUco**: mientras no se integre el seguimiento 6DoF de las gafas VITURE Luma Ultra, la cámara debe mantener el marcador `DICT_4X4_50` ID `0` visible para actualizar pose y mapa. Al perderlo, las líneas desaparecen de inmediato; a distancias `> 2 m`, el ruido angular de ArUco introduce vibración en los bordes lejanos.
2. **Suposición de suelo plano (`Z = ground_plane_z`)**: sin sensor de profundidad real, las superficies horizontales elevadas clasificadas erróneamente como suelo por SegFormer se proyectan al plano `Z = 0`.
3. **Sin profundidad detrás de obstáculos**: solo se registra la frontera visible de contacto en el suelo (`90/95/100`) y las celdas previamente conocidas que quedan ocultas pasan a `50` (`occluded`). No se conoce el espesor trasero del objeto hasta observarlo desde otro ángulo o incorporar profundidad.
4. **Latencia de segmentación en CPU**: SegFormer-B0 INT8 corre a `~6–8 Hz` (~`110–150 ms` de inferencia), por lo que objetos que aparecen muy rápido tardan `~2` fotogramas de percepción (`~250–350 ms`) en consolidarse en la rejilla de ocupación.
5. **Validación física pendiente**: las pruebas unitarias y de integración sintética ROS 2 validaron la evitación dinámica, la desaparición inmediata y los estados de ocupación; queda pendiente la validación física interactiva apuntando la webcam real hacia el suelo con marcador ArUco, paredes, muebles y personas.

# Arquitectura

## Flujo implementado

`Webcam UVC → V4L2 → v4l2_camera → Image + CameraInfo → visor o consumidor ROS`.

| Interfaz | Tipo | Contrato de captura |
| --- | --- | --- |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | Imagen original de la cámara, codificada inicialmente como RGB de 8 bits por canal. |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | Mismo sello, frame y resolución que la imagen. Los parámetros intrínsecos se cargarán a partir de la calibración de esa cámara y modo. |

`camera_optical_frame` usa la convención óptica de ROS, con +X hacia la derecha de la imagen, +Y hacia abajo y +Z hacia delante. Los sellos se asignan con el reloj ROS en el controlador tras obtener la imagen. La edad medida en el suscriptor comienza en ese sello y no incluye exposición ni tiempo anterior a la entrega del fotograma al controlador. La imagen usa profundidad 1, historial `KEEP_LAST` y entrega `BEST_EFFORT`. El publicador de `CameraInfo` conserva la entrega `RELIABLE` del controlador.

El visor rqt y la herramienta de diagnóstico son suscriptores independientes. El diagnóstico mide pares coincidentes, FPS, huecos de recepción y edad del sello. Comprueba cambios en muestras del contenido sin guardar imágenes.

## Interfaces implementadas en Fase 1D (`anda_ar_pose`)

`Image + CameraInfo → ArucoTracker (IPPE_SQUARE + 1-Euro SE(3)) → /anda/camera_pose + /tf + /anda/tracking_valid + /anda/tracking_metrics + /anda/image_debug`.

| Interfaz | Tipo | Contrato en Fase 1D |
| --- | --- | --- |
| `/anda/camera_pose` | `geometry_msgs/msg/PoseStamped` | Pose de la cámara óptica `T_marker_cam` expresada en `marker_0` con el sello exacto de `Image`. Se publica **solo** cuando `tracking_valid` es `true`. |
| `/tf` | `tf2_msgs/msg/TFMessage` | Transformación dinámica `marker_0` → `camera_optical_frame` con el mismo sello. Se emite **solo** cuando `tracking_valid` es `true`. |
| `/anda/tracking_valid` | `std_msgs/msg/Bool` | Estado booleano (`RELIABLE`, profundidad 1) publicado en **cada fotograma** (`false` de inmediato al perder el marcador o faltar calibración). |
| `/anda/tracking_metrics` | `std_msgs/msg/String` | JSON por fotograma con `valid`, `reason`, `position_m`, `distance_m`, `euler_deg` (roll/pitch/yaw XYZ), `quaternion_xyzw`, `reproj_error_px`, `ippe_ratio` y `process_ms`. |
| `/anda/image_debug` | `sensor_msgs/msg/Image` | Imagen `rgb8` (`BEST_EFFORT`) con contorno del marcador, ejes 3D (`drawFrameAxes` en BGR antes de convertir a RGB) y panel HUD de estado/coordenadas. |

En el marco local del marcador (`marker_0`), `+X` apunta a la derecha del marcador, `+Y` hacia arriba en su plano (`Z = 0`) y `+Z` sale perpendicularmente del marcador hacia el lado frontal.

## Interfaces implementadas en Fase 1E (`anda_ar_lines`)

`Image + CameraInfo + /anda/camera_pose + /anda/tracking_valid → ArLinesNode (frustum clip + cv2.projectPoints) → /anda/image_augmented + /anda/lineas + /anda/lines_metrics`.

El paquete `anda_ar_lines` no depende de `anda_ar_pose` ni de OpenCV ArUco: consume únicamente pose 6DoF en mundo (`T_world_cam`), validez e intrínsecos, lo que permite sustituir ArUco por el SDK 6DoF de VITURE manteniendo el anclaje geométrico.

| Interfaz | Tipo | Contrato en Fase 1E |
| --- | --- | --- |
| `/anda/image_augmented` | `sensor_msgs/msg/Image` | Imagen `rgb8` (`BEST_EFFORT`) con líneas verdes proyectadas sobre el suelo (`Z = elevacion_m`) al sincronizarse con la pose del mismo sello. Desaparecen de inmediato cuando `tracking_valid` es `false` o expira `pose_timeout_ms`. Soporta modo espejo estrictamente visual (`mirror`). |
| `/anda/lineas` | `visualization_msgs/msg/MarkerArray` | Marcadores `LINE_LIST` (`TRANSIENT_LOCAL`, `ns="anda"`) en `world_frame` compatibles con `Simulacion-ANDA`; emite `Marker.DELETE` al perder seguimiento. |
| `/anda/lines_metrics` | `std_msgs/msg/String` | JSON por fotograma con `valid`, `reason`, `visible_lines`, `total_lines`, `mirror`, `estilo` activo y `process_ms`. |

En el marco del mundo (`marker_0` sobre suelo), `+X` es el eje lateral, `+Y` la dirección de avance nominal (`rumbo_deg = 0`) y `+Z` la normal hacia arriba.

## Contrato para futura integración VITURE

El anclaje consumirá una pose `T_world_cam` y su estado de validez. Esto permitirá sustituir ArUco por un proveedor VITURE con una transformación de referencia al mundo equivalente. La composición sobre vídeo de webcam (VST) y el renderizado óptico estéreo de las gafas (OST) compartirán `corredor_plano.py` y diferirán únicamente en la etapa final de proyección.

## Interfaces implementadas en Fase 2A (`anda_ar_perception`)

`Image (+ CameraInfo opcional) → SegFormerSegmenter (ONNX Runtime CPU + agregación 5 clases) → /anda/image_segmentation + /anda/semantic_mask + /anda/perception_metrics`.

El paquete `anda_ar_perception` es independiente de `anda_ar_pose` y `anda_ar_lines`. Consume `image_topic` (por defecto `/camera/image_raw`) y `camera_info_topic` (por defecto `/camera/camera_info`), manteniendo solo el último fotograma pendiente para evitar colas frente a cámaras de 30 FPS. Es reutilizable directamente con otro flujo RGB (como la cámara RGB de VITURE) cambiando únicamente `image_topic` y `camera_info_topic`.

| Interfaz | Tipo | Contrato en Fase 2A |
| --- | --- | --- |
| `/anda/image_segmentation` | `sensor_msgs/msg/Image` | Imagen `rgb8` (`BEST_EFFORT`, profundidad 1) con superposición de color, leyenda y HUD. `mirror` voltea únicamente la imagen visual antes de dibujar leyenda y HUD. |
| `/anda/semantic_mask` | `sensor_msgs/msg/Image` | Máscara `mono8` (`BEST_EFFORT`, profundidad 1) en marco óptico sin espejo con IDs `0` (`unknown`/gris), `1` (`floor`/verde), `2` (`wall`/azul), `3` (`obstacle`/rojo) y `4` (`person`/amarillo). |
| `/anda/perception_metrics` | `std_msgs/msg/String` | JSON (`RELIABLE`, profundidad 1) con `model_path`, `input_width`, `input_height`, `inference_ms`, `preprocess_ms`, `postprocess_ms`, `total_ms`, `fps`, `dropped_frames`, `cpu_pct`, `rss_mb`, `confidence_threshold`, `mean_confidence`, `class_ratios`, `calibrated`, `undistort`, `mirror` y `stamp_sec`. |

## Interfaces implementadas en Fase 2C (`anda_ar_floor`)

`CameraInfo + /anda/camera_pose + /anda/tracking_valid + /anda/semantic_mask → FloorMapNode (PoseSyncBuffer + RayTable + MetricFloorGrid) → /anda/floor_map_image + /anda/floor_map + /anda/floor_points + /anda/floor_metrics`.

`anda_ar_floor` no depende de `anda_ar_pose` ni de OpenCV ArUco: consume `pose_topic`, `tracking_valid_topic`, `mask_topic`, `camera_info_topic`, `world_frame` y `ground_plane_z` parametrizables. Para migrar a VITURE Luma Ultra 6DoF basta remapear esos tópicos hacia la pose en mundo de las gafas y ajustar `ground_plane_z` (o el marco mundial con origen en el suelo).

| Interfaz | Tipo | Contrato en Fase 2C |
| --- | --- | --- |
| `/anda/floor_map_image` | `sensor_msgs/msg/Image` | Mapa local en vista superior (`rgb8`, `BEST_EFFORT`, profundidad 1) con cuadrícula métrica (`0,5 m` / `1,0 m`), barra de `1,0 m`, origen `world_frame`, trayectoria, posición/orientación de cámara, huella FOV, suelo confirmado, suelo del fotograma actual y zonas desconocidas. |
| `/anda/floor_map` | `nav_msgs/msg/OccupancyGrid` | Rejilla métrica anclada en `world_frame` (`RELIABLE`, `TRANSIENT_LOCAL`, `6,0 × 6,0 m`, resolución `0,05 m`, origen `(-3,0, -2,0)`): `-1` = desconocido (nunca suelo libre), `0` = suelo observado confirmado. |
| `/anda/floor_points` | `sensor_msgs/msg/PointCloud2` | Nube de puntos 3D `(x, y, z)` en `world_frame` del último fotograma sincronizado; se serializa solo si hay suscriptores. |
| `/anda/floor_metrics` | `std_msgs/msg/String` | JSON (`RELIABLE`, profundidad 1) con estado 6DoF, modo de sincronización (`exact`/`interpolated`/`nearest`/`rejected`), error y desfase temporal de la máscara, pose de cámara, área confirmada/actual, contadores y CPU/RAM. |
| `/anda/reset_floor_map` | `std_srvs/srv/Trigger` | Servicio para reiniciar la rejilla y trayectoria acumuladas sin reiniciar los nodos. |

### Contrato de sincronización y filtrado geométrico

- **Buffer temporal de poses (`PoseSyncBuffer`)**: almacena las últimas 120 poses válidas indexadas por `stamp_ns`. Cada máscara semántica (que conserva el sello exacto de la imagen capturada pese a ~120–160 ms de inferencia) se empareja prioritariamente por sello exacto (`exact`), por interpolación `SE(3)` (lineal + SLERP) solo si el hueco entre poses vecinas es `<= 50 ms` y la distancia al vecino `<= 20 ms`, o por vecino más cercano `<= 20 ms`. Si ArUco perdió ese fotograma o la máscara supera `max_mask_lag_ms` (`600 ms`), se descarta sin proyectar con pose obsoleta.
- **Protección frente a objetos elevados**: solo se proyecta la clase `floor` (`id=1`), tras erosión morfológica de borde (`floor_erode_px=4`) y recorte por altura mínima (`0,08 m`), ángulo mínimo bajo el horizonte (`6°`) y rango `0,15–3,5 m`. Las clases `wall`, `obstacle`, `person` y `unknown` nunca se proyectan sobre el plano del suelo.

## Interfaces implementadas en Fase 2D (`anda_ar_occupancy`)

`CameraInfo + /anda/camera_pose + /anda/tracking_valid + /anda/semantic_mask → OccupancyMapNode (PoseSyncBuffer + MonocularContact/Visibility + DynamicOccupancyGrid) → /anda/occupancy_map_image + /anda/occupancy_map + /anda/obstacle_points + /anda/occupancy_metrics`.

`anda_ar_occupancy` reutiliza `PoseSyncBuffer` y la tabla de rayos de `anda_ar_floor` sin depender de `anda_ar_pose`, `anda_ar_lines` ni del runtime ONNX de `anda_ar_perception`. Todos los tópicos de entrada (`pose_topic`, `tracking_valid_topic`, `mask_topic`, `camera_info_topic`), el marco `world_frame` y `ground_plane_z` son parametrizables para sustituir ArUco por VITURE Luma Ultra 6DoF, y `OccupancyObservation` incluye campos opcionales `depth_occupied_xyz` y `depth_free_xyz` para incorporar profundidad real sin rediseñar `DynamicOccupancyGrid`.

| Interfaz | Tipo | Contrato en Fase 2D |
| --- | --- | --- |
| `/anda/occupancy_map_image` | `sensor_msgs/msg/Image` | Vista superior (`rgb8`, `BEST_EFFORT`, `600 × 766`) con estados diferenciados (libre confirmado, libre frame actual, ocluido/incierto, contacto obstáculo/persona/pared, desconocido), HUD dinámico y leyenda en dos filas. |
| `/anda/occupancy_map` | `nav_msgs/msg/OccupancyGrid` | Rejilla métrica en `world_frame` (`RELIABLE`, `TRANSIENT_LOCAL`, `6,0 × 6,0 m`, `0,05 m/celda`): `-1` desconocido, `0` suelo libre, `50` ocluido/incierto, `90` contacto obstáculo, `95` contacto pared, `100` contacto persona. |
| `/anda/obstacle_points` | `sensor_msgs/msg/PointCloud2` | Nube 3D `(x, y, z, intensity)` en `world_frame` solo con los puntos de contacto en suelo (`intensity` = `2` pared, `3` obstáculo, `4` persona); serializada únicamente si hay suscriptores. |
| `/anda/occupancy_metrics` | `std_msgs/msg/String` | JSON (`RELIABLE`) con estado 6DoF, sincronización, conteo y área por estado, transiciones dinámicas (`floor_invalidated_total`, `floor_recovered_total`, `person_expired_total`), estadísticas de observación y CPU/RAM. |
| `/anda/reset_occupancy_map` | `std_srvs/srv/Trigger` | Servicio para reiniciar evidencia, contadores y trayectoria de la rejilla. |

### Tres mecanismos geométricos sin profundidad real

1. **Suelo libre observado**: proyección rayo-plano únicamente de clase `floor` (`erode_px=4`, `>= 6°` bajo el horizonte, `0,15–3,5 m`).
2. **Contactos en el suelo sin proyección de cuerpos elevados**: detección vectorizada del borde inferior de `wall`, `obstacle` y `person` cuando descansa sobre `floor` (puenteando hasta `contact_unknown_gap_px=10` de transición bilineal `unknown`, descartando objetos cortados en los bordes de imagen y desactivándose si el alabeo de cámara supera el umbral seguro), proyectando únicamente esa frontera de contacto con ángulo mínimo `8°` y rango `<= 3,0 m`.
3. **Invalidación y recuperación por visibilidad/oclusión**: reproyección inversa de celdas activas sobre la máscara actual (acotada al frustum normalizado para evitar plegamiento radial bajo distorsión). Si una celda antes libre cae bajo `person`/`obstacle`/`wall` o `unknown` persistente, pierde evidencia libre y pasa a `50` (ocluido) o contacto (`90/95/100`) tras confirmación temporal (`min_occlude_hits=2`); solo vuelve a `0` al observarse nuevamente suelo despejado (desde el mismo ángulo o desde otra vista). La caducidad temporal de personas (`person_ttl_s=6,0 s`) degrada a `50` o `-1`, nunca libera ciegamente a `0`.

## Interfaces implementadas en ANDA V0.1 (`anda_ar_system` + `anda_ar_algorithm`)

`/camera/image_raw + CameraInfo + /anda/camera_pose + /anda/tracking_valid + /anda/occupancy_map → AndaV01Node (OccupancyGridAdapter + MotorLineas + render_v01_augmented_frame) → /anda/image_augmented + /anda/lineas + /anda/plan_map_image + /anda/debug_view + /anda/v01_metrics`.

- `OccupancyGridAdapter` implementa `MapaEntorno` muestreando huellas rotadas sobre las subceldas de `0,05 m` con prioridad `OCUPADA (>=65) > DESCONOCIDA (-1, 50, fuera de mapa) > LIBRE (0)`.
- `anda_v01` mantiene `anda_ar_lines` intacto para la Fase 1E y publica las líneas dinámicas planificadas por `anda_ar_algorithm` con opacidad individual, desaparición inmediata ante pérdida de pose (`350 ms`) o caducidad de mapa (`1500 ms`), modo espejo visual (`mirror`) y mosaico de depuración 2×2 (`/anda/debug_view`). Consulta [ANDA_V01.md](ANDA_V01.md).

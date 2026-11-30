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

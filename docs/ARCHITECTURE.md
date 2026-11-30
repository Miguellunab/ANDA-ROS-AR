# Arquitectura

## Flujo implementado

`Webcam UVC → V4L2 → v4l2_camera → Image + CameraInfo → visor o consumidor ROS`.

| Interfaz | Tipo | Contrato de captura |
| --- | --- | --- |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | Imagen original de la cámara, codificada inicialmente como RGB de 8 bits por canal. |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | Mismo sello, frame y resolución que la imagen. Los parámetros intrínsecos se cargarán a partir de la calibración de esa cámara y modo. |

`camera_optical_frame` usa la convención óptica de ROS, con +X hacia la derecha de la imagen, +Y hacia abajo y +Z hacia delante. Los sellos se asignan con el reloj ROS en el controlador tras obtener la imagen. La edad medida en el suscriptor comienza en ese sello y no incluye exposición ni tiempo anterior a la entrega del fotograma al controlador. La imagen usa profundidad 1, historial `KEEP_LAST` y entrega `BEST_EFFORT`. El publicador de `CameraInfo` conserva la entrega `RELIABLE` del controlador.

El visor rqt y la herramienta de diagnóstico son suscriptores independientes. El diagnóstico mide pares coincidentes, FPS, huecos de recepción y edad del sello. Comprueba cambios en muestras del contenido sin guardar imágenes.

## Interfaces propuestas para las fases siguientes

| Interfaz | Responsabilidad prevista |
| --- | --- |
| `/anda/camera_pose` y `/tf` | Pose de la cámara óptica en el frame del mundo. |
| `/anda/tracking_valid` y `/anda/tracking_metrics` | Validez del seguimiento y métricas, incluido el error de reproyección. |
| `/anda/image_augmented` | Composición a partir de imagen, intrínsecos y pose correspondientes al mismo sello. |

La geometría del mundo se expresará en metros. Los cuaterniones ROS se publicarán en orden `x, y, z, w`. La pose publicada debería representar `T_mundo_cámara`. PnP devuelve `T_cámara_marcador`, por lo que, si el mundo coincide con el marcador, se debe invertir la transformación antes de publicar la pose. La proyección usa la transformación del mundo a la cámara. El diseño de ejes del frame del mundo y los umbrales quedan sujetos a revisión conjunta.

El anclaje consumirá una pose y su estado de validez. Esto permitirá sustituir ArUco por un proveedor VITURE con una transformación de referencia al mundo equivalente. La composición sobre vídeo de webcam y el renderizado óptico estéreo de las gafas requerirán salidas diferentes.

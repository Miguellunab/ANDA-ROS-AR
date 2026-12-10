# Proyección rápida con orientación inercial

Experimento sobre ANDA V0.2.3 (`ed7bce7`). El nodo visual sigue produciendo el
mapa y el plan con sus cadencias habituales. En modo `fast_pose:=true`, al
inicio de cada callback de imagen se puede publicar una segunda proyección de
las líneas del último plan válido. Usa la pose del instante de captura y la
última máscara que se pudo sincronizar exactamente. La publicación ocurre
antes del seguimiento y la planificación de ese fotograma.

## Arquitectura y límites

- **Pose de cabeza.** `PoseProvider.estimate(t_ns)` devuelve una pose de cámara
  sellada y un estado. `GyroPoseProvider` parte de la última corrección visual
  del tracker de suelo, transforma la velocidad angular de IMU a ejes ópticos
  e integra incrementos de cuaternión usando muestras disponibles hasta
  `t_ns`. Una corrección tardía sustituye al ancla anterior y se vuelven a
  aplicar los giros posteriores al sello de esa corrección. El término
  de sesgo es configurable al construir el proveedor.
- **Rumbo de marcha.** En modo experimental el planificador recibe un rumbo
  inicial +Y del suelo y después una estimación a partir de al menos 30 cm
  de desplazamiento visual durante una ventana de hasta 800 ms. Mantiene el
  rumbo previo si el desplazamiento es insuficiente. El giro del giroscopio
  solo interviene en la proyección. El movimiento de cámara es una
  aproximación al avance y puede incluir balanceo o el brazo de palanca de la
  cabeza. Un estimador corporal podrá sustituir a `TravelHeading`.
- **Anclajes.** Las líneas del plan conservan sus coordenadas métricas y se
  copian antes de reutilizarlas. `prepare_projection` consume pose, escena y
  cámara, con independencia del tracker, del mapa y de la inferencia
  semántica. Reproyecta el soporte de suelo observado, excluye puntos que
  quedaron detrás de la cámara semántica, erosiona el borde y usa el recorte
  existente del renderizador. Las zonas fuera del soporte observado se
  ocultan.
- **Vigencia.** El puente sostiene la última posición visual por un máximo de
  100 ms. Exige intervalos de giroscopio de hasta 25 ms y limita la rotación
  integrada a 30° por ancla. La máscara expira a los 350 ms, con comprobación
  tanto por sello de captura como por recepción. Una máscara más reciente que
  aún carece de pose sincronizada suspende el render hasta incorporarse. La
  pérdida visual observada invalida el ancla para los siguientes
  fotogramas. Recibir una corrección nueva permite reanudar tras la pérdida.
  La prueba de validez usa la información disponible al comienzo del callback,
  de modo que el resultado visual de ese mismo fotograma llega después.
- **Cadencia.** La IMU dispone de un grupo de callbacks separado. El overlay
  sigue la cámara y comparte el callback que ejecuta el tracker y el
  planificador, por lo que el trabajo pendiente de la imagen anterior puede
  retrasarlo. La telemetría mide desde la entrada al callback hasta que ROS
  publica, y el despliegue deberá medir aparte colas, entrega al visor y
  latencia de pantalla. Si cesa el flujo de imágenes, el cliente debe
  caducar el overlay por tiempo en vez de repetir el último frame.

`/anda/fast/image_augmented` publica el RGB compuesto como `bgr8` con el mismo
header que la captura. Cuando faltan pose o suelo válidos, publica únicamente
la imagen de cámara. `/anda/fast/metrics` da el sello, estado o motivo, edad
calculable de la máscara, cantidad de líneas visibles y tiempo de publicación.
`/anda/image_augmented` y `/anda/v02_metrics` sirven como ruta y telemetría
visual asociadas en la misma ejecución. El planificador comparte el rumbo
experimental cuando la opción está activada.

## Contratos de entrada

Se usa un sistema dextrógiro y transformaciones activas `T_parent_child`
que convierten coordenadas del hijo al padre. La pose interna es
`T_anda_ground_camera_optical_frame`. El mundo local de V0.2.3 tiene +X hacia
la derecha inicial, +Y hacia el avance inicial y +Z hacia arriba, con
suelo Z=0. El marco óptico ROS tiene +X a la derecha, +Y hacia abajo y +Z
hacia delante. Las posiciones están en metros, el giro en rad/s, la
aceleración en m/s² y los cuaterniones unitarios en orden XYZW.
[Convenciones de unidades y marcos de ROS](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst).

| Fuente | Contrato | Implementación |
| --- | --- | --- |
| Visual actual | Homografía del suelo normalizada y válida, sello de imagen, `camera_optical_frame` | `visual_pose` obtiene `T_world_camera` rígida y la usa como corrección. |
| IMU de Replay, Dataset Lab o sensor ROS 2 | `sensor_msgs/msg/Imu`, `header.frame_id` del sensor, sello de captura, `angular_velocity` en ejes de la IMU | El adaptador actual usa el giroscopio y atiende al indicador de dato ausente. Recibe por defecto `/anda/replay/imu`. |
| Orientación absoluta | `Imu.orientation` y covarianza con marco de referencia y alineación al suelo declarados por el adaptador | La interfaz admite una actitud con posición ausente. Su uso como corrección independiente requiere un adaptador de fusión que coordine vigencia y fuente de posición. |
| Pose 6DoF o fusión futura | Preferentemente `nav_msgs/msg/Odometry`, con padre en `header.frame_id`, hijo en `child_frame_id`, pose, covarianza y estado de seguimiento del adaptador | `PoseSample.at_child` compone la extrínseca completa. El adaptador alinea origen/escala con ANDA y entrega correcciones a `GyroPoseProvider` o implementa `PoseProvider` directamente. |
| Cámara y profundidad | `sensor_msgs/msg/Image` y `CameraInfo` por flujo, con calibración, marco óptico y sello de captura comunes. Para profundidad se usa `32FC1`, Z óptica en metros, con valores sin medida como NaN. | Replay Lab y Dataset Lab ya importan y reproducen estos flujos. La incorporación de profundidad al mapa queda en la ruta lenta. |

Los campos de covarianza permiten marcar una magnitud ausente con `-1` en
`[0]`. En `Imu`, el adaptador actual acepta covarianza desconocida en el giroscopio
porque el fixture tampoco la mide. Una integración física debe caracterizar
ruido, saturación y precisión temporal y decidir con esa evidencia cuándo
aceptar cada fuente. [Mensaje Imu de Jazzy](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/Imu.msg),
[Odometry de Jazzy](https://github.com/ros2/common_interfaces/blob/jazzy/nav_msgs/msg/Odometry.msg),
[REP 118 para profundidad](https://github.com/ros-infrastructure/rep/blob/master/rep-0118.rst).

Una pose `tracked` está observada en su sello. Una pose `predicted` lleva
sellos separados para la última posición y el último giro disponibles.
Una pose `lost` carece de solución aplicable e incluye el motivo. El
renderizador exige posición reciente en el mismo marco y descarta poses con
sello, marco o altura incompatibles. La corrección de deriva se basa en
observaciones visuales frecuentes. El acelerómetro queda disponible para
gravedad, detección de movimiento u otro estimador. Por sí sola, la
integración inercial de aceleraciones acumula deriva de posición. Las
correcciones visuales de este experimento sustituyen el ancla directamente,
por lo que sus saltos se pueden ver en la proyección.

## Conexión de IMU, Raspberry Pi y pantalla

1. **Tiempo.** Conserva el sello hardware del centro de exposición para RGB
   y el instante de medida para IMU, profundidad y pose. Pasa el reloj del
   dispositivo al reloj común de captura con offset y deriva medidos. Registra
   hora de recepción monotónica aparte para medir colas. Si el SDK solo
   expone el instante de sondeo, caracteriza esa incertidumbre antes de
   usarlo para alinear sensores. Reinicia los buffers ante saltos de reloj,
   cambio de calibración, relocalización con nuevo origen o reinicio de bag.
2. **Calibración.** Calibra cada lente y registra `T_camera_imu`,
   `T_camera_left_right` entre las cámaras ópticas de estéreo (de derecha
   a izquierda), y `T_camera_display_left/right` para la entrega a cada ojo.
   Guarda extrínsecas versionadas como TF estático y documenta origen y
   dirección de cada transformación. Comprueba con ejes y giros conocidos.
   El puente actual utiliza la rotación de `T_camera_imu` para la velocidad
   angular. La pose externa debe componer el brazo de palanca completo, y
   el movimiento generado por ese brazo se aproxima con la última posición
   visual en el puente de giro.
3. **Raspberry Pi.** Publica la webcam USB y la Pi Camera en tópicos
   distintos. Cada cámara conserva su `CameraInfo` y su marco óptico. Usa
   pares de exposición con tolerancia medida para rectificar y triangular.
   Registra el mapa de profundidad con la cámara principal, o entrega sus
   propios intrínsecos y la TF para que el mapa lo transforme. La ruta rápida
   reutiliza la imagen calibrada de cámara principal y el proveedor de IMU.
   El código usa Python, NumPy, OpenCV y mensajes estándar de Jazzy.
4. **VITURE Luma Ultra.** El SDK documenta una pose 6DoF de Carina en base
   OpenGL, con posición en metros y cuaternión WXYZ. El adaptador deberá
   reordenar a XYZW, cambiar de base en el padre y el hijo, calibrar la
   extrínseca óptica real, y alinear el origen local de VITURE con el
   suelo de ANDA. Trata errores o estados inestables como pérdida de
   confianza, y vincula cada recenter a un cambio de transformación o
   reinicio de mundo. Empieza con pose medida y predicción cero. Para un
   visor óptico se consultará la pose al instante previsto de presentación
   y se proyectará por ojo con su calibración. El vídeo compuesto de este
   experimento se proyecta al instante de captura.
   [Documentación de pose de Carina en el SDK de VITURE](https://www.viture.com/en-US/developer/glasses-sdk/glasses).

## Reproducción sin hardware

Con la imagen Jazzy habitual de ANDA y Podman:

```bash
./scripts/anda build
mkdir -p .replay-lab
./scripts/anda replay fast-pose --out .replay-lab/resultado-pose --bag .replay-lab/fast-pose
```

El comando también corre con ROS Jazzy nativo y el workspace cargado
mediante `./scripts/replay-lab fast-pose`. Omite `--bag` para generar solo
`resumen.json`, `fotogramas.csv` y `comparacion.png`. Usa un directorio de
salida nuevo en cada corrida. El bag opcional usa aproximadamente 42 MiB (320 × 240).

Para recorrer el nodo ROS real con ese bag en Jazzy nativo, ejecuta en dos
terminales del workspace y en el mismo dominio:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=91 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch anda_ar_v02 anda_v02_node.launch.py \
  fast_pose:=true auto_pitch_estimation:=false show_hud:=false
```

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=91 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
./scripts/replay-lab play .replay-lab/fast-pose \
  --imu-topic /anda/replay/imu --semantic-mask-topic /anda/semantic_mask
```

En Podman puedes ejecutar los mismos comandos dentro de un contenedor aislado
y entrar desde una segunda terminal con `podman exec -it anda-fast-pose-demo bash`.

```bash
podman run --rm -it --network=none --name anda-fast-pose-demo \
  --security-opt label=disable -v "$PWD:/workspace" \
  localhost/anda-ros-ar:jazzy-portability bash
```

Los mensajes del bag incluyen cámara, calibración, giroscopio sintético y
máscaras procedurales entregadas con 160 ms de retardo. El nodo ejecuta el
tracker visual existente sobre el RGB. El bag carece de tópico de pose de
referencia. Para observar imágenes en un entorno con GUI, selecciona
`/anda/fast/image_augmented` en `rqt_image_view`.

### Datos de Dataset Lab

Para evaluar una secuencia importada con IMU real, arranca
`anda_v02.launch.py start_camera:=false gui:=false fast_pose:=true`, con un
modelo de segmentación disponible, y reproduce el bag con
`--imu-topic /anda/replay/imu`. Configura `fast_imu_frame` y
`fast_imu_to_camera_xyzw` con la extrínseca calibrada. El parámetro de
cuaternión recibe una lista JSON entre comillas. `fast_camera_frame` debe
coincidir con los headers de cámara y máscara. Algunas secuencias contienen
solo acelerómetro. El puente las reconoce como ausencia de giro y espera
datos válidos.

Las poses importadas por Dataset Lab sirven como referencia de evaluación.
Consérvalas en el flujo de referencia para comparar contra la geometría
real. Si se alimentan al proveedor en otra investigación, informa los
resultados como control con pose externa. Las referencias del dataset quedan
fuera del estimador monocular de esta rama.
[Guía de Dataset Lab](DATASET_LAB.md).

## Resultados del control sintético

| Medida | Control visual retenido | Puente con giroscopio |
| --- | ---: | ---: |
| RMSE angular | 3,896° | 0,093° |
| Retraso al cruzar 8° por primera vez | 33,3 ms | 0 ms |
| Error p95 del centro proyectado | 69,070 px | 1,563 px |
| Edad p95 de la última entrada de orientación | 66,7 ms | 3,3 ms |
| Fotogramas proyectados en el tramo con máscara de al menos 200 ms | 22 / 22 | 22 / 22 |
| Fotogramas visibles con pérdida visual conocida o máscara caducada | 0 | 0 |

La secuencia dura 5,6 s. El control y el puente reciben correcciones de pose
sintéticas a 15 Hz y con 30 ms de demora. El puente recibe, además, giros a
200 Hz. Los anclajes son fijos y la cámara gira alrededor de su centro
óptico. Con el giro interrumpido, la proyección rápida pierde cinco
fotogramas que el control visual todavía proyecta. Ambas rutas vuelven a
proyectar a los 2,867 s del fixture, tras la recuperación visual y semántica. El error angular y en
píxeles se miden por ruta sobre sus muestras disponibles. El retraso de
respuesta tiene la resolución de la cámara simulada (33,3 ms por frame).
Quedan por medir con hardware el desenfoque real, los desplazamientos y el
brazo de palanca, la vigencia ante obstáculos móviles, la deriva inercial,
la latencia hasta pantalla y el coste en Raspberry ARM64.

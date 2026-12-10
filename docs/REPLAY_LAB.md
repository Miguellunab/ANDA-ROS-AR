# ANDA Replay Lab

Replay Lab reproduce una grabación de cámara sobre el launch de ANDA V0.2.2 y
mide cada perfil en un proceso nuevo. Reutiliza los perfiles del launch, la
telemetría de los nodos y el cálculo de FPS y percentiles de
`scripts/benchmark.py`. Las únicas adiciones a los nodos son campos de
telemetría para el timestamp exacto, el tiempo de planificación y las cajas
de las líneas que quedaron visibles tras el recorte.

## Por qué rosbag2

El grabador nativo de Jazzy descubre los tópicos, negocia QoS y conserva los
mensajes, incluidos los timestamps de origen, el identificador del frame y la
calibración de cámara. Los bags siguen siendo compatibles con `ros2 bag info`
y `ros2 bag play`. Replay Lab usa `rosbag2_py` para esperar a los suscriptores,
reproducir con la cadencia de recepción del bag y medir con reloj monotónico
desde el envío de cada imagen. La capa Python también inicia los perfiles,
asocia la telemetría y exporta los resultados. Los complementos MCAP y
SQLite3 y OpenCV ya están disponibles en el entorno Jazzy del repositorio.
[Documentación de rosbag2 para Jazzy](https://raw.githubusercontent.com/ros2/rosbag2/jazzy/README.md).

## Generar y comparar sin cámara

Desde la raíz del worktree, con Podman y la imagen habitual de ANDA:

```bash
./scripts/anda build
./scripts/anda download-model
mkdir -p .replay-lab

./scripts/anda replay synthetic .replay-lab/fija --scene static
./scripts/anda replay synthetic .replay-lab/movimiento --scene motion

./scripts/anda replay compare .replay-lab/fija --out .replay-lab/resultados-fija
./scripts/anda replay compare .replay-lab/movimiento --out .replay-lab/resultados-movimiento --video
```

Con ROS 2 Jazzy nativo, carga `/opt/ros/jazzy/setup.bash` y
`install/local_setup.bash`, y usa `./scripts/replay-lab` en lugar de
`./scripts/anda replay`. Cada fixture genera 72 imágenes RGB de 640 × 480 a
12 FPS por defecto. `static` repite la misma vista de un suelo con textura.
`motion` aplica oscilación y un tramo de oclusión completa. Los fixtures
son procedurales y usan una semilla fija. Puedes cambiar su duración o
cadencia con `--seconds` y `--fps`.

El primer perfil del comando que complete la corrida es la referencia del
informe. `--profiles` permite seleccionar o reordenar `pc`, `pi4` y
`quality`. Todos reciben la misma cadencia de entrada. El parámetro de FPS
de la cámara de cada perfil solo interviene al usar la cámara física.
El runner pasa `start_camera:=false` y `gui:=false`, y usa el dominio ROS
83 en localhost. Usa `--domain` para elegir otro dominio libre. Cada
comparación requiere un directorio de salida nuevo.

Para evaluar una configuración, aplica uno o más parámetros con
`--launch-arg` y reúne los resultados del mismo bag. También puedes reunir
resultados de versiones distintas ejecutando Replay Lab con cada
workspace compilado y cargado por separado. Conserva los directorios de
cada ejecución y usa nombres distintos para ellos. El analizador admite
la telemetría V0.2.2 original, con asociación a resolución de microsegundos.
Las métricas añadidas aparecen vacías cuando el nodo de origen carece de ellas.

```bash
./scripts/anda replay compare .replay-lab/fija --out .replay-lab/percepcion-5fps \
  --profiles pc --launch-arg perception_target_fps:=5.0

./scripts/anda replay report .replay-lab/resultados-fija .replay-lab/percepcion-5fps \
  --out .replay-lab/comparativa-configuraciones
```

## Grabar y reproducir manualmente

En un entorno Jazzy nativo, con una fuente de cámara calibrada en el
mismo dominio ROS:

```bash
./scripts/replay-lab record .replay-lab/captura
# Pulsa Ctrl+C para finalizar el bag.
ros2 bag info .replay-lab/captura
```

Si la fuente corre con `./scripts/anda camera`, graba dentro de ese mismo
contenedor. La cámara monta el workspace en modo de solo lectura, así que
escribe en `/tmp` y copia el bag antes de detener el contenedor.

```bash
podman exec -it "${ANDA_CONTAINER:-anda-ros-ar}" bash -ec \
  'source /opt/ros/jazzy/setup.bash && exec /workspace/scripts/replay-lab record /tmp/captura'
podman cp "${ANDA_CONTAINER:-anda-ros-ar}:/tmp/captura" .replay-lab/
```

Para reproducción manual, ejecuta estos comandos en dos terminales del
mismo entorno ROS, con el modelo disponible. `play` espera a que haya
suscriptores de imagen y calibración.

```bash
ros2 launch anda_ar_v02 anda_v02.launch.py start_camera:=false gui:=false \
  model_path:="$PWD/models/segformer-b0-ade20k-int8.onnx"

./scripts/replay-lab play .replay-lab/captura
```

Usa `--image-topic` y `--info-topic` en `record`, `play` y `compare`
si los nombres en el bag difieren de `/camera/image_raw` y
`/camera/camera_info`. El reproductor publica en los tópicos esperados por
ANDA. Un bag utilizable contiene imágenes y al menos un `CameraInfo` con
intrínsecos válidos. El valor por defecto de `--rate` es 1.0. Las
comparaciones agrupadas deben compartir bag, selección de tópicos y
velocidad.

## Resultados y lectura

- `summary.csv` tiene una fila por ejecución y los deltas frente a la
  referencia para las métricas del informe.
- `report.md` pone lado a lado rendimiento y comportamiento de las líneas.
- `results.json` guarda los hashes del bag y del modelo, la plataforma,
  el commit y los cambios versionados cuando están disponibles, el prefijo
  ROS cargado y el comando de cada perfil.
- Cada perfil deja `frames.csv` con una fila por imagen enviada y la
  telemetría asociada, más `launch.log`. Con `--video` guarda también
  `augmented.avi` en MJPEG. La cadencia del AVI es constante y se puede fijar
  con `--video-fps`. El CSV mantiene los tiempos y las ausencias de salida.

**Mediciones directas.** Incluyen FPS observados, proporción de imágenes sin
salida asociada, recuentos de líneas publicadas y tiempos p95 de inferencia,
seguimiento, llamada al planificador y renderizado. La latencia mide desde
la publicación ROS de la imagen hasta la recepción del resultado por el
observador, incluida la comunicación y la espera por procesamiento.
Las pérdidas de cámara anteriores a la grabación quedan fuera de esa medida.
Un timestamp cero, repetido o ambiguo impide la asociación y queda reflejado
en la cobertura. El CSV permite distinguir arranque, seguimiento, espera de
percepción y pérdida de máscara.

**Indicadores indirectos.** El porcentaje en estado `LOST` indica pérdida
detectada por el tracker. La disponibilidad de líneas, los cambios de
conteo, la aparición o desaparición y el desplazamiento de las cajas
proyectadas ayudan a localizar cambios de comportamiento. Se comparan pares
de imágenes de entrada consecutivas con telemetría disponible. El
desplazamiento usa el mayor cambio entre centros de cajas ordenadas por
posición, con conteo igual y positivo. Sirve para estudiar temblor en tomas
fijas. En movimiento incluye el desplazamiento de cámara, los cambios de
orden y el recorte semántico. La confianza, las proporciones semánticas y
el error de reproyección interno también son indicadores. Para medir
precisión real hacen falta máscaras anotadas, correspondencias de líneas
o una trayectoria de referencia.

La ejecución asíncrona y el QoS best-effort de los nodos permiten que se
descarten imágenes, que se procesen subconjuntos distintos y que varíen
los resultados entre repeticiones. Mantén constantes el host, el bag,
el ritmo y los parámetros de observación al comparar. La codificación de
vídeo consume CPU en el observador y puede afectar la medición. Los AVI
sirven para inspección y los bags RGB sin compresión requieren espacio
proporcional a la duración.

## Fixture de orientación rápida

`fast-pose` exporta un control de orientación y, opcionalmente, un bag de
cámara, giroscopio y máscaras retrasadas. En `play`, añade
`--imu-topic /anda/replay/imu --semantic-mask-topic /anda/semantic_mask` para
reproducir las entradas del fixture. [Comandos y resultados del experimento](FAST_POSE_PROVIDER.md).

## Contrato para VITURE

Un adaptador posterior podrá publicar los cuatro flujos estándar y el
grabador guardará sus mensajes juntos. Usa `--pose-topic` y `--imu-topic`
en la captura y la reproducción para dar de alta los flujos opcionales.

| Flujo | Tipo de mensaje | Tópico al reproducir |
| --- | --- | --- |
| RGB | `sensor_msgs/msg/Image` | `/camera/image_raw` |
| Intrínsecos RGB | `sensor_msgs/msg/CameraInfo` | `/camera/camera_info` |
| Pose | `geometry_msgs/msg/PoseStamped` | `/anda/replay/pose` |
| IMU | `sensor_msgs/msg/Imu` | `/anda/replay/imu` |

El adaptador deberá documentar la base de tiempo compartida, las
convenciones de ejes y unidades y las extrínsecas entre cámara e IMU. La
reproducción conserva los headers y el orden de recepción. V0.2.2 sigue
procesando cámara y calibración. La sincronización de relojes del
dispositivo, el SDK y la fusión de pose e IMU quedan para esa integración.

## Datos externos

Dataset Lab añade importación de vídeo y secuencias indexadas,
`--depth-topic` para profundidad opcional y métricas de referencia
con `compare --reference-geometry` y `evaluate`.
Consulta la [guía de Dataset Lab](DATASET_LAB.md).

## Verificación inicial

- Compilación con `colcon build --symlink-install` en el contenedor Jazzy de
  ANDA. Aprobadas las 55 pruebas de origen y 2 pruebas de Replay Lab.
- Grabación y reproducción sin hardware. Un fixture en SQLite3 se
  reprodujo y regrabó en MCAP. Se comprobaron los datos y headers de 24
  imágenes y 24 mensajes `CameraInfo`.
- Corridas completas de los tres perfiles sobre las dos secuencias,
  exportación de CSV y Markdown, decodificación de los AVI y combinación
  con una corrida adicional de `pc` a 5 Hz de percepción.
- Comparación del perfil `pc` del commit original `3ef3cb1` con el lab a
  partir del mismo bag, recuperando los timestamps de la telemetría antigua.
  Verificación del remapeo de los cuatro flujos VITURE con mensajes sintéticos.
- En una corrida con vídeo sobre la toma fija, `pi4` produjo 9,27 FPS y
  3,10 líneas visibles de media frente a 8,52 FPS y 3,41 líneas en `pc`.
  `quality` produjo 8,40 FPS y cero líneas visibles. En la toma con
  oclusión aparecieron eventos `LOST`. Son observaciones de los fixtures
  en el host de desarrollo. El perfil `pi4` se ejecutó en ese mismo host.

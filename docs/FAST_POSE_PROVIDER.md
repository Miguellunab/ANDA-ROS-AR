# Orientación rápida experimental en ANDA V0.2.4

`fast_pose` está desactivado por defecto. Al activarlo, una segunda salida vuelve a proyectar las líneas métricas del último plan visual válido al sello de captura de la imagen actual. La salida de V0.2.4 sigue disponible en `/anda/image_augmented`. El planificador conserva su estimación visual de marcha, guía cercana, separación e histéresis de corredor.

La integración adapta el proveedor de `research/fast-pose-provider` (`6782555`) sobre la base V0.2.4 (`007148c`).

## Flujo y contratos

- **Orientación de cabeza.** `GyroPoseProvider` integra velocidades angulares disponibles hasta el sello de la imagen. Usa el marco óptico, una extrínseca IMU → cámara y una corrección rígida obtenida del tracker de suelo anterior. Mantiene la última posición visual. Acepta sellos positivos, giro finito y orden creciente en el marco IMU configurado. Atiende al indicador de giro ausente de `sensor_msgs/Imu`.
- **Dirección de marcha.** V0.2.4 estima marcha a partir de su desplazamiento visual y mirada con su propia histéresis. El proveedor de giro no alimenta el planificador.
- **Anclaje espacial.** La escena rápida guarda una copia de las líneas en el mundo local del suelo, con +Z arriba y Z=0. La cámara y su máscara comparten marco óptico, dimensiones y reloj de captura. La ruta rápida exige una homografía histórica con el sello exacto de la máscara. La ruta visual puede emplear sus emparejamientos tolerantes. Las líneas se recortan al suelo observado reproyectado. Cuando se recibe una máscara más reciente pendiente de sincronizar, se publica la vista sin líneas.
- **Vigencia.** Predicción y posición visual de hasta 100 ms. Se admiten huecos de giro de hasta 25 ms y rotación integrada de hasta 30° por ancla. La máscara caduca a los 350 ms por captura o recepción. Se comprueba por separado la antigüedad local de la corrección visual. La pérdida visual invalida la proyección para la imagen siguiente. Un cambio de calibración o un retroceso del sello de cámara reinicia la historia en modo experimental.
- **Cadencia.** La IMU tiene su propio grupo de callbacks. La salida rápida se publica al principio del callback de cámara, antes del tracker y planificador del mismo fotograma. Reutiliza máscaras entre inferencias, pero el trabajo de la cámara anterior y la entrega DDS pueden demorarla. Sin una nueva imagen no hay nueva proyección, y el cliente debe caducar la última salida. La cámara necesita entregar la siguiente imagen dentro de la ventana de pose de 100 ms, aunque la inferencia corra a otra cadencia. Con inferencias lentas, retrasos mayores o imágenes descartadas por carga, puede faltar una máscara suficientemente reciente con pose exacta. El perfil Pi puede entrar en ese caso a 3 Hz si el retraso de inferencia deja un hueco entre máscaras útiles.

La salida `/anda/fast/image_augmented` es `bgr8` y conserva el header de captura. `/anda/fast/metrics` informa el sello, estado o motivo de ocultación, número de líneas visibles y tiempo desde la entrada al callback de imagen hasta publicar. Ese tiempo excluye la cola previa, el transporte al visor y la presentación en pantalla.

## Activación y reproducción

Desde la raíz del worktree, en Fedora con la imagen habitual de ANDA y Podman:

```bash
./scripts/anda build
mkdir -p .replay-lab
./scripts/anda replay fast-pose --out .replay-lab/resultado-pose --bag .replay-lab/fast-pose
```

El fixture genera `resumen.json`, `fotogramas.csv` y `comparacion.png`. Los sellos, el giro y el suelo son sintéticos. El análisis independiente usa correcciones conocidas a 15 Hz con 30 ms de demora y giros a 200 Hz. El bag opcional de 320 × 240 (~42 MiB) permite ejecutar además el tracker de producción sobre RGB sintético, con máscaras entregadas 160 ms después de su captura.

Con ROS 2 Jazzy nativo, o en dos terminales en el mismo contenedor de pruebas, carga el workspace en ambas. Inicia solo el nodo de líneas:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=95 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch anda_ar_v02 anda_v02_node.launch.py \
  fast_pose:=true auto_pitch_estimation:=false show_hud:=false
```

En la segunda terminal:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=95 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
./scripts/replay-lab play .replay-lab/fast-pose --rate 0.65 \
  --imu-topic /anda/replay/imu --semantic-mask-topic /anda/semantic_mask
```

Selecciona `/anda/fast/image_augmented` en `rqt_image_view` o consulta `ros2 topic echo /anda/fast/metrics`. El launch completo admite también `start_camera:=false gui:=false fast_pose:=true` para usar percepción real con una fuente grabada o externa. Los parámetros de inicio `fast_camera_frame`, `fast_imu_frame`, `fast_imu_topic` y `fast_imu_to_camera_xyzw` seleccionan marcos, tópico y extrínseca. El cuaternión unitario viene como cadena JSON en orden XYZW y transforma componentes de IMU a cámara. Los valores iniciales del tópico de replay y de la extrínseca identidad corresponden al fixture.

## Preparación para sensores físicos

`PoseProvider.estimate(t_ns)` expresa una pose de cámara en el mundo, su estado y los sellos de posición y giro. `PoseSample.at_child` compone una extrínseca rígida completa, incluido el brazo de palanca. Un adaptador VITURE puede implementar el contrato y entregar pose 6DoF a `prepare_projection`. Su integración ROS debe aportar alineación con el suelo ANDA, comunicar pérdida de seguimiento y reiniciar la escena ante cambios de origen. El puente actual solo usa velocidad angular y sostiene la posición visual durante la predicción.

Antes de usar VITURE y Raspberry Pi hay que medir la alineación entre relojes, las extrínsecas cámara–IMU–visor, el sesgo y los huecos reales del giroscopio, la estabilidad del origen 6DoF y la latencia de presentación. La salida actual es vídeo compuesto al instante de captura. El visor óptico requiere proyección por ojo al instante previsto de presentación. El coste y la cadencia efectiva en ARM64 quedan pendientes de medición.

## Verificación

### Orientación sintética

El control conserva la última orientación visual sintética disponible. Ambos recorridos usan los mismos anclajes y la misma referencia de suelo.

| Medida | Control visual | Puente de giro |
| --- | ---: | ---: |
| RMSE angular | 3,896° | 0,093° |
| Error p95 del centro proyectado | 69,070 px | 1,563 px |
| Fotogramas proyectados en el tramo con máscara de al menos 200 ms | 22/22 | 22/22 |
| Fotogramas proyectados durante pérdida visual conocida o con máscara caducada | 0 | 0 |

El puente ocultó cinco fotogramas por falta de giro reciente. La reproducción ordenada de mensajes del bag sobre los callbacks del nodo, incluido el tracker visual real, produjo 96 fotogramas con líneas de 168. La máscara más antigua usada para dibujar tenía 333,3 ms. Esta prueba de callbacks ejecutó el worker de percepción y los cálculos de producción con el reloj del bag.

### Regresión visual con el vídeo de referencia

Con `fast_pose:=false` se compararon los callbacks de `007148c` y de la integración con los mismos 407 fotogramas RGB (muestreo a 8 Hz, PTS de FFprobe), 136 máscaras de SegFormer-B0 INT8 y el mismo reloj de reproducción. Coincidieron los 407/407 hashes de los píxeles aumentados y todos los estados del nodo. Ambas versiones estuvieron activas en 44 fotogramas y perdieron el seguimiento en 240. Los fallos de cizalla, flujo insuficiente y alabeo fuera de rango aparecieron en ambas. Se usaron intrínsecos aproximados y el vídeo aporta solo RGB para este ensayo.

Compilaron los nueve paquetes en Jazzy. Pasaron 93 pruebas y se omitió la prueba opcional de los modelos externos de AI Lab.

### Transporte ROS 2

En el ensayo con el launch real y DDS bajo carga compartida, el replay completo a ×0,65 entregó 18 imágenes y 18 métricas rápidas de 168 entradas, con headers y codificación correctos. En esa corrida no se dibujaron líneas rápidas. La disponibilidad de escenas, la vigencia del ancla, la coincidencia exacta de máscara y los huecos de giro explican las ocultaciones observadas por el nodo. La cadencia de la ruta rápida a través de DDS queda pendiente de validar en condiciones representativas.

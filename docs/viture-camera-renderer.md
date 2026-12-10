# Cámara frontal y visor VITURE Luma Ultra

La integración parte de ANDA V0.2.7 (`ab479fe`), la versión de desarrollo
más reciente presente en el equipo. V0.2.6 es la última rama de versión
publicada antes de este cambio. La rama de hardware Pi 4 se consultó para respetar
su flujo de calibración y empaquetado. Los componentes VITURE se trasladaron
desde el prototipo de `Simulacion-ANDA` (`0f1a73b`) al repositorio activo.

## Prueba en Fedora KDE

| Comprobación | Resultado del 8 de diciembre de 2026 |
| --- | --- |
| UVC frontal | Con la conexión inicial por HDMI sólo aparecía la webcam interna `13d3:56dd`, que quedó cerrada. Durante las pruebas también se enumeró `0c45:636b` a 480 Mb/s como `/dev/video2`, alias persistente `/dev/v4l/by-id/usb-Sonix_Technology_Co.__Ltd._USB_2.0_Camera_SN0001-video-index0`. El nodo `/dev/video3` es de metadatos. |
| Formatos y controles | MJPEG de 1920×1080 a 160×120, con 5, 10, 15, 20, 25 y 30 FPS anunciados. YUYV anuncia 1920×1080 a 5 FPS y 640×360 o 640×480 hasta 25 FPS. V4L2 enumeró exposición automática/manual, frecuencia de luz, ganancia, brillo, contraste, saturación, tono, gamma, nitidez, compensación de contraluz y balance de blancos. Durante una reenumeración el kernel deshabilitó saturación por error de protocolo. |
| Captura física inicial | GStreamer falló al arrancar MJPEG 1920×1080/30 y al leer 640×360/15. V4L2 directo negoció 1080p/30 y entregó un búfer marcado con error y sello `ts-monotonic, ts-src-soe`, antes de fallar en `VIDIOC_DQBUF`. Se observaron errores USB `-71` y reinicios del hub compartido. Sin flujo estable quedan pendientes FPS reales, latencia, visor RGB físico y calibración. |
| EDID | `HDMI-A-1`, producto `VITURE`. DTD de 1920×1200 a 60, 90 y ~120 Hz, y 1920×1080 a 60 y 90 Hz. El EDID también contiene 1920×1080 a 120 Hz secuencial L/R. Esa entrada no es SBS y KDE no la ofreció como modo seleccionable. |
| KDE y Wayland | Modo 2D activo 1920×1200 a ~120 Hz. Se pasó temporalmente de duplicado a extendido, GTK confirmó pantalla completa exclusiva en `HDMI-A-1` con fondo negro y se restauró el duplicado. Con duplicado, XWayland sólo enumeró `eDP-1`. Una sesión X11 nativa sigue sin ensayar. |
| Prueba visual 2D | El usuario confirmó que vio correctamente las líneas verdes en las gafas. |
| Estéreo y óptica | El modo actual no anunció 3840×1080 ni 3840×1200. No se cambió el modo físico. Quedan pendientes la prueba SBS, la calibración física y el registro espacial real. |

Se consultaron el [SDK VITURE](https://www.viture.com/developer/glasses-sdk/glasses),
la [guía de la serie Luma](https://www.viture.com/en-US/academy/xr-glasses/luma-series),
las [especificaciones del adaptador HDMI de VITURE](https://www.viture.com/product/viture-luma-ultra-hdmi-cable-pack)
y los ejemplos de [Viture AR Playground](https://github.com/brianhasquestions/Viture_AR_Playground).
La documentación del adaptador oficial indica USB-A de alimentación. Para
enumerar la cámara se necesita una conexión que lleve datos USB al host, por
ejemplo el cable de las gafas a un puerto USB-C con datos y DP Alt Mode para
tener vídeo y datos a la vez. Coordina cualquier reconexión física con Antigravity. Si durante la captura aparecen errores de UVC y reinicios del hub en `journalctl -k`, prueba un enlace USB de datos directo cuando se pueda interrumpir la sesión física. Un fallo de asignación de GStreamer también puede ser el síntoma de un fallo de arranque de la UVC, como ocurrió aquí.

### Repetición con las gafas conectadas continuamente

En el segundo ensayo, las gafas permanecieron conectadas. GStreamer arrancó
la prueba MJPEG 1920×1080/30 y falló con `poll ... Invalid argument`. El
registro del kernel muestra que el hub USB compartido se reinició al arrancar
la prueba y las interfaces se reenumeraron. Con V4L2 directo, 640×360 YUYV a
15 FPS produjo 40 búferes consecutivos incompletos, de unos 176–200 kB frente
a 460 800 B esperados, marcados `V4L2_BUF_FLAG_ERROR`. Los timestamps
monotónicos de inicio de exposición distaban unos 64–68 ms. Eso acredita
cadencia de búferes dañados, sin establecer la frecuencia útil de vídeo.
`VIDIOC_DQBUF` volvió a fallar y el hub se reinició también en este modo.

GStreamer y V4L2 fallaron antes de la etapa semántica. La causa específica
del fallo de transporte permanece abierta. Se suspendió el streaming sobre
esta conexión para evitar más reinicios en el bus compartido con AGY. Se
mantuvieron los controladores y la configuración USB del sistema.

### Verificación de la migración

Se compilaron los cuatro paquetes requeridos por ANDA V0.2 con Jazzy. Pasaron
32 pruebas de líneas y V0.2 y cinco pruebas de los componentes VITURE.
Con mensajes sintéticos se comprobó la publicación ROS de RGB8 640×360 con
`Image` y `CameraInfo` sincronizados, y el puente recibió geometría y TF
independientes en `marker_0`.

## UVC frontal

Los comandos se ejecutan desde la raíz. Fedora necesita Python 3, PyGObject,
GTK 4, Pycairo con integración GI, GStreamer con los plugins base y good,
`v4l2-ctl` y `udevadm`. La ruta normal usa `uvcvideo` y permisos de la sesión
activa sobre `/dev/video*`.

```bash
lsusb -d 0c45:636b
python3 tools/viture/camera.py probe
python3 tools/viture/camera.py stats --size 1280x720 --fps 20 --process-width 640 --seconds 120
python3 tools/viture/camera.py preview --size 1280x720 --fps 20 --process-width 640
```

`probe` enumera nodos de captura cuyo VID/PID coincide, su alias, formatos,
intervalos de cuadro y controles V4L2. Puedes fijar `--device /dev/v4l/by-id/…`
o un alias `by-path` cuando no hay serial. Si existen varios candidatos, indica
el alias explícitamente. El puerto físico forma parte de la identidad de
`by-path`. El visor de cámara usa el panel interno en Wayland. Pon el escritorio
en modo extendido antes de abrirlo si quieres que quede sólo en ese panel.

El perfil inicial para ANDA es **MJPEG 1280×720 a 20 FPS, RGB 640×360 para
procesamiento**. Está anunciado por el equipo y mantiene 16:9 con escala 2:1.
Deja margen para una inferencia de menor frecuencia. Es una recomendación
provisional de software, pendiente de validación física continua. Usa
1920×1080 a 30 FPS para comparar calidad o cuando haga falta resolución nativa.
Ajusta `--size` y `--fps` según `probe`. Sin `--process-width`, el proveedor entrega
JPEG nativo. Con ancho 960 o 640 entrega RGB de 960×540 o 640×360 respectivamente,
con `stride`. Media y aplicaciones semánticas pueden leer el `Capture.read()` de
`camera.py` de forma independiente a la cadencia de inferencia. Mantén un único
consumidor del proveedor. Conserva el último resultado semántico por separado y
deja que la inferencia lenta tome la muestra más reciente. La cola previa al
decodificador y el buzón GStreamer admiten un fotograma cada uno y descartan
los más antiguos. Se descartan las muestras marcadas como corruptas. El
driver mantiene sus propios buffers V4L2. `stats` incluye el intervalo máximo
entre entregas y detecta PTS que dejan de crecer.

Cada fotograma incluye el PTS de GStreamer, la hora monotónica de entrega y la
edad estimada en el reloj de la tubería. Esta edad mide PTS a aplicación y
puede incorporar la traducción o el reemplazo de timestamps que hace GStreamer.
Para medir cristal a cristal usa un estímulo visible con referencia temporal
externa, por ejemplo un LED y una cámara de alta velocidad que registre tanto
el estímulo como la pantalla. Registra cuántos fotogramas entrega realmente
cada modo con `stats`.

### Comparación de procesamiento en el portátil

Las dos mediciones de 12 s usaron el mismo patrón sintético, que el propio
proceso codificó a MJPEG antes de decodificarlo y entregar RGB 640×360. El CPU
incluye ese codificador de ensayo y 100 % equivale a un núcleo lógico.

| Entrada sintética | FPS entregados | CPU del proceso | RSS máx. | Edad PTS p95 | Pausa máx. |
| --- | ---: | ---: | ---: | ---: | ---: |
| 1280×720 a 20 FPS | 20.07 | 37 % | 46 MiB | 28.4 ms | 81.3 ms |
| 1920×1080 a 30 FPS | 30.02 | 97 % | 52 MiB | 132.1 ms | 111.3 ms |

En un ensayo sintético separado de 60 s, 1080p a 30 FPS entregó 1803
fotogramas, con PTS crecientes y una pausa máxima de 112.4 ms. Estas cifras
caracterizan el software en el equipo; la latencia del sensor y la
estabilidad del bus USB se miden con la cámara conectada a un enlace estable.

### Alimentar ANDA-ROS-AR

Ejecuta el proveedor en un entorno Jazzy del mismo host con PyGObject,
GStreamer y PyYAML. En Ubuntu 24.04 los paquetes de esa ruta son
`python3-gi`, `python3-yaml`, `gir1.2-gstreamer-1.0`,
`gir1.2-gst-plugins-base-1.0`, `gstreamer1.0-plugins-base` y
`gstreamer1.0-plugins-good`. Un Distrobox debe poder consultar udev y ver
el alias de captura. Usa el mismo dominio ROS en proveedor y percepción.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=43
python3 tools/viture/rgb_ros.py --calibration /ruta/intrinsecos-viture-720p/camera.yaml
```

En otra terminal Jazzy con el mismo entorno y un modelo ANDA disponible:

```bash
ros2 launch anda_ar_v02 anda_v02.launch.py start_camera:=false gui:=false
```

El proveedor publica `/camera/image_raw` (RGB8) y `/camera/camera_info` con
el mismo sello ROS derivado del PTS y el marco `viture_rgb_optical_frame`.
Usa QoS de mejor esfuerzo y profundidad 1. Los intrínsecos se ajustan al
tamaño de salida y se conserva la distorsión. Sin calibración explícita,
`K[0]=0` permite identificar imágenes sin calibrar. `--namespace` permite
probar en un tópico aislado. El launcher habitual de Podman utiliza
`--network=none`; para comunicar con un proveedor o visor externo, ejecuta
los nodos en el entorno Jazzy con red de host y el mismo dominio.

### Intrínsecos de la cámara frontal

Usa un patrón rígido de ajedrez con esquinas internas y lado medido. Captura
15–20 posiciones con inclinaciones, distancias y cobertura de las esquinas de
imagen. Guarda las muestras fuera del repositorio. Cada `snapshot` guarda una
vista nativa tras 5 s de ajuste y escribe el manifiesto `capture.json` de ANDA.

```bash
mkdir -p "$HOME/anda-local/viture-rgb"
python3 tools/viture/camera.py snapshot --out "$HOME/anda-local/viture-rgb/vista-01"
# Repetir con vista-02, vista-03, etc. en poses diferentes.
# Ejecutar en un entorno con NumPy y OpenCV.
python3 "$HOME/Documentos/anda-pi4-hardware/scripts/pi4/calibrate.py" mono \
  --side usb --board 9x6 --square-m 0.025 \
  --out "$HOME/anda-local/viture-intrinsics" "$HOME/anda-local/viture-rgb"/vista-*
```

Ajusta `9x6` y `0.025` a tu patrón. Se reutiliza el calibrador local
[`calibrate.py` de ANDA Pi 4](https://github.com/Miguellunab/ANDA-ROS-AR/blob/447cb3f/scripts/pi4/calibrate.py),
que genera `intrinsics.json`, RMS por vista y `camera.yaml` para ROS. Comprueba
reproyección en vistas reservadas, registra el enfoque y recalibra al cambiar
el modo del sensor. Para redimensionado puro, transforma los intrínsecos con
`K' = diag(sx, sy, 1) K` y conserva la distorsión. Esto calibra la cámara
frontal concreta y sus píxeles.

## Visor óptico

```bash
kscreen-doctor -o
python3 tools/viture/render.py --list
python3 tools/viture/render.py --output HDMI-A-1 --pattern lines
```

KDE debe exponer las gafas como salida extendida. El programa no cambia modos ni
ajustes de escritorio. `--window` permite probar en el escritorio. El visor
dibuja sólo geometría sobre negro y nunca lee el proveedor RGB. Empieza sentado.

| Control | Acción |
| --- | --- |
| `1`, `2`, `3`, `4` | Línea, varias líneas, cruz, cuadrícula |
| Flechas, `Shift` + flechas | Posición en pasos de 8 o 1 unidades lógicas |
| `+` / `-`, `[` / `]`, `C`, `R` | Escala, grosor, color, restablecer |
| Espacio, Esc | Negro inmediato, cerrar |
| `--blank`, `kill -USR1 PID` | Arrancar en negro u ocultar desde otra terminal |
| Enter sobre la cruz | Imprime UV normalizado del centro |

`--x`, `--y`, `--scale`, `--thickness` y `--color RRGGBB` fijan el estado
inicial. `--window --source synthetic --sbs` prueba dos proyecciones con
poses y óptica inventadas sólo para banco de pruebas. Para una prueba SBS
física, cambia el modo de las gafas cuando puedas comprobarlo y verifica que KDE
anuncia 3840×1080 o 3840×1200. En ese modo, ejecuta
`--output HDMI-A-1 --sbs --pattern cross --eye left` y repite con `--eye right`
para confirmar qué mitad ve cada ojo. El modo estático duplicado no proporciona
registro espacial.

### Óptica y superposición experimental

La resolución y el campo nominal de 52° de la ficha del fabricante no
determinan la proyección por ojo. La calibración de pantalla requiere la
posición de uso, el ajuste de las gafas y la correspondencia entre direcciones
físicas y píxeles de cada ojo. El SDK público consultado describe pose y vídeo,
pero no se identificó una calibración óptica por ojo utilizable directamente.

1. Fija la montura en una pose medible y registra la posición 3D de blancos
   respecto al origen 6DoF de las gafas. Para cada ojo, alinea la cruz con los
   blancos y pulsa Enter. Usa al menos ocho observaciones no coplanarias con
   varias distancias y cobertura del campo. En mono calibra un punto de vista
   de referencia. En SBS calibra cada mitad por separado.
2. Guarda observaciones fuera del repositorio. El JSON contiene `mono` o el
   par `left` y `right`. Para cada vista, `viewport_px` es
   `[ancho,alto]` de la vista física y `samples` contiene objetos
   `{"point_glasses_m":[x,y,z],"uv":[u,v]}`. El marco local es +X adelante,
   +Y izquierda, +Z arriba. UV tiene origen arriba a la izquierda.
3. Ejecuta `python3 tools/viture/optics.py observaciones.json --out perfil.json`
   con NumPy. El ajuste DLT produce `P_ojo` proyectiva 3×4, con la relación
   pinhole y la colocación relativa del ojo combinadas. En una factorización
   métrica, `P_ojo = K_ojo [R_ojo←gafas | t_ojo←gafas]`, con el cambio de ejes
   ópticos correspondiente. Mide el campo visible horizontal y vertical
   con blancos de posición angular conocida junto a los bordes. Evalúa el
   reproyecto con blancos reservados y a varias distancias. El RMS de ajuste
   sólo describe las muestras usadas. La óptica puede requerir un mapa de
   distorsión adicional antes de usar toda la superficie.

La transformación `T_rgb←gafas` se calibra aparte. Con los intrínsecos propios
de UVC, observa un tablero cuyas esquinas 3D estén medidas en el marco rígido
de las gafas y ajusta la pose con PnP. Usa la convención óptica de ROS (+X
derecha, +Y abajo, +Z adelante). Valida con otras poses del tablero.

## Contrato para Antigravity

El adaptador `tools/viture/ros_bridge.py` acepta `MarkerArray`, con
`LINE_LIST` en el marco de mundo seleccionado y pose local identidad.
`/anda/lineas` es el tópico por defecto y lo publica V0.1 con el marco
`marker_0`. Para vistas V0.2.7 queda por publicar la geometría 3D del
planificador en el marco acordado con AGY. La imagen aumentada de V0.2.7
es una proyección monocular y no sirve como entrada 3D al visor.
El modo estático funciona independientemente del puente.

La pose de presentación se toma de `marco_mundo → glasses_link` en TF.
La conversión Carina a ROS y la alineación con el marco de mundo pertenecen
al proveedor 6DoF. `T_mundo←gafas` es la pose en metros con cuaternión XYZW
unitario. El visor aplica su inversa, `T_gafas←mundo`, a los extremos antes
de proyectar cada ojo. Pose y referencias se actualizan por separado.
La proyección actual se limita a los segmentos y al recorte en pantalla.

Desde el host gráfico:

```bash
python3 tools/viture/render.py --output HDMI-A-1 --source live --optics /ruta/perfil.json
```

Desde Jazzy, en el mismo host (en contenedor necesita la red del host):

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ROS_DOMAIN_ID=40 python3 tools/viture/ros_bridge.py
```

Usa el dominio ROS activo. Para V0.1 añade `--world-frame marker_0` a ambos
comandos y alimenta TF con el mismo marco. Para un tópico propio añade
`--markers-topic /ruta` al puente. Para un perfil de dos ojos añade
`--sbs` al visor. El puente usa ROS con reloj de sistema y TF fechado. Borra escena y
pose al recibir `/anda/reinicio_seguimiento`. Si el proveedor pierde seguimiento
debe emitir el reinicio o dejar de publicar poses válidas. Aún se necesita
validar con Antigravity el eje, el origen rígido, la escala y el reloj que
entrega Carina a TF.

También se puede integrar directamente con UDP local `127.0.0.1:45455`.
Usa JSON UTF-8, un mensaje completo por datagrama, máximo 32 KiB:

```json
{"v":1,"frame":"odom","kind":"pose","epoch":1000000000,"stamp_ns":1001000000,"valid":true,"translation":[0,0,1.5],"quaternion_xyzw":[0,0,0,1]}
{"v":1,"frame":"odom","kind":"scene","epoch":1000000000,"stamp_ns":1001000000,"lines":[[[2,-0.5,0],[2,0.5,0],1,1300000000]]}
```

El campo `frame` debe coincidir con el `--world-frame` del visor. Todos los
tiempos son nanosegundos de `CLOCK_MONOTONIC` del mismo host. Los
números del ejemplo son ilustrativos. Usa una época nueva basada en ese reloj
al reiniciar o realinear, y fecha cada pose con su instante de adquisición.
`valid:false` oculta la escena hasta una pose válida. `scene` es una instantánea
de hasta 128 segmentos, cada uno `[A_xyz,B_xyz,alpha,expires_ns]`. Una pose
caduca a los 150 ms y la escena exige refresco dentro de 1 s. El grosor y color
son ajustes del visor y no dependen de ROS. El protocolo de UNO Q de
`feature/viture-unoq-native-preview` se revisó como referencia para época y
caducidad. Emplea otro puerto, otra codificación y una arquitectura de captura
estéreo distinta.

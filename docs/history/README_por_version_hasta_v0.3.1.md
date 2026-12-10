# ANDA-ROS-AR

Laboratorio de realidad aumentada para ANDA sobre ROS 2 Jazzy.

## ANDA V0.3.1 · Núcleo espacial independiente de la IA (Carina 6DoF, modo controlado)

La rama `development/v0.3.1` introduce un **núcleo espacial puro sin IA** (`anda_ar_v03.spatial_core`) sobre el 6DoF de las gafas **VITURE Luma Ultra** (conservando `V0.3.0` intacta): calibración explícita del plano del suelo (`C` de pie / `T` por toque / `+/-`/`[/]` altura), líneas transversales con identidad (`line_id`) y coordenadas mundiales inmutables (`0.000 mm` de deriva), rejilla de baldosas (`G`), separación sin lag entre orientación de cabeza y dirección real de movimiento, visor Mac permanente con FOV de gafas proyectado sobre RGB sincronizado y benchmark real (`anda-v031 benchmark`) que audita pose, timestamps, pérdidas de seguimiento y desapariciones.

> **Advertencia**: el modo `spatial_dev` de V0.3.1 es **únicamente para desarrollo controlado** sobre suelo plano, despejado y conocido; no debe usarse como asistencia real en entornos desconocidos.

```bash
/Volumes/HumanDev/ANDA-ROS-AR/scripts/anda-v031 build
/Volumes/HumanDev/ANDA-ROS-AR/scripts/anda-v031 run --grid
/Volumes/HumanDev/ANDA-ROS-AR/scripts/anda-v031 benchmark /Volumes/HumanDev/ANDA-V030-Recordings
```

Consulta [la guía de ANDA V0.3.1](docs/ANDA_V03_1.md) y [la guía de ANDA V0.3.0](docs/ANDA_V03_0.md).

## ANDA V0.2.6 · Persistencia espacial, referencias transversales y corredor secundario

La rama `development/v0.2.6` recupera la persistencia espacial por fila (`spacing_m=0.44`, `cantidad=6`, `min_length_m=0.18`), distingue dirección real de marcha frente a oscilaciones de cabeza, incorpora regularización de alabeo (`SE(3)` proactivo) para eliminar diagonales innecesarias, reduce la dependencia de parpadeos puntuales de SegFormer mediante memoria espacial confirmada y trata el corredor completo como secundario frente al suelo confiable delante del usuario.

```bash
./scripts/anda build
./scripts/anda verify
ANDA_PROFILE=pc ./scripts/anda v0.2.6
# Comparativa en streaming V0.2.5 vs V0.2.6 (1x velocidad real):
python3 research/v026/evaluate_v026.py --campaign final_v026 --cases lab-benchmark-01 tum-turn --export-dir /home/miguel/Documentos/ANDA-V026-Comparativas
```

Consulta [la guía e informe de ANDA V0.2.6](docs/ANDA_V02_6.md).

## ANDA V0.2.5 · Espacios abiertos, orientación vertical real y ANDA Benchmark 01

La rama `development/v0.2.5` adapta percepción vertical sin deformación (`192x256` en modelos dinámicos), estimación de pitch para cámara portátil con pies visibles, rescate rígido `SE(3)` sobre suelo blanco con poca textura y planificación directa en espacios abiertos despejados (`separacion_m=0.44`, `cantidad=6`, `max_range_m=4.20`, `near_body_clearance_m=0.90`). Evaluada sobre **ANDA Benchmark 01** (`lab-benchmark-01`, `50.83 s` reales) junto con `tum-turn`, `riverside-path`, `metro-light`, `water-only` y `rock-face`.

```bash
./scripts/anda build
./scripts/anda verify
ANDA_PROFILE=pc ./scripts/anda v0.2.5
# Campaña comparativa V0.2.4 vs V0.2.5:
python3 research/v025/evaluate_v025.py --matrix research/v025/matrix_v025.json
```

Consulta [la guía e informe de ANDA V0.2.5](docs/ANDA_V02_5.md) y los [resúmenes cuantitativos](research/v025/summary.csv).

## ANDA V0.2.4 · Guía cercana de marcha, persistencia de corredor y estabilidad temporal

La rama `development/v0.2.4` refina la asistencia a la marcha sobre V0.2.3 con líneas cercanas y separación natural (`separacion_m=0.42`, `cantidad=5`, `start_dist_m=0.28`, `max_range_m=3.20`), regularización suave de altura y pitch monocular, primera línea transversal a la dirección inmediata de marcha, persistencia e histéresis del corredor activo (evitando saltos laterales en `riverside-path`), mayor estabilidad ante giros de cabeza y comparativas sincronizadas a velocidad real (`1x` y `0.5x`).

```bash
./scripts/anda build
./scripts/anda verify
ANDA_PROFILE=pc ./scripts/anda v0.2.4
# Evaluación comparativa V0.2.3 vs V0.2.4 a velocidad real (1x y 0.5x):
python3 research/v024/evaluate_v024.py
```

Consulta [la guía de ANDA V0.2.4](docs/ANDA_V02_4.md).

## ANDA V0.2.3 · Anclaje geométrico, trayecto conectado y líneas estables

La rama `development/v0.2.3` mejora el comportamiento visual y matemático de las líneas de asistencia sobre suelo real integrando la percepción multimodelo (`SegFormer-B0 INT8` seguro por defecto, `SeaFormer-Tiny` y `TopFormer-Small`) y la evaluación sobre secuencias reales de Optimization Lab:

- **Trayecto virtual conectado (`GroundTrajectory`)**: genera líneas normales al rumbo con fase longitudinal fija y programación dinámica sobre el corredor libre conectado.
- **Seguridad semántica y geometría robusta**: vetos de agua, barro, superficies elevadas y oscuridad, filtrado anti-astillas tras recorte, estimación automática de inclinación (`auto_pitch_estimation=true`) y rescate ORB previo a `LOST`.

```bash
./scripts/anda build
./scripts/anda verify
ANDA_PROFILE=pc ./scripts/anda v0.2.2
# Con preset alternativo de percepción:
ANDA_PROFILE=pc ./scripts/anda v0.2.2 perception_config_file:=/workspace/config/perception/seaformer_tiny_fp32_384x288.yaml
# Pruebas comparativas de Optimization Lab:
./scripts/optimization-lab test
```

Consulta [la guía de ANDA V0.2.3](docs/ANDA_V02_3.md) y [el informe cuantitativo](research/v023/REPORT.md).

## ANDA V0.2.2 · Seguimiento optimizado y portabilidad

La rama `development/v0.2.2` combina las optimizaciones de V0.2.1 con la instalación ARM64, la calibración por cámara y las herramientas de medición de la rama Raspberry Pi.

Desde el worktree de V0.2.2:

```bash
./scripts/anda image
./scripts/anda build
./scripts/anda download-model
./scripts/anda verify
```

Ejecuta un perfil a la vez. Para `pi4`, selecciona el dispositivo y una calibración local de esa cámara antes de arrancar.

```bash
ANDA_PROFILE=pc ./scripts/anda v0.2.2
ANDA_PROFILE=pi4 ANDA_CALIBRATION=mi-camara ./scripts/anda v0.2.2
ANDA_PROFILE=quality ./scripts/anda v0.2.2
```

Usa `--no-gui` para pruebas sin visor o `--gui --debug` para abrir también el diagnóstico. Desde otra terminal, ejecuta `./scripts/anda v0.2.2-monitor`, `./scripts/anda v0.2.2-reset` o `./scripts/anda stop`.

- [Instalación, calibración y medición en Raspberry Pi 4 o Fedora](docs/RASPBERRY_PI.md)
- [Decisiones y verificaciones de portabilidad](docs/PORTABILITY.md)
- [Cambios de seguimiento, memoria y planificación en V0.2.1](docs/ANDA_V02_1.md)

## ANDA V0.2 · Anclaje visual natural sobre el suelo (experimental, sin ArUco)

Versión experimental independiente en la rama `anda-v0.2` (`src/anda_ar_v02`) que prescinde del marcador ArUco. Combina segmentación semántica (`SegFormer-B0 INT8` a `~6 Hz`), flujo óptico piramidal con homografía directa, keyframes ORB, memoria espacial 2D y recorte semántico sincronizado a frecuencia completa de cámara (`30 FPS`), adaptando longitud (`~0.25–0.80 m`), grosor (`3–5 cm`) y cantidad al espacio disponible.

```bash
# 1. Construir la imagen, compilar y descargar los pesos INT8
./scripts/anda image
./scripts/anda build
./scripts/anda download-model

# 2. Iniciar ANDA V0.2 con visor AR
./scripts/anda v0.2

# Modo espejo y depuración:
./scripts/anda v0.2 --mirror
./scripts/anda v0.2 --debug
./scripts/anda v0.2 --mirror --debug
./scripts/anda v0.2 --no-gui
```

En otra terminal mientras `v0.2` está activo:

```bash
./scripts/anda v0.2-monitor   # telemetría en vivo
./scripts/anda v0.2-reset     # reiniciar seguimiento, memoria y líneas
```

Para detener completamente todos los procesos y comprobar que la webcam quedó libre:

```bash
./scripts/anda stop
fuser -v /dev/video0
```

Consulta la arquitectura, calibración inicial por altura/inclinación y limitaciones conocidas en [docs/ANDA_V02.md](docs/ANDA_V02.md).

## ANDA V0.1 · Sistema integrado sobre imágenes reales

Primera versión funcional integrada que combina captura calibrada, posicionamiento 6DoF (ArUco), segmentación semántica (SegFormer-B0 INT8), mapa dinámico de ocupación (`anda_ar_occupancy`), planificador mundial de líneas (`anda_ar_algorithm`) y proyección AR (`anda_ar_system`).

```bash
# 1. Compilar todo el workspace (si aún no está compilado)
./scripts/anda build

# 2. Iniciar ANDA V0.1 completo con visor AR
./scripts/anda v0.1

# Opciones rápidas de visualización y depuración:
./scripts/anda v0.1 --mirror
./scripts/anda v0.1 --debug
./scripts/anda v0.1 --mirror --debug
./scripts/anda v0.1 --no-gui
```

En otra terminal (mientras `v0.1` está activo):

```bash
./scripts/anda v0.1-monitor   # telemetría en vivo
./scripts/anda v0.1-reset     # reiniciar mapa de ocupación y planificador
```

Para detener completamente todo el sistema y verificar la liberación de `/dev/video0`:

```bash
./scripts/anda stop
fuser -v /dev/video0
podman ps -a
```

Consulta la guía técnica, parámetros en caliente y limitaciones conocidas en [docs/ANDA_V01.md](docs/ANDA_V01.md).

## Iniciar en Fedora KDE con Podman (Fases 1A–1B)

Desde la raíz de este repositorio, en una terminal de la sesión gráfica, ejecuta estos comandos.

```bash
./scripts/anda image
./scripts/anda build
./scripts/anda inspect
./scripts/anda camera --gui fps:=30
```

La cámara Azurewave probada admite 30 FPS a 640 × 480. El launch solicita 15 FPS por omisión para dispositivos que ofrezcan ese modo. Consulta `inspect` antes de elegir resolución, formato y frecuencia. Si no necesitas el visor, omite `--gui`.

En una segunda terminal, desde la misma raíz, abre el visor.

```bash
./scripts/anda viewer
```

En una tercera terminal, consulta el flujo mientras el visor está abierto.

```bash
./scripts/anda exec ros2 run anda_ar_camera check_stream --seconds 10
./scripts/anda exec ros2 topic info --no-daemon --spin-time 5 -v /camera/image_raw
./scripts/anda exec ros2 topic info --no-daemon --spin-time 5 -v /camera/camera_info
podman stats --no-stream anda-ros-ar
```

El visor abre `/camera/image_raw`. Amplía la ventana para ver más detalle. Si la lista se cargó antes de que apareciera el publicador, actualízala y selecciona ese tópico. Cierra el visor y pulsa **Ctrl+C** en la terminal de captura. También puedes detener la captura con `podman stop anda-ros-ar`.

## Calibración de la webcam (Fase 1C)

Asigna `ANDA_VIDEO_DEVICE` a la ruta de captura y `ANDA_CALIBRATION` a un nombre local por cámara y modo. Abre `./scripts/anda camera --gui` y ejecuta `./scripts/anda calibrate` en otra terminal. **COMMIT** guarda `calibration/local/<nombre>/camera.yaml`. Usa el mismo modo de captura y calibra de nuevo si cambias la resolución o el enfoque. [Procedimiento completo](docs/RASPBERRY_PI.md#4-calibrar-esa-webcam)

## Posicionamiento espacial ArUco (Fase 1D)

El paquete `anda_ar_pose` detecta en tiempo real el marcador `DICT_4X4_50` ID `0` (`0,150 m`), estima la pose de la cámara respecto al marcador mediante `SOLVEPNP_IPPE_SQUARE` con desambiguación temporal y filtro 1-Euro en `SE(3)`, dibuja los ejes tridimensionales sobre la imagen (`X` rojo, `Y` verde, `Z` azul) e informa explícitamente cuando se pierde la referencia.

En cuatro terminales (en Fedora KDE, desde la raíz del repositorio):

1. **Terminal 1 — Cámara física calibrada (con soporte gráfico):**
   ```bash
   ./scripts/anda camera --gui fps:=30
   ```
2. **Terminal 2 — Nodo de posicionamiento ArUco:**
   ```bash
   ./scripts/anda pose
   ```
3. **Terminal 3 — Visor con ejes 3D y estado en pantalla:**
   ```bash
   ./scripts/anda viewer /anda/image_debug
   ```
4. **Terminal 4 — Monitor en tiempo real de posición, orientación y validez:**
   ```bash
   ./scripts/anda monitor
   ```

También puedes inspeccionar los tópicos ROS 2 directamente mientras el sistema está activo:

```bash
./scripts/anda exec ros2 topic echo /anda/tracking_valid
./scripts/anda exec ros2 topic echo /anda/camera_pose
./scripts/anda exec ros2 topic echo /anda/tracking_metrics
./scripts/anda exec ros2 run tf2_ros tf2_echo marker_0 camera_optical_frame
```

## Anclaje de líneas virtuales sobre imágenes reales (Fase 1E)

El paquete `anda_ar_lines` proyecta las líneas verdes de ANDA sobre el flujo real de cámara usando la pose espacial publicada (`T_world_cam`) y los parámetros intrínsecos de `CameraInfo`, conservando por defecto las dimensiones del simulador (`8` líneas, `3,20 m` de ancho, `0,64 m` de separación, `6,7 cm` de grosor, inicio a `0,56 m`). Si se pierde el seguimiento, las líneas desaparecen de inmediato.

1. **Terminal 1 — Cámara física calibrada:**
   ```bash
   ./scripts/anda camera --gui fps:=30
   ```
2. **Terminal 2 — Seguimiento ArUco + anclaje de líneas (pipeline completo):**
   ```bash
   ./scripts/anda ar
   ```
   *(También puedes activarlo con modo espejo visual: `./scripts/anda ar mirror:=true`, o ajustar parámetros como `longitud_m:=1.20 separacion_m:=0.55 cantidad:=5`.)*
3. **Terminal 3 — Visor con líneas ancladas:**
   ```bash
   ./scripts/anda viewer /anda/image_augmented
   ```

Si ya tienes `./scripts/anda pose` corriendo, puedes lanzar únicamente el nodo de líneas en otra terminal con `./scripts/anda lines`. Todos los parámetros geométricos y el modo espejo pueden ajustarse en caliente sin reiniciar:

```bash
./scripts/anda exec ros2 param set /anda_ar_lines mirror true
./scripts/anda exec ros2 param set /anda_ar_lines mirror false
./scripts/anda exec ros2 param set /anda_ar_lines longitud_m 1.2
./scripts/anda exec ros2 param set /anda_ar_lines cantidad 5
./scripts/anda exec ros2 param set /anda_ar_lines separacion_m 0.55
./scripts/anda exec ros2 param set /anda_ar_lines grosor_cm 5.0
```

## Percepción visual: segmentación semántica en tiempo real (Fase 2A)

El paquete independiente `anda_ar_perception` ejecuta **SegFormer-B0 (ADE20K, cuantizado INT8)** en local mediante `onnxruntime` (CPU) sin APIs externas ni modificación de la calibración ni de las fases anteriores. Clasifica el entorno en 5 clases visuales:

- **Suelo** (verde), **Paredes** (azul), **Muebles/Obstáculos** (rojo, incluyendo escaleras/peldaños), **Personas** (amarillo) y **Regiones desconocidas o poco confiables** (gris, incluyendo píxeles con confianza menor que `confidence_threshold`).

1. **Descargar pesos locales (una sola vez, fuera de Git):**
   ```bash
   ./scripts/anda download-model
   # Opcional para descargar también la variante FP32:
   ./scripts/anda download-model all
   ```
2. **Terminal 1 — Cámara física calibrada:**
   ```bash
   ./scripts/anda camera --gui fps:=30
   ```
3. **Terminal 2 — Nodo de segmentación semántica:**
   ```bash
   ./scripts/anda perception
   ```
   *(Admite modo espejo visual `mirror:=true`, umbral `confidence_threshold:=0.55`, variante FP32 `model_path:=/workspace/models/segformer-b0-ade20k-fp32.onnx` o cambiar tópico para futuras cámaras como VITURE con `image_topic:=/viture/rgb/image_raw`.)*
4. **Terminal 3 — Visor de segmentación:**
   ```bash
   ./scripts/anda viewer /anda/image_segmentation
   ```
5. **Terminal 4 — Monitor de rendimiento (FPS, latencia, CPU, RAM y proporciones):**
   ```bash
   ./scripts/anda perception-monitor
   ```

Ajustes en caliente sin reiniciar el nodo:

```bash
./scripts/anda exec ros2 param set /anda_ar_perception mirror true
./scripts/anda exec ros2 param set /anda_ar_perception mirror false
./scripts/anda exec ros2 param set /anda_ar_perception overlay_alpha 0.65
./scripts/anda exec ros2 param set /anda_ar_perception confidence_threshold 0.55
./scripts/anda exec ros2 param set /anda_ar_perception temporal_alpha 0.25
./scripts/anda exec ros2 param set /anda_ar_perception target_fps 6.0
```

## Reconstrucción métrica del suelo y mapa superior (Fase 2C)

El paquete independiente `anda_ar_floor` fusiona la cámara calibrada (`CameraInfo`), el posicionamiento 6DoF (`/anda/camera_pose`, `/anda/tracking_valid`) y la máscara semántica (`/anda/semantic_mask`, SegFormer-B0 INT8 por defecto) mediante intersección rayo-plano (`Z = ground_plane_z`) y sincronización temporal estricta. Publica un mapa métrico local en vista superior (`/anda/floor_map_image`), una rejilla de ocupación (`/anda/floor_map`, `-1` desconocido y `0` suelo observado), una nube de puntos 3D (`/anda/floor_points`) y métricas JSON (`/anda/floor_metrics`).

1. **Compilar (si es la primera vez tras actualizar):**
   ```bash
   ./scripts/anda build
   ```
2. **Terminal 1 — Cámara física calibrada:**
   ```bash
   ./scripts/anda camera --gui fps:=30
   ```
3. **Terminal 2 — Pipeline completo (ArUco + SegFormer INT8 + reconstrucción de suelo):**
   ```bash
   ./scripts/anda floor-pipeline
   ```
   *(También puedes iniciar únicamente el nodo de mapa si ya ejecutas `pose` y `perception` por separado: `./scripts/anda floor`.)*
4. **Terminal 3 — Visor del mapa métrico en vista superior:**
   ```bash
   ./scripts/anda viewer /anda/floor_map_image
   ```
   *(Opcionalmente, abre otro visor para `/anda/image_segmentation` o `/anda/image_debug`.)*
5. **Terminal 4 — Monitor en vivo o reinicio del mapa acumulado:**
   ```bash
   ./scripts/anda floor-monitor
   ./scripts/anda floor-reset
   ```

Para detener completamente todo el sistema y verificar la liberación de `/dev/video0`:

```bash
./scripts/anda stop
```

También puedes comprobar manualmente desde Fedora que la webcam quedó libre con `fuser -v /dev/video0` y `podman ps -a`.

## Mapa dinámico de ocupación y obstáculos (Fase 2D)

El paquete independiente `anda_ar_occupancy` amplía la reconstrucción métrica de suelo incorporando **contactos en el suelo** de paredes, muebles/obstáculos y personas, **invalidación y recuperación dinámica** de celdas cuando un objeto o persona ocupa o libera una región previamente observada, y gestión explícita de la **incertidumbre** (sin proyectar indiscriminadamente cuerpos elevados ni atribuir profundidad detrás de los objetos mientras no exista sensor de profundidad).

Estados en `/anda/occupancy_map` (`nav_msgs/msg/OccupancyGrid`, `6,0 × 6,0 m`, `0,05 m/celda`):
- `-1` (**Desconocido**): región nunca observada con certeza (nunca libre).
- `0` (**Libre**): suelo libre confirmado y vigente.
- `50` (**Ocluido / Incierto**): antiguo suelo ahora tapado por un objeto/persona o degradado por baja confianza; **no disponible**.
- `90` (**Contacto obstáculo**): base en el suelo de mueble, silla o escalera/peldaño.
- `95` (**Contacto pared**): línea de contacto con el suelo de una pared.
- `100` (**Contacto persona**): base en el suelo de una persona (obstáculo dinámico con caducidad temporal sin liberación ciega).

1. **Compilar (si es la primera vez tras actualizar la rama):**
   ```bash
   ./scripts/anda build
   ```
2. **Terminal 1 — Cámara física calibrada:**
   ```bash
   ./scripts/anda camera --gui fps:=30
   ```
3. **Terminal 2 — Pipeline completo (ArUco + SegFormer INT8 + mapa dinámico de ocupación):**
   ```bash
   ./scripts/anda occupancy-pipeline
   ```
   *(También puedes iniciar únicamente el nodo de ocupación si ya ejecutas `pose` y `perception` por separado: `./scripts/anda occupancy`.)*
4. **Terminal 3 — Visor del mapa dinámico de ocupación en vista superior:**
   ```bash
   ./scripts/anda viewer /anda/occupancy_map_image
   ```
   *(Opcionalmente, abre otro visor para `/anda/image_segmentation` o `/anda/image_debug`.)*
5. **Terminal 4 — Monitor en vivo o reinicio del mapa acumulado:**
   ```bash
   ./scripts/anda occupancy-monitor
   ./scripts/anda occupancy-reset
   ```
6. **Detener completamente todo el sistema y comprobar la liberación de la cámara:**
   ```bash
   ./scripts/anda stop
   fuser -v /dev/video0
   podman ps -a
   ```

## Configuración

- `ANDA_VIDEO_DEVICE` selecciona el dispositivo en Fedora. Acepta `/dev/video0` o un enlace persistente de `/dev/v4l/by-id/` terminado en `video-index0`.
- El launch acepta `width`, `height`, `fps`, `pixel_format`, `output_encoding`, `frame_id` y `camera_info_url`. `./scripts/anda camera --show-args` muestra los valores iniciales.
- El formato inicial de captura es `YUYV` y la publicación predeterminada es `rgb8`. El dominio es **43** y los nodos se ejecutan dentro del mismo contenedor sin red externa. Ejecuta los comandos ROS con `./scripts/anda exec`.
- La cámara publica `/camera/image_raw` y `/camera/camera_info`. `camera.launch.py` carga automáticamente `file:///workspace/calibration/webcam.yaml`; mientras ese archivo no exista, espera `K[0] = 0` (`calibrated_camera_info: 0`). Con `ANDA_CALIBRATION`, el script carga la calibración local seleccionada.

Si la cámara está ocupada, usa `fuser -v /dev/video0` y cierra la aplicación que la está usando. Si el visor falla, ejecuta el modo gráfico desde una terminal de la sesión KDE con `DISPLAY` y `xauth` disponibles. El script pasa al contenedor una cookie temporal y el socket de XWayland.

Consulta [Arquitectura](../ARCHITECTURE.md), [Coordinación](COORDINATION_fases_1A_1B.md), [Progreso](PROGRESS_fase_1.md) y [Decisiones](../DECISIONS.md).

## Algoritmo de marcas ancladas (Fase 2E)

El paquete `anda_ar_algorithm` reutiliza el corredor observado y el anclaje de Simulacion-ANDA. Recibe pose, ocupación y altura mediante interfaces Python y devuelve extremos 3D, IDs y opacidad. Para trabajar con el módulo aislado, consulta el [contrato y las pruebas de fase 2E](docs/PHASE_2E_ALGORITHM.md).

## VITURE Luma Ultra

El proveedor frontal UVC y el visor óptico Wayland viven en `tools/viture`. El
visor muestra los patrones verdes sobre negro. Desde la raíz del repositorio:

```bash
python3 tools/viture/camera.py probe
python3 tools/viture/render.py --list
python3 tools/viture/render.py --output HDMI-A-1 --pattern lines
```

Usa escritorio extendido y el conector que anuncie `--list`. **Espacio** oculta
la imagen y **Esc** cierra. Consulta la [guía VITURE](docs/viture-camera-renderer.md)
para el perfil RGB, los resultados USB, ROS 2 y el contrato de pose con AGY.

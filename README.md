# ANDA-ROS-AR

Laboratorio de realidad aumentada para ANDA. Las fases 1A y 1B preparan un workspace independiente y publican la webcam física mediante ROS 2 Jazzy. La calibración, el seguimiento ArUco y la proyección se incorporarán en fases posteriores.

## Iniciar en Fedora KDE con Podman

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

El contenedor incluye `ros-jazzy-camera-calibration` y monta `calibration/` en `/workspace/calibration` con permisos de escritura para guardar la calibración de forma persistente. Las dimensiones físicas medidas están registradas en [calibration/patterns.yaml](calibration/patterns.yaml) (tablero `9x6` esquinas internas, cuadros de `0.025 m`; marcador ArUco `DICT_4X4_50`, ID `0`, `0.150 m`).

En una terminal gráfica de KDE:

```bash
./scripts/anda image
./scripts/anda build
./scripts/anda camera --gui fps:=30
```

En una segunda terminal:

```bash
./scripts/anda calibrate
```

Mueve el tablero frente a la cámara variando posición y orientación (barras `X`, `Y`, `Size` y `Skew`) hasta que se habilite **CALIBRATE**, púlsalo para calcular los parámetros intrínsecos y pulsa **COMMIT** para guardar en `calibration/webcam.yaml` mediante el servicio `/camera/v4l2_camera/set_camera_info`.

Para verificar que `CameraInfo` publica la calibración de forma persistente (incluso tras reiniciar la cámara):

```bash
./scripts/anda exec ros2 run anda_ar_camera check_stream --seconds 5
```

El campo `calibrated_camera_info` debe coincidir con `camera_info_count` (> 0).

## Configuración

- `ANDA_VIDEO_DEVICE` selecciona el dispositivo en Fedora. Acepta `/dev/video0` o un enlace persistente de `/dev/v4l/by-id/` terminado en `video-index0`.
- El launch acepta `width`, `height`, `fps`, `pixel_format`, `output_encoding`, `frame_id` y `camera_info_url`. `./scripts/anda camera --show-args` muestra los valores iniciales.
- El formato inicial de captura es `YUYV` y la publicación predeterminada es `rgb8`. El dominio es **43** y los nodos se ejecutan dentro del mismo contenedor sin red externa. Ejecuta los comandos ROS con `./scripts/anda exec`.
- La cámara publica `/camera/image_raw` y `/camera/camera_info`. `camera.launch.py` carga automáticamente `file:///workspace/calibration/webcam.yaml`; mientras ese archivo no exista, espera `K[0] = 0` (`calibrated_camera_info: 0`). Si necesitas otra ruta, pasa `camera_info_url:=file:///workspace/calibration/otro.yaml`.

Si la cámara está ocupada, usa `fuser -v /dev/video0` y cierra la aplicación que la está usando. Si el visor falla, ejecuta el modo gráfico desde una terminal de la sesión KDE con `DISPLAY` y `xauth` disponibles. El script pasa al contenedor una cookie temporal y el socket de XWayland.

Consulta [Arquitectura](docs/ARCHITECTURE.md), [Coordinación](docs/COORDINATION.md), [Progreso](docs/PROGRESS.md) y [Decisiones](docs/DECISIONS.md).

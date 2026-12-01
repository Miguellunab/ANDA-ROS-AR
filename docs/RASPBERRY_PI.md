# Primeras pruebas de ANDA V0.2 en Raspberry Pi 4 y Fedora

## 1. Preparar el equipo

Usa una Raspberry Pi 4 con Debian 13 (Trixie) de 64 bits y una webcam USB UVC. En la Pi, `dpkg --print-architecture` debe devolver `arm64` y `uname -m` debe devolver `aarch64`. En el portátil Fedora x86-64, `uname -m` devuelve `x86_64`.

**Debian 13**

```bash
cat /etc/os-release
dpkg --print-architecture
uname -m
sudo apt update
sudo apt install git python3 ca-certificates podman crun uidmap dbus-user-session v4l-utils psmisc
# Para calibrar o abrir el visor en una sesión gráfica local:
sudo apt install xauth
```

**Fedora**

```bash
sudo dnf install git python3 ca-certificates podman crun v4l-utils psmisc
# Para calibrar o abrir el visor en una sesión gráfica local:
sudo dnf install xorg-x11-xauth
```

Ejecuta ANDA como tu usuario normal. Comprueba que `podman info` funcione con esa cuenta. Si Podman informa que faltan rangos de UID/GID subordinados, pide al administrador que asigne rangos libres en `/etc/subuid` y `/etc/subgid` antes de continuar. Si tu cuenta no puede leer y escribir el nodo de captura de Debian, ejecuta `sudo usermod -aG video "$USER"`, cierra sesión y vuelve a entrar. En Fedora una sesión gráfica local puede recibir acceso de dispositivo a través de una ACL.

El contenedor entrega ROS 2 Jazzy, OpenCV, NumPy y ONNX Runtime. Jazzy ofrece binarios oficiales para Ubuntu Noble AMD64 y ARM64. Debian 12 figura en REP-2000 como plataforma de compilación Tier 3 para AMD64. Para Debian 13 usamos Podman y la imagen Ubuntu Noble fijada en `Containerfile`. [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Releases/Release-Jazzy-Jalisco.html) · [REP-2000](https://www.ros.org/reps/rep-2000.html) · [Podman de Debian 13](https://packages.debian.org/trixie/podman)

## 2. Clonar, instalar y verificar

El repositorio es privado. Clona con tu propia cuenta de GitHub con acceso al proyecto. Si Git todavía no puede autenticarse, instala GitHub CLI con `sudo apt install gh` en Debian o `sudo dnf install gh` en Fedora. Inicia sesión con `gh auth login --hostname github.com --git-protocol https --web` y configura el acceso de Git con `gh auth setup-git`. Desde SSH puedes abrir el enlace de autorización en tu propio navegador. [Autenticación de GitHub CLI](https://cli.github.com/manual/gh_auth_login)

```bash
git clone --branch raspberry-pi-portability https://github.com/Miguellunab/ANDA-ROS-AR.git
cd ANDA-ROS-AR
git rev-parse --short HEAD
./scripts/anda image
./scripts/anda build
./scripts/anda download-model
./scripts/anda verify
```

Reserva varios GB para la imagen y la compilación. Guarda el hash que mostró Git junto a tus mediciones. `verify` comprueba la conversión OpenCV/ROS y ejecuta el modelo INT8 con las dimensiones de los tres perfiles. La imagen base se fija mediante un digest multiarch, y los paquetes de Python se fijan por versión y SHA-256. Los paquetes del sistema se resuelven desde los repositorios Noble y Jazzy al construir, por lo que sus revisiones pueden cambiar. El modelo se descarga desde una revisión fija y se verifica por SHA-256. [Imagen oficial de ROS](https://github.com/docker-library/official-images/blob/master/library/ros) · [Ruedas de ONNX Runtime 1.32.0](https://pypi.org/project/onnxruntime/1.32.0/#files) · [Manifiesto del modelo](../models/manifest.json)

## 3. Seleccionar la webcam y el modo de captura

Enchufa la webcam y ejecuta `./scripts/anda cameras`. Usa la ruta del nodo de captura en `/dev/v4l/by-id/` o, si no existe, en `/dev/v4l/by-path/`. Este último identifica el puerto USB. Si el dispositivo muestra varios nodos, el de metadatos no sirve para vídeo. `inspect` debe mostrar `Video Capture` y enumerar sus formatos, tamaños y frecuencias. Sustituye el valor de ejemplo por el que obtuviste en tu equipo.

```bash
export ANDA_VIDEO_DEVICE=/dev/v4l/by-id/usb-TU_WEBCAM-video-index0
export ANDA_CALIBRATION=pi4-webcam-usb-yuyv-640x480
export ANDA_PROFILE=pi4       # usa pc en el portátil
./scripts/anda inspect
```

Confirma que la webcam ofrece `YUYV` a `640x480`. Usa una frecuencia anunciada para ese modo, por ejemplo 30 si no ofrece 15. Para otra resolución, elige un nombre de calibración propio y usa la misma resolución al calibrar y al ejecutar V0.2. Limita las primeras pruebas a YUYV, el formato a color que documenta el controlador de Jazzy. [Formatos de v4l2_camera](https://index.ros.org/p/v4l2_camera/#jazzy) Repite las exportaciones de la terminal de captura en las terminales nuevas. Si trabajas con contenedores ANDA en paralelo, asigna un nombre propio con `export ANDA_CONTAINER=anda-portabilidad` en todas ellas.

El script expone únicamente el nodo V4L2 elegido y lo mapea a `/dev/video0` dentro del contenedor. Usa `crun` para conservar el acceso por grupos del usuario. En Fedora la etiqueta SELinux se desactiva solo para los contenedores que acceden a la cámara, y el proceso funciona con Podman rootless y sin red. [Dispositivos y grupos en Podman](https://docs.podman.io/en/stable/markdown/podman-run.1.html)

## 4. Calibrar esa webcam

Necesitas una sesión gráfica local con X11 o XWayland y `xauth`. Si Debian funciona por SSH sin escritorio, calibra la misma webcam en el portátil, con el mismo modo y enfoque. Copia luego únicamente su `calibration/local/<nombre>/camera.yaml` a la misma ruta relativa en la Pi. El visor y la calibración interactiva necesitan acceso gráfico. La ejecución y las mediciones sin visor funcionan por SSH.

1. Abre la cámara en la primera terminal. Usa los valores que confirmó `inspect`. El ejemplo solicita 15 FPS. Si elegiste 30, sustituye 15 por 30 en los comandos de captura y ejecución.

   ```bash
   ./scripts/anda camera --gui width:=640 height:=480 fps:=15 pixel_format:=YUYV
   ```

2. En otra terminal del mismo clon, ejecuta el calibrador. Imprime o usa un tablero rígido y plano. `9x6` son las **esquinas internas** y `0.025` es el lado de cada cuadro en metros. Mide el tablero y cambia ambos valores según corresponda.

   ```bash
   ./scripts/anda calibrate --size 9x6 --square 0.025
   ```

3. Mueve e inclina el tablero por todo el encuadre hasta completar las muestras. Pulsa **CALIBRATE** y luego **COMMIT**. Comprueba que el YAML existe y que su ancho y alto corresponden al modo elegido.

   ```bash
   ls -l "calibration/local/$ANDA_CALIBRATION/camera.yaml"
   ./scripts/anda stop
   ```

4. Desde la primera terminal, abre la cámara de nuevo con el mismo modo. En la segunda, confirma que publica una calibración persistente que coincide con la imagen. Si falla, compara `modes`, `matched_header_and_size` y `calibrated_camera_info` con el modo esperado. Detén la cámara antes de iniciar V0.2.

   ```bash
   ./scripts/anda exec ros2 run anda_ar_camera check_stream --seconds 5 --require-calibrated
   ./scripts/anda stop
   ```

Una calibración local corresponde a una cámara física, un modo y un ajuste de lente. El archivo de referencia del portátil, `calibration/webcam.yaml`, está en Git y se monta en solo lectura. [Detalles de calibración](../calibration/README.md)

## 5. Ejecutar y medir ANDA

Los tres perfiles de V0.2.2 parten de captura a `640x480` en YUYV. Selecciona uno con `ANDA_PROFILE` o con el argumento `profile:=` del launch. Los argumentos explícitos del launch prevalecen sobre el perfil.

| Perfil | Captura solicitada | Segmentación solicitada | Entrada IA | Hilos ONNX | Depuración | Visor |
| --- | ---: | ---: | --- | ---: | ---: | --- |
| `pc` (predeterminado) | 30 FPS | 10 Hz | 256 × 192 | 2 | 8 Hz | Activo |
| `pi4` | 15 FPS | 3 Hz | 256 × 192 | 2 | 3 Hz | Desactivado |
| `quality` | 30 FPS | 10 Hz | 320 × 256 | 2 | 8 Hz | Activo |

`quality` aumenta la resolución de entrada del mismo SegFormer-B0 INT8. Conserva el seguimiento a resolución reducida, la memoria en un hilo dedicado y el recorte por regiones de V0.2.1. La frecuencia de inferencia efectiva depende del equipo.

Mide la altura de la webcam y la inclinación hacia abajo para usar el plano de arranque. Los valores siguientes son ejemplos. Usa los parámetros de captura de la webcam y su calibración.

```bash
./scripts/anda v0.2.2 --no-gui width:=640 height:=480 fps:=15 pixel_format:=YUYV \
  camera_height_m:=1.20 camera_pitch_deg:=30.0
```

En una sesión gráfica, usa `--gui` para ver `/anda/image_augmented`. Con `--debug` se abre además el visor de diagnóstico. Apunta hacia un suelo bien iluminado y con textura. Espera a que el seguimiento tome una referencia y comprueba que las líneas sigan el suelo al mover la cámara suavemente. [Ajustes geométricos y límites de V0.2](ANDA_V02.md)

En otra terminal, con ANDA activo, deja estabilizar la ejecución y toma una muestra. Puedes guardar el JSON en un archivo fuera del repositorio. Ejecuta `stats` al mismo tiempo en otra terminal si necesitas una lectura del contenedor durante el muestreo.

```bash
./scripts/anda benchmark --seconds 30
./scripts/anda stats
./scripts/anda v0.2.2-monitor
# Opcional, para ver el coste de inferencia:
./scripts/anda perception-monitor
```

- `benchmark` mide FPS entregados y latencia P50/P95 desde la marca ROS de la cámara hasta la recepción de cada imagen. La vista aumentada conserva esa marca. La latencia de pantalla requeriría medir también visor y monitor. `null` indica una muestra insuficiente o una marca de tiempo inválida.
- `stats` muestra CPU y memoria del contenedor, más las zonas térmicas que el host expone. En la Pi busca `cpu-thermal`. El porcentaje de CPU de Podman puede superar 100 % cuando se usa más de un núcleo.
- Para comparar ejecuciones, anota perfil, modo, hashes de Git e imagen, presencia del visor, duración y temperatura antes y después. `v0.2.2-monitor` y `perception-monitor` muestran métricas internas. Finaliza cada monitor con **Ctrl+C**.

## 6. Detener y liberar la webcam

En la terminal principal pulsa **Ctrl+C**, o ejecuta desde otra terminal del mismo clon:

```bash
./scripts/anda stop
fuser -v "$(readlink -e -- "$ANDA_VIDEO_DEVICE")"
```

Si `fuser` no imprime procesos, la webcam quedó libre. Para cambiar de cámara, repite la selección y la calibración o usa el nombre de una calibración propia ya comprobada para ese dispositivo y modo.

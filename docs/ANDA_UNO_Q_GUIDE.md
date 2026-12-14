> **Guía histórica (v0.3.3).** La versión vigente para UNO Q es [ANDA_UNOQ_V036_GUIDE.md](ANDA_UNOQ_V036_GUIDE.md) (base macOS v0.3.6-rc.1).

# Guía de Portabilidad y Ejecución — ANDA V0.3.3 Preview en Arduino UNO Q

**Rama:** `research/uno-q-portability` (derivada de `development/v0.3.3-preview`, commit base `7d6f3fa`)  
**Lanzador único:** `./scripts/anda-unoq`  
**Script de instalación:** `./scripts/setup_uno_q.sh`  
**Perfil de calibración conservado:** `config/v033/viture_v033_profile.yaml`

## Aplicación de escritorio

En el UNO Q, abre **ANDA UNO Q** desde el menú de aplicaciones o el acceso directo
del escritorio. Desde una terminal de la sesión gráfica también puedes ejecutar
`/usr/bin/python3 -B desktop/main.py` desde la raíz del repositorio. La ventana
usa GTK 3 y llama a `scripts/anda-unoq` con la configuración local del repositorio.

- **Sesión** permite iniciar en ECO o DEV, grabar desde el arranque y abrir la
  carpeta de grabaciones. **Gafas VITURE · DisplayPort** envía las líneas a la
  pantalla física con KMSDRM, también cuando el panel se usa por escritorio
  remoto. **Escritorio · Ventana de prueba** dibuja en la sesión de escritorio.
  **Demostración** genera una pose sintética y abre una ventana de prueba.
  En DEV con motor Directo, el campo **Cámara V4L2** vacío detecta la cámara
  de las Luma Ultra por USB y usa la entrada de vídeo de Linux.
  El panel GTK usa el motor Directo. El lanzador admite ROS 2 desde la
  terminal si el entorno está configurado y el workspace está compilado.
- **Rendimiento** muestra el estado de la placa y del motor. La medición de
  30 segundos guarda las muestras y el resumen en un archivo JSON.
- **Calibración** muestra los valores actuales y permite cambiar el rumbo, los
  parámetros y las reglas en vivo. **Visor** muestra la cámara y el mapa de
  desplazamiento en las sesiones DEV.
- **Diagnóstico** permite compilar, ejecutar las pruebas y la verificación
  sintética, y abrir los registros del núcleo.

---

## 1. Análisis de Portabilidad (Mac → Arduino UNO Q)

| Componente | Estado | Detalle técnico |
| --- | --- | --- |
| **Núcleo espacial V0.3.3** (`spatial_core.py`, `motion_filter.py`, `pose_buffer.py`, `calibration.py`) | **Portable sin cambios matemáticos** | Conserva intactos los modos `hybrid_preview` (Híbrido) y `move_aligned` (Estable), transiciones progresivas, regla de proximidad OLED, compuerta de mirada abajo, anclaje espacial persistente y filtro causal adaptado (`~30.3 Hz`). |
| **Puente nativo y renderizador** (`native/anda_mac_ar/*.mm` → `native/anda_linux_ar/src/anda_ar_linux.cpp`) | **Reemplazado para Linux ARM64** | Sustituye Cocoa/CoreGraphics/IOKit/AVFoundation por **C++17 + sysfs USB (`0x35ca`) + VITURE SDK 2.4.3 (`libglasses.so`) + SDL2/EGL/OpenGL ES 2.0** para aprovechar la GPU **Adreno 702 (`FD702`)** con fondo `#000000` puro. |
| **Runtime espacial (`v03_node.py` vs `direct_runtime.py`)** | **Dual (`--ros2` y `--direct`)** | Se mantiene ROS 2 (`v03_node` + tópicos `/anda/pose`, `/anda/imu`, `/anda/v03/status`, `/anda/v03/control`) y se añade `--direct` (UDP/TCP puro sin ROS 2) para comparar CPU/RAM en igualdad de condiciones sin reescribir el algoritmo. |
| **Visor de desarrollo (`dev_viewer_node.py` → `web_viewer.py`)** | **Portable + remoto por red** | En perfil `--dev`, expone un visor web HTTP/MJPEG ligero (`:8080`) accesible desde el navegador del UNO Q o del Mac, con selector de modos y ajuste en vivo de los 10 parámetros V0.3.3 via UDP (`:50054`). |
| **Compatibilidad futura con metrónomo V0.3.4** | **Preparada** | En Linux `--volume -1` (por defecto) no silencia el audio de las gafas. Se preservan los tópicos ROS 2 y en modo `--direct` se publica el estado JSON por UDP en `:50055`. |

---

## 2. Procedimiento Paso a Paso en el Arduino UNO Q

### Paso 1 — Clonar la rama desde GitHub
```bash
git clone --branch research/uno-q-portability --single-branch https://github.com/Miguellunab/ANDA-ROS-AR.git ~/anda-unoq
cd ~/anda-unoq
```
*(Si ya tienes el repositorio clonado, entra en él y haz `git fetch origin && git checkout -b research/uno-q-portability origin/research/uno-q-portability`.)*

### Paso 2 — Detectar ROS 2 y VITURE SDK existentes
El script de setup **no sobrescribe** entornos globales ni modifica el trabajo previo del dispositivo; guarda las rutas locales únicamente en `.anda_unoq.env` (ignorado por Git):

```bash
./scripts/setup_uno_q.sh
```
Si el SDK de VITURE o ROS 2 están en rutas personalizadas, indícalas explícitamente:
```bash
./scripts/setup_uno_q.sh \
  --viture-sdk /ruta/al/VITURE_SDK_Linux_arm64 \
  --ros-setup /opt/ros/jazzy/setup.bash
```

### Paso 3 — Instalar únicamente las dependencias adicionales necesarias
`setup_uno_q.sh` comprueba `g++`, `pkg-config`, `libsdl2-dev`, `libgles2-dev`, `python3-numpy`, `python3-yaml`, `python3-opencv`, `python3-pytest` y `ffmpeg`, e imprime el comando exacto si falta algo. Para instalar automáticamente solo lo faltante y compilar:
```bash
./scripts/setup_uno_q.sh --install-deps
```
Si necesitas la regla `udev` para abrir las gafas VITURE (`VID 0x35ca`) sin `root`:
```bash
echo 'SUBSYSTEM=="usb", ACTION=="add", ATTRS{idVendor}=="35ca", MODE="0660", TAG+="uaccess"' | sudo tee /etc/udev/rules.d/70-viture.rules
echo 'SUBSYSTEM=="hidraw", KERNEL=="hidraw[0-9]*", ATTRS{idVendor}=="35ca", MODE="0660", TAG+="uaccess"' | sudo tee -a /etc/udev/rules.d/70-viture.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
```

### Paso 4 — Compilar y verificar pruebas unitarias
```bash
./scripts/anda-unoq build
./scripts/anda-unoq test
```

### Paso 5 — Verificar equivalencia del algoritmo espacial
- **Verificación rápida autocontenida (sin copiar SQLite):**
  ```bash
  ./scripts/anda-unoq verify --synthetic
  ```
- **Verificación exacta contra las grabaciones P01 y la línea base del Mac:**
  *(Si tienes la carpeta `ANDA-Dataset` con `P01_B01..B04` en el UNO Q):*
  ```bash
  ./scripts/anda-unoq verify \
    --dataset-root /ruta/a/ANDA-Dataset \
    --compare-baseline config/uno_q/p01_mac_baseline.json
  ```

### Paso 6 — Ejecutar ANDA en el UNO Q

- **Perfil ECO (por defecto — solo procesa sensores y renderiza en las gafas, sin cámara RGB ni visor web):**
  ```bash
  ./scripts/anda-unoq run --eco
  ```
- **Perfil DEV (abre visor web de diagnóstico en `:8080`, accesible localmente o desde el Mac en `http://<IP_UNO_Q>:8080/`):**
  ```bash
  ./scripts/anda-unoq run --dev
  ```
  Si el SDK devuelve `Access denied` al abrir la cámara frontal, comprueba la ruta con `v4l2-ctl --list-devices`. En modo directo puedes usar el nodo de captura de esa misma cámara con `--rgb-device`. Usa el enlace `video-index0` en `/dev/v4l/by-id/` si está disponible, ya que la numeración de `/dev/video*` puede cambiar al reconectar las gafas.
  ```bash
    ./scripts/anda-unoq run --dev --direct --video-driver kmsdrm --rgb-device /dev/video0
  ```
  Con V4L2, `rgb_rx_hz` en las métricas del núcleo mide los fotogramas recibidos. El puente nativo deja de contar fotogramas RGB porque la captura se realiza desde Python. La marca temporal corresponde a la lectura del fotograma en Linux.
- **Comparar ROS 2 vs Runtime Directo (sin ROS 2):**
  ```bash
  ./scripts/anda-unoq run --eco --ros2
  ./scripts/anda-unoq run --eco --direct
  ```
- **Grabar sesión física completa:**
  ```bash
  ./scripts/anda-unoq record --dev
  ```
- **Opciones útiles de pantalla/vídeo en UNO Q:**
  - `--display-mode keep|1200p|1080p` (por defecto `keep` respeta la negociación del puente ANX7625/hub Hagibis).
  - `--video-driver auto|wayland|x11|kmsdrm` (usa `--video-driver kmsdrm` en consola sin escritorio para renderizar directo sobre DRM/Adreno 702).
  - `--windowed` (ventana 960×600 en monitor de pruebas) o `--mock --windowed` (pose sintética sin gafas conectadas).

### Paso 7 — Cambiar modos (Estable / Híbrido) y modificar parámetros en vivo
Desde el **Visor Web** (`http://<IP_UNO_Q>:8080/`) o desde otra terminal SSH mientras ANDA está corriendo:
```bash
./scripts/anda-unoq set mode hybrid          # Modo Híbrido progresivo
./scripts/anda-unoq set mode stable          # Modo Estable progresivo
./scripts/anda-unoq set mode locked          # Rumbo bloqueado
./scripts/anda-unoq set proximity on|off     # Regla de proximidad OLED
./scripts/anda-unoq set gaze on|off          # Compuerta mirada abajo
./scripts/anda-unoq set filter adaptive|legacy
./scripts/anda-unoq set param spacing 0.02   # Aumentar separación +2 cm (o -0.02)
./scripts/anda-unoq set param eye_height 0.02
./scripts/anda-unoq set calib                # Calibrar suelo de pie
./scripts/anda-unoq set recenter             # Recentrar
./scripts/anda-unoq set incident             # Marcar incidencia
./scripts/anda-unoq set save                 # Guardar cambios en YAML
```
O bien al arrancar: `./scripts/anda-unoq run --eco --stable` / `--hybrid` / `--no-proximity` / `--spacing 0.45`.

### Paso 8 — Consultar métricas reales de rendimiento
Con ANDA ejecutándose (en otra terminal SSH):
- **Lectura puntual:**
  ```bash
  ./scripts/anda-unoq perf
  ```
- **Monitor en vivo cada 1 segundo (CPU total, CPU ANDA, RAM, RSS, GPU Adreno, temperatura, energía si existe, FPS, `plan_hz`, `pose_hz`, `imu_hz`, `dropped_frames`, latencia `pose->render`):**
  ```bash
  ./scripts/anda-unoq perf --watch
  ```
- **Benchmark cronometrado de 30 s guardado en JSON (útil para comparar `--ros2` vs `--direct` y `--eco` vs `--dev`):**
  ```bash
  ./scripts/anda-unoq perf --duration 30 --out .runtime/logs/perf_eco_direct.json
  ```

### Paso 9 — Actualizar desde GitHub
```bash
./scripts/anda-unoq update
```

### Paso 10 — Detener correctamente
Pulsa **`Q`** o **`ESC`** en la ventana nativa, haz clic en **`Detener ANDA`** en el visor web, o ejecuta:
```bash
./scripts/anda-unoq stop
```

---

## 3. Aspectos No Verificables desde el Mac (Comprobación Física en el UNO Q)

Dado que el código se preparó y verificó en el MacBook Air M2 sin acceso físico al Arduino UNO Q ni a las gafas conectadas al hub Hagibis TSP02, los siguientes puntos deben comprobarse directamente en el Arduino:

1. **Enlace real con el SDK de VITURE Linux ARM64 (`libglasses.so` / `libcarina_vio.so`):**
   ```bash
   ./scripts/anda-unoq build
   ldd .runtime/native/anda_ar_linux
   ```
2. **Aceleración hardware real Adreno 702 (`FD702`) y driver de vídeo activo:**
   *(Verificar en la salida inicial que `renderer` muestre `FD702` / Adreno y no `llvmpipe`):*
   ```bash
   ./scripts/anda-unoq run --eco --direct --mock --windowed --duration 5
   ```
3. **Resolución y DP Alt Mode a través del hub Hagibis TSP02 + ANX7625 (`1920x1200@60Hz` vs `1920x1080@60Hz`):**
   ```bash
   ./scripts/anda-unoq run --eco --direct --display-mode keep --duration 10
   # Si el display negocia 1080p o requiere forzar modo:
   ./scripts/anda-unoq run --eco --direct --display-mode 1200p --duration 10
   ```
4. **Adquisición real de 6DoF Carina + IMU + cámara RGB y métricas reales bajo carga:**
   ```bash
   # Terminal 1:
   ./scripts/anda-unoq run --eco --direct
   # Terminal 2:
   ./scripts/anda-unoq perf --duration 30 --out .runtime/logs/perf_unoq_eco_direct.json
   ```
   *(Repite cambiando `--direct` por `--ros2` y `--eco` por `--dev` para obtener la comparativa real completa).*

## Comparar los algoritmos de suelo

En **ANDA UNO Q → Sesión → Algoritmos** elige **Original** u **Optimizado**
antes de iniciar ECO, DEV o una grabación. Para cambiar de algoritmo, detén
la sesión, selecciona el otro e inicia con el mismo perfil. Original queda
seleccionado al abrir la aplicación. El lanzador directo acepta
`--floor-algorithm original` y `--floor-algorithm optimized`.

Ambas opciones calculan un plano de suelo a partir de la pose 6DoF y la altura
calibrada. La cámara RGB sirve para el visor y la grabación. Optimizado proyecta
las líneas por lotes y decodifica el último cuadro disponible cuando lo usa el
visor o la grabación compuesta. Si el compositor se retrasa, se salta cuadros
intermedios en la vista y el MP4 compuesto. La grabación de la sesión conserva
el MJPEG de entrada.

El algoritmo optimizado descarta poses duplicadas, fuera de orden o con más de
200 ms de antigüedad. Tras una interrupción reinicia el historial de movimiento
y conserva la calibración del suelo.

Para comparar CPU y cadencia, mide 30 s por algoritmo en DEV con la misma cámara,
la misma escena y el visor en el mismo estado. Los JSON incluyen el identificador
del algoritmo, CPU de ANDA, frecuencia de planificación, p95 del tiempo de
planificación y recepción RGB. Las muestras incluyen la antigüedad de pose y el
contador acumulado de paquetes descartados.

---

## 9. Optimizaciones nativas C++/GLES2 y estabilidad VIO en UNO Q

Además de `--floor-algorithm optimized` y V4L2 en Python, la rama incorpora optimizaciones en el puente nativo C++ (`anda_ar_linux`) y el runtime directo para evitar contención de CPU/IMU sin alterar la matemática V0.3.3:

- **Mutex IMU dedicado (`g_imu.mtx`) + callbacks Carina mínimos:** el hilo IMU a 1000 Hz ya no se bloquea con GLES2 ni con la escena JSON, y `pose_cb`/`vsync_cb`/`stereo_cb` permanecen desactivados por defecto (usa `--vio-diag` si necesitas diagnóstico estéreo).
- **UDP pose→core desacoplado a 30 Hz (`--udp-tx-hz 30`):** `anda_ar_linux` mantiene el polling Carina y la predicción de render a 60 Hz en C++, pero envía al núcleo Python a 30 Hz y omite la segunda consulta predictiva cuando no hay líneas visibles.
- **Render GLES2 inteligente y visor limitado (`--dev-fps 6`):** tras 3 frames negros detiene `glClear`/`SDL_GL_SwapWindow` hasta que vuelvan las líneas (anulable con `--always-swap`), el bucle Python usa `select.select()` y el visor web limita la composición a `--dev-fps 6`.
- **Afinidad de CPU (`--pin-cpus`):** asigna núcleos `0-2` a `libcarina_vio.so` + GLES2 y el núcleo `3` al núcleo espacial Python / visor web (`./scripts/anda-unoq run --eco --direct --pin-cpus`).
- **Diagnóstico y reinicio VIO en vivo (`set reset-vio`):** `perf` y el visor web muestran `CPU@...MHz`, `vio_spd` (`pose_speed_mps`) y `vio_drift_suspect`. Si aparece deriva en reposo o tras pérdida de tracking, ejecuta `./scripts/anda-unoq set reset-vio`.

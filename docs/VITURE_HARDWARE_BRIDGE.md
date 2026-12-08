# ANDA VITURE Luma Ultra Hardware Bridge (`development/viture-hardware-bridge`)

Puente nativo en C++ y adaptador modular hacia ROS 2 / **ANDA Fast Pose Provider** para las gafas **VITURE Luma Ultra** (arquitectura **Carina**).

---

## 1. Decision de rama base

- Repositorio: `Miguellunab/ANDA-ROS-AR`
- Rama base elegida: **`development/v0.2.6` (`febf370`)** en el worktree independiente `/home/miguel/Documentos/anda-viture-hardware-bridge` (`development/viture-hardware-bridge`).
- Motivo: `development/v0.2.7` (`/home/miguel/Documentos/anda-v0.2.7`) es un punto de guardado en progreso (`docs/ANDA_V02_7.md`) con pasos pendientes (Pasos 3–7) y sin publicar en remoto. Se conserva intacto junto con el repositorio de Codex (`/home/miguel/Documentos/ROS 2`).

---

## 2. Inventario fisico verificado en el equipo

Equipo host: **ASUSTeK ZenBook UX431DA / UM431DA** (AMD Ryzen 5 3500U, 5.7 GiB RAM utiles, Fedora Linux 44 x86_64).

### Dispositivos USB enumerados (`lsusb` / `sysfs`)

| Dispositivo | VID:PID | Descripcion real | Velocidad USB | Topologia | Driver / Acceso | Propietario en ANDA |
| --- | --- | --- | --- | --- | --- | --- |
| Carina XR | `35ca:1104` | `VITURE Luma Ultra XR GLASSES` (`bcdDevice 0.01`, USB 2.10) | `480 Mbps` (High-Speed) | Hub `1a86:8091` (`1-1.1`) | `none` (Bulk/Interrupt via `libusb` SDK, 7 endpoints: `0x81`, `0x82`, `0x83`, `0x04`, `0x85`, ...) | **Exclusivo puente Carina** |
| Audio / HID | `35ca:1102` | `VITURE Microphone` (`bcdDevice 1.01`, USB 1.10) | `12 Mbps` (Full-Speed) | Hub `1a86:8091` (`1-1.3`) | `snd-usb-audio` + `usbhid` (`hidraw1`, `hidraw2`) | Sistema / botones |
| Camara frontal RGB | `0c45:636b` | `Sonix Technology Co., Ltd. USB 2.0 Camera` | `480 Mbps` (High-Speed) | Hub `1a86:8091` (`1-1.2`) | `uvcvideo` | **Exclusivo Codex (solo enumeracion `sysfs`, NUNCA abierta)** |
| Hub interno gafas | `1a86:8091` | `QinHeng Electronics USB HUB` | `480 Mbps` | Bus 001 Port 001 (`xhci_hcd`) | `hub` | — |

- **Pantalla / Audio HDMI**: `/sys/class/drm/card1-HDMI-A-1` conectado (EDID `VITURE`, `1920x1200` / `1920x1080`) y `ALSA card 0 device 3: HDMI 0 [VITURE]`. El puerto USB-C del UM431DA es solo datos (sin DisplayPort Alt Mode), por lo que la sesion actual usa un adaptador HDMI -> USB-C.

### SDK, dependencias, permisos y arquitecturas

- **SDK oficial instalado (fuera de Git)**: `~/opt/viture-sdk/viture_x86_64/` (`VITURE_XR_Glasses_SDK_for_Linux_x86_64.zip`, **v2.4.3**, licencia propietaria VITURE efectiva noviembre 2026).
- **Headers principales**: `viture_device_carina.h`, `viture_glasses_provider.h`, `viture_protocol_public.h`, `viture_device.h`, `viture_camera_provider.h`, `viture_result.h`, `viture_version.h`, `viture_macros_public.h`, `viture_stat_reporter.h`.
- **Bibliotecas dinamicas (`ldd`)**: `libglasses.so` y `libcarina_vio.so` enlazan contra `libusb-1.0.so.0`, OpenCV 4.2 (`core`, `imgproc`, `imgcodecs`, `calib3d`, `features2d`, `flann`, `video`, `highgui` incluidos en `x86_64/`), `libudev.so.1`, `libstdc++.so.6`, `libc.so.6`. **0 dependencias faltantes** en Fedora 44.
- **Rutas sin cambios globales**: El binario usa `-Wl,--disable-new-dtags -Wl,-rpath,...` y los scripts exportan `LD_LIBRARY_PATH` local, sin editar `/etc/ld.so.conf`.
- **Arquitecturas soportadas**: Compilacion validada en `x86_64`; el SDK oficial documenta soporte Linux `x86_64` y `aarch64` (el `Makefile` y los scripts seleccionan automaticamente `viture_arm64/aarch64` en ARM64).
- **Permisos Linux**: `scripts/70-viture.rules` instalado en `/etc/udev/rules.d/70-viture.rules`, acotado exclusivamente a `idVendor=="35ca"` (`MODE="0660", TAG+="uaccess"`), concediendo `R/W` al usuario sobre `/dev/bus/usb/001/...` sin tocar `0c45:636b`.

---

## 3. Lecturas reales observadas y diagnostico de alimentacion USB

### Datos reales verificados en vivo (`35ca:1104`)

Durante las pruebas iniciales (`--probe` y captura de 5 s en frio):
- **Inicializacion Carina**: exitosa (`device_type = 2`, `XR_DEVICE_TYPE_VITURE_CARINA`).
- **Nombre comercial**: `Luma Ultra`
- **Firmware real consultado via SDK**: `12.0.02.002_20260901`
- **Camaras laterales estereo**:
  - Resolucion real: **`640 x 480`** (8-bit grayscale, `307,200` bytes por imagen).
  - Frecuencia medida: **`25.23 Hz`** en `--probe` (5 frames) y **`19.0 Hz`** en los 2 primeros frames de la captura en frio (`sdk_ts_s = 92.1450 s -> 92.1974 s`, reloj interno de las gafas; `dt = 52.4 ms`).
  - Buffers entregados: **`left0=true, right0=true, left1=false, right1=false`**; diferencia media absoluta `MAD(left0, right0) = 95.62`; capturas PGM reales verificadas (`frame_000_left0.pgm`..`frame_001_right0.pgm`, rango `1..255`, media `84.86..120.69`, `stdev 85.31..91.69`).
  - **Sin mapa de profundidad precalculado**: la interfaz Carina entrega unicamente buffers grayscale crudos, no un mapa de profundidad.

### Limitacion fisica detectada en el equipo (caida USB / xHCI AMD Raven)

1. En las 3 primeras ejecuciones (`t=9562 s`, `9585 s`, `9603 s` en `dmesg`), entre **1.1 s y 1.3 s** despues de iniciar `libcarina_vio.so`, el hub interno `1-1` (`1a86:8091`) cayo con `error -71` (`EPROTO`) y `usb 1-1-port2: attempt power cycle`, desconectando simultaneamente `35ca:1104`, `0c45:636b` y `35ca:1102`.
2. En la prueba en frio (`t=10748 s`..`10753 s`), tras entregar 2 pares estereo reales (`640x480`), el controlador USB del portatil (`xhci_hcd 0000:03:00.3`, `usb1`/`usb2`) dejo de responder al comando `stop endpoint` y el kernel marco **`HC died; cleaning up`**, desactivando `usb1` hasta reconectar en otro puerto/controlador (`0000:03:00.4` / `usb3`/`usb4`) o reiniciar el equipo.

Consecuencias documentadas con honestidad:
1. **Pose 6DoF continua y escala metrica**: **NO validadas todavia.** Durante los ~1.2–4 s antes de la caida USB/xHCI, `get_gl_pose_carina` solo reporto `status=1` (inestable inicial) y `pose_cb_count=1`.
2. **IMU Carina (`XRImuCallback`)**: **Pendiente de verificacion en vivo.** No llego a emitir muestras antes del fallo USB/xHCI, por lo que su frecuencia efectiva y unidades exactas (`m/s^2` vs `g`, `rad/s` vs `deg/s`) deben comprobarse cuando el enlace USB sea estable (`accel_scale` y `gyro_scale` son parametrizables en `config/viture_bridge.yaml`).
3. **Coordinacion con Codex**: No se forzaron reinicios globales de bus ni de controladores PCI/USB para no interferir con la sesion activa.

**Como resolver el bloqueo USB/xHCI antes de las pruebas fisicas:**
- **Si `0000:03:00.3` quedo caido (`HC died`)**: reiniciar el portatil o cambiar de puerto USB hacia el segundo controlador (`0000:03:00.4`, buses `usb3`/`usb4`), que incluye el puerto USB-C 3.2 Gen 1.
- **Opcion A (con video HDMI + datos)**: si el adaptador HDMI -> USB-C dispone de entrada de alimentacion PD externa, conectarle un cargador USB-C PD adecuado (evitando alimentar pantalla + VIO + camaras desde un solo USB-A de 500 mA) y usar el puerto USB del segundo controlador (`0000:03:00.4`).
- **Opcion B (prueba de sensores sin imagen, coordinada con Codex)**: conectar las gafas directamente al puerto USB-C 3.2 Gen 1 del ZenBook UM431DA (sin video HDMI) y ejecutar `./scripts/viture-diag` y `./scripts/viture-monitor`.

---

## 4. Arquitectura de coordenadas, timestamps y puente ROS 2

### Marcos de coordenadas y transformaciones

1. **`viture_gl` (SDK Carina `get_gl_pose_carina`)**: mano derecha, `+X` derecha, `+Y` arriba, `+Z` atras. Pose `[px, py, pz, qw, qx, qy, qz]`.
2. **`viture_odom` / `viture_glasses_link` (ROS REP-103)**: mano derecha, `+X` adelante, `+Y` izquierda, `+Z` arriba.
   - Posicion: `(x_ros, y_ros, z_ros) = (-z_gl, -x_gl, y_gl)`.
   - Orientacion: cambio de base propio ($\det C = +1$): `q_ros(xyzw) = (-qz_gl, -qx_gl, qy_gl, qw_gl)`.
3. **`viture_rgb_optical_frame` (camara frontal RGB de Codex)**: `+X` derecha, `+Y` abajo, `+Z` adelante.
   - Separada explicitamente mediante `/tf_static` configurable (`rgb_extrinsic_xyz`, `rgb_extrinsic_xyzw = [-0.5, 0.5, -0.5, 0.5]`, `rgb_extrinsic_calibrated: false` por defecto). Nunca se confunde la pose de las gafas con la de la camara frontal.
4. **Separacion de estados**:
   - **Orientacion de cabeza**: cuaternion + YPR diagnostico (`Yaw/Pitch/Roll`).
   - **Posicion espacial**: `(ros_x, ros_y, ros_z)` unicamente cuando `dof == 6` y `status == 0`.
   - **Rumbo de marcha (`WalkingHeadingEstimator`)**: se actualiza solo cuando hay desplazamiento horizontal `>= 0.12 m`; en reposo reporta `ESTACIONARIO`.

### Arquitectura Host -> Podman ROS 2 (sin conflictos USB)

```text
[Host Fedora]                              [ROS 2 Jazzy (Host o Podman --network=host)]
35ca:1104 (USB)                            anda_viture_bridge (viture_bridge_node)
   └─> viture_carina_bridge --mode stream ──(UDP 127.0.0.1:19735 JSONL)──>
       - 6DoF poll + callbacks IMU/Stereo                                 ├─ /viture/pose (PoseStamped)
       - Timestamps SDK + CLOCK_MONOTONIC                                 ├─ /viture/odom (Odometry)
       - Grabacion CSV directa                                            ├─ /viture/imu (Imu)
                                                                          ├─ /viture/status (String JSON)
                                                                          ├─ /diagnostics (DiagnosticArray)
                                                                          └─ /tf y /tf_static
```

Tambien incluye `anda_viture_bridge/fast_pose_adapter.py` conectado a `anda_ar_v02/pose_provider.py` (`GyroPoseProvider`) para prediccion causal y proyeccion con brazo de palanca.

---

## 5. Comandos exactos de ejecucion

```bash
# 1. Diagnostico seguro y mapa de controladores USB xHCI (03:00.3 vs 03:00.4)
./scripts/viture-diag --no-probe
./scripts/viture-usb-map --watch

# 2. Compilar herramientas nativas (solo 1-2 hilos para cuidar RAM)
make -C native/viture_bridge -j2

# 3. Modo ANDA ECO exclusivo 6DoF (15 s, brillo=0, sin camaras ni callbacks extra; ver docs/ANDA_ECO_Y_DIAGNOSTICO_USB.md)
./scripts/viture-6dof-eco --dof 6 --duration 15 --record-csv .viture-captures/eco_6dof_pose.csv

# 4. Monitor completo en tiempo real + grabacion CSV (Benchmark 01 / pruebas fisicas)
./scripts/viture-monitor
./scripts/viture-monitor --dof 3          # Prueba alternativa en 3DoF
./scripts/viture-monitor --no-stereo-cb   # Aislamiento sin callback estereo

# 4. Grabar Benchmark 01 / sesion CSV con timestamps originales y de recepcion
./scripts/viture-monitor --duration 15 --record-csv .viture-captures/benchmark_01

# 5. Analizar cualquier sesion CSV grabada
python3 scripts/viture-analyze-csv.py .viture-captures/benchmark_01_pose.csv \
  --imu .viture-captures/benchmark_01_imu.csv

# 6. Stream UDP hacia ROS 2 (en host Fedora) + nodo ROS 2 (en Podman --network=host)
./scripts/viture-stream
# En otra terminal (cuando se integre en ejecucion ROS 2):
podman run --rm --network=host -v "$(pwd):/workspace:Z" localhost/anda-ros-ar:jazzy-portability \
  bash -ec 'source /opt/ros/jazzy/setup.bash && source /workspace/install/local_setup.bash && ros2 launch anda_viture_bridge viture_bridge.launch.py'
```

---

## 6. Protocolo de pruebas fisicas (para ejecutar tras estabilizar alimentacion USB)

Ejecuta estas 6 pruebas breves en secuencia y analiza cada CSV con `viture-analyze-csv.py`:

1. **Gafas completamente quietas (15 s sobre mesa o soporte)**
   ```bash
   ./scripts/viture-monitor --duration 15 --record-csv .viture-captures/t1_quietas
   python3 scripts/viture-analyze-csv.py .viture-captures/t1_quietas_pose.csv --imu .viture-captures/t1_quietas_imu.csv
   ```
   *Mide*: deriva de posicion/yaw en reposo, `std(XYZ)`, `|a|` medio de IMU (confirmar `~9.81 m/s^2` vs `~1.0 g`) y ruido de giroscopio.
2. **Giro de cabeza horizontal (izquierda -> centro -> derecha -> centro, 10 s)**
   ```bash
   ./scripts/viture-monitor --duration 10 --record-csv .viture-captures/t2_yaw
   python3 scripts/viture-analyze-csv.py .viture-captures/t2_yaw_pose.csv --imu .viture-captures/t2_yaw_imu.csv
   ```
   *Verifica*: signo `+Yaw` al girar a la izquierda y que `WalkingHeadingEstimator` permanezca estacionario.
3. **Mirar hacia abajo y arriba (10 s)**
   ```bash
   ./scripts/viture-monitor --duration 10 --record-csv .viture-captures/t3_pitch
   python3 scripts/viture-analyze-csv.py .viture-captures/t3_pitch_pose.csv --imu .viture-captures/t3_pitch_imu.csv
   ```
   *Verifica*: signo `+Pitch` al bajar la cabeza y estabilidad respecto a gravedad.
4. **Desplazamiento recto de distancia conocida (ej. 2.00 m medidos con cinta)**
   ```bash
   ./scripts/viture-monitor --recenter-on-start --duration 12 --record-csv .viture-captures/t4_recto_2m
   python3 scripts/viture-analyze-csv.py .viture-captures/t4_recto_2m_pose.csv --expected-distance-m 2.0
   ```
   *Mide*: `scale_ratio_net` y `scale_error_pct` para validar si el 6DoF es metrico.
5. **Giro en el sitio de aproximadamente 90 deg a la izquierda**
   ```bash
   ./scripts/viture-monitor --recenter-on-start --duration 10 --record-csv .viture-captures/t5_giro_90
   python3 scripts/viture-analyze-csv.py .viture-captures/t5_giro_90_pose.csv --expected-yaw-deg 90.0
   ```
6. **Recorrido de ida y regreso exacto al punto inicial (cierre de lazo)**
   ```bash
   ./scripts/viture-monitor --recenter-on-start --duration 20 --record-csv .viture-captures/t6_regreso
   python3 scripts/viture-analyze-csv.py .viture-captures/t6_regreso_pose.csv
   ```
   *Mide*: `net_displacement_m` (error de cierre de lazo al volver al punto inicial) y muestras `unstable`/`error`.

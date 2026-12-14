# Contrato de Datos: Puente VITURE Carina <-> Pipeline RGB de Codex

Este documento fija la frontera de hardware y el contrato de datos entre el puente Carina (`development/viture-hardware-bridge`) y el pipeline de camara frontal RGB / salida visual desarrollado por Codex.

## 1. Propiedad exclusiva de interfaces fisicas

| Recurso fisico | Propietario | Regla estricta |
| --- | --- | --- |
| `35ca:1104` (Carina 6DoF / IMU / camaras laterales) | Puente Carina (`anda_viture_bridge`) | Codex no abre ni reinicia `35ca:1104` |
| `0c45:636b` (Camara RGB frontal UVC `/dev/video*`) | Codex | Puente Carina solo enumera en `sysfs`; nunca abre `/dev/video*` ni descarga `uvcvideo` |
| `HDMI-A-1` / salida grafica / audio HDMI | Codex / Sistema | Puente Carina no modifica X11/Wayland/DRM ni resolucion |

## 2. Topicos ROS 2 publicados por `anda_viture_bridge`

| Topico | Tipo ROS 2 | Frame ID | Contenido |
| --- | --- | --- | --- |
| `/viture/pose` | `geometry_msgs/msg/PoseStamped` | `viture_odom` | Pose corporal de las gafas en ROS REP-103 (`+X` adel, `+Y` izq, `+Z` arr) |
| `/viture/odom` | `nav_msgs/msg/Odometry` | `viture_odom` -> `viture_glasses_link` | Odometria 6DoF de `viture_glasses_link` |
| `/viture/imu` | `sensor_msgs/msg/Imu` | `viture_imu_link` | Acelerometro y giroscopio Carina re-ejados a ROS REP-103 |
| `/viture/status` | `std_msgs/msg/String` | — | JSON con `connected`, `age_s`, `rgb_extrinsic_calibrated`, frecuencias y versiones |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | — | Estado hardware `35ca:1104` (cuando `diagnostic_msgs` esta disponible) |
| `/tf` | `tf2_msgs/msg/TFMessage` | `viture_odom` -> `viture_glasses_link` | Transformada dinamica de la cabeza |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | `viture_glasses_link` -> `viture_imu_link`, `viture_glasses_link` -> `viture_rgb_optical_frame` | Extrinsecas estaticas configurables |

> **Nota sobre compatibilidad**: Los topicos `/viture/pose` (`PoseStamped`) y `/viture/imu` (`Imu`) mantienen compatibilidad directa con el contrato de `anda-replay-lab`.

## 3. Convencion de extrinseca (Gafas vs Camara RGB Frontal)

- `viture_glasses_link` representa el origen de tracking Carina.
- `viture_rgb_optical_frame` representa la camara UVC frontal (`0c45:636b`) en convencion optica (`+X` derecha, `+Y` abajo, `+Z` adelante).
- Por defecto, `rgb_extrinsic_xyz: [0.0, 0.0, 0.0]`, `rgb_extrinsic_xyzw: [-0.5, 0.5, -0.5, 0.5]` y `rgb_extrinsic_calibrated: false`. Una vez medido el offset fisico entre el centro Carina y el lente RGB frontal, basta actualizar `config/viture_bridge.yaml` sin cambiar codigo.

## 4. Esquema de cable UDP JSONL (Host -> Podman `--network=host`)

Puerto por defecto: `127.0.0.1:19735` (una linea JSON por datagrama):

- `meta`: `{"type":"meta","sdk_version":"2.4.3","market_name":"Luma Ultra","firmware_version":"...","dof":6}`
- `pose`: `{"type":"pose","seq":N,"sdk_ts_s":...,"recv_mono_ns":...,"recv_wall_ns":...,"rc":0,"status":0,"dof":6,"pos_gl":[...],"quat_gl_wxyz":[...],"pos_ros":[...],"quat_ros_xyzw":[...],"ypr_deg":[yaw,pitch,roll],"poll_hz":...,"pose_cb_hz":...}`
- `imu`: `{"type":"imu","seq":N,"sdk_ts_s":...,"recv_mono_ns":...,"recv_wall_ns":...,"accel":[ax,ay,az],"gyro":[gx,gy,gz],"hz":...}`
- `status`: `{"type":"status","recv_mono_ns":...,"connected":true,"stereo_seq":...,"stereo_w":640,"stereo_h":480,"stereo_hz":...,"imu_hz":...,"vsync_hz":...,"poll_hz":...}`

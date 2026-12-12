# ANDA VIO experimental

OpenVINS (`6948812`, **GPL-3.0**) con visión estéreo decimada y pose causal a ritmo de IMU (200 Hz). Funciona offline y en tiempo real con un simulador de dispositivo; no está integrado en ANDA ni validado con las VITURE.

## Usar

Requiere las imágenes y datasets de [vio_lab](../vio_lab/README.md).

```bash
cd research/anda_vio
podman build -t localhost/anda-vio:exp .
V="$HOME/Documentos/ANDA ROS AR/Cache/vio"
./run.py tumvi "$V/datasets/dataset-room1_512_16" "$V/anda-vio/demo"            # perfil eco
"$V/metrics-env/bin/python" evaluate.py "$V/datasets/dataset-room1_512_16" "$V/anda-vio/demo"
```

Perfiles: `original` (config upstream, todas las imágenes), `eco` (10 Hz), `min` (6,7 Hz). Parámetros `clave=valor`: `stride`, `latency_ms` (30), `smooth_ms`, `smooth_rot_ms`, `min_support`, `blackout_s`, `blackout_len`, o claves del YAML de OpenVINS.

`eco` = 150 puntos, 25 SLAM, 20 MSCKF, 8 clones, inicialización dinámica, una imagen de cada dos. La corrección visual de posición se reparte con constante de 100 ms; la de rotación se aplica directa (suavizarla aumentaba la inclinación). La columna `valid` se apaga sin soporte visual o sin visión en 0,5 s; con `valid=0` las gafas deben mostrar negro.

## En tiempo real

```
anda_sim (grabación al ritmo del sensor) --paquetes--> anda_engine --JSON--> live.py (visor o banco)
```

```bash
cd research/anda_vio
podman build -t localhost/anda-vio:exp .
V="$HOME/Documentos/ANDA ROS AR/Cache/vio"; PY="$V/metrics-env/bin/python"   # en el anfitrión
$PY live.py serve "$V/datasets/MH_01_easy"                                  # http://127.0.0.1:8765
$PY live.py bench "$V/datasets/dataset-room1_512_16" "$V/runs/mi-corrida" --core 2 fault=dark@50:5
```

- **Motor** (`engine.cpp`): paquetes de `stream.h` por stdin; hilo visual (OpenVINS a 10 Hz) separado del que propaga y publica la pose a 200 Hz. Estados `INIT`, `TRACKING`, `COASTING` (sin visión fiable: `valid=0`), `NO_CALIB`. Reinicia el estimador tras 8 s sin seguimiento, velocidad mayor de 4 m/s o un hueco de IMU mayor de 0,1 s; cada reinicio sube la época `e`, porque cambia el marco del mundo.
- **Simulador** (`sim.cpp`): EuRoC, TUM-VI o export ANDA. Fallos `dark`, `nocam`, `noimu`, `unplug`, por argumento (`fault=tipo@inicio:duración`) o con los botones del visor.
- **Visor**: cámara con líneas ancladas, vista de las gafas (negra sin seguimiento), trayectoria, orientación y métricas. Las líneas suponen suelo plano a 1,4 m bajo la cámara (ajustable): no hay detección de suelo. Se re-anclan al cambiar de época o tras 2 s sin seguimiento.
- **Error de línea**: ángulo entre dónde se dibuja un punto del suelo anclado 2 m delante y dónde debería verse según la referencia. No depende de alinear trayectorias.

### Resultados en vivo (12 dic 2026, Ryzen 7 5700, motor fijado a un núcleo)

| | TUM-VI room1 | EuRoC MH_01 |
|---|---:|---:|
| Pose / visión (Hz) | 199 / 10,5 | 200 / 10,1 |
| Latencia IMU→pose p50 / p99 / máx (ms) | 0,02 / 2,9 / 4,2 | 0,03 / 2,9 / 3,9 |
| CPU del motor (% de un núcleo, media) | 11–12 | 9,6 |
| Memoria máxima (MiB) | 122 | 128 |
| ATE (m) | 0,044–0,053 | 0,095–0,119 |
| Error de línea p50 / p95 (grados) | 1,0–1,9 / 2,9–3,5 | 1,7–2,2 / 3,9–4,4 |

Los rangos son dos corridas completas: la inicialización no es determinista.

Con los cinco fallos (oscuridad de 1 y 5 s, sin cámaras 2 s, desconexión de 3 s, hueco de IMU de 1 s):

| Espera antes de reiniciar | Reinicios TUM / EuRoC | Vuelta tras 5 s a oscuras, TUM / EuRoC (s desde que hay imagen) | Error de línea p95, TUM / EuRoC (grados) |
|---|---:|---:|---:|
| 3 s | 3 / 3 | 4,2 / 3,1 | 3,0 / 4,7 |
| **8 s** (por defecto) | 2 / 2 | 0,6 / 1,2 | 2,3 / 3,0 |

Tras oscuridad de 1 s o 2 s sin cámaras vuelve solo en 0,1–1,2 s. Tras desconectar o perder IMU hay que inicializar de nuevo: unos 3,5 s en EuRoC y 4–11 s en TUM, donde necesita movimiento.

**Podman y latencia:** el contenedor se lanza con `--log-driver none`. Con el registro por defecto (journald) la salida se frenaba a ratos: p99 de 120–240 ms y picos de 1,6 s.

`TEST_01` entra por el mismo protocolo (985 Hz de IMU, 243 pares, ninguno descartado, 1 % de CPU) y el visor muestra la imagen y la pose del SDK como referencia. No calcula pose: falta la calibración de la unidad.

### Hacia el UNO Q

El motor es C++ con entrada por stdin y sin ROS. Falta compilarlo en aarch64 y medirlo en la placa (las cifras de x86 no sirven para los A53), un puente del SDK VITURE que emita `stream.h` con `sent_ns` a la llegada, y la calibración por unidad en formato Kalibr.

## v2: mapa local y relocalización (12 dic 2026, experimental)

`live.py` usa por defecto el perfil `v2` (imagen `localhost/anda-vio:v2`, `reloc=1 reloc_rinf=100`). La versión anterior sigue disponible con `--profile v1` (imagen `:exp`). Con las claves v2 apagadas el motor nuevo reproduce v1.

- **Relocalización** (`relocal.h`): keyframes cada 0,4 m o 20° con ORB de la cámara izquierda triangulados con la derecha. Al volver a una zona (pasados 3 s), proyecta sus puntos con la pose predicha, los empareja en una ventana de 24 px y PnP-RANSAC selecciona inliers. Un ajuste ponderado de 4 GDL (guiñada y traslación; la gravedad ya fija la inclinación) alimenta un Kalman sobre la corrección VIO → mundo. La corrección se muestra suavizada (500 ms).
- **Otras claves del motor** (apagadas por defecto, neutras en las pruebas): `warm_init`, `tilt_sigma_deg`, `hold_still`, `smooth_rot_ms`, `jump_deg`, `still_vel`, `vision_hz_fast`, `reloc_rate_dps`.
- **Métricas** (`anchor_metrics.py`): cada segundo se ancla un punto del suelo a 2 m y se mide su error angular 1, 3, 10 y 30 s después (`a1`…`a30`), además del temblor y la deriva de pie. `sweep.py` lanza barridos en paralelo y resume en `Cache/vio/runs/v2/<barrido>/summary.md`.

Resultados (Ryzen, simulador a ×3, una corrida por celda; el ruido entre corridas es de ±0,05–0,1°):

| | a1 (°) | a3 (°) | a10 (°) | a30 (°) | ATE (m) | CPU (% núcleo) |
|---|---:|---:|---:|---:|---:|---:|
| v1, media room1/3/5 + MH01 | 0,37 | 0,48 | 0,82 | 1,55 | 0,096 | 13,5 |
| v2, ídem | 0,39 | 0,54 | 0,70 | 0,96 | 0,058 | 16,8 |
| v2, solo salas TUM-VI | 0,40 | 0,52 | 0,57 | 0,71 | 0,034 | 17,7 |
| v2, MH01 | 0,38 | 0,62 | 1,07 | 1,72 | 0,129 | 13,9 |

En las salas, v2 reduce a la mitad la deriva del anclaje a 30 s y el ATE en dos tercios. En MH01 (dron, nave grande, puntos lejanos) no mejora y el ATE empeora. A 3 s v2 queda algo peor: las correcciones aún se notan. room2 se reservó como validación y no está medida con v2.

## Resultados offline (12 dic 2026, Ryzen 7 5700, `--cpus 1`)

CPU del estimador = visión + IMU/predicción, sin decodificar PNG; % de un núcleo en tiempo real, media de 3 corridas. Precisión de `original`/`eco`/`min` en el tramo válido común (EuRoC: desde ~45 s).

| | Perfil | CPU % | Visión (Hz) | 1.ª pose válida (s) | ATE (m) | Orientación (°) | Inclinación (°) | Deriva 1 s p95 (m) | Salto máx. (mm) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| TUM-VI room1 | original | 22,2 | 19,1 | 7,5 | 0,046 | 1,42 | 0,27 | 0,036 | 8,7 |
| | eco | 10,8 | 9,5 | 6,7 | 0,044 | 1,55 | 0,37 | 0,047 | 11,5 |
| | min | 9,9 | 6,4 | 6,8 | 0,058 | 1,57 | 0,36 | 0,051 | 10,1 |
| EuRoC MH_01 | original | 17,7 | 15,1 | 45,1 | 0,090 | 1,97 | 0,40 | 0,051 | 42,1 |
| | eco | 7,6 | 9,9 | 2,5 | 0,082 | 1,44 | 0,21 | 0,065 | 9,1 |
| | min | 5,6 | 6,6 | 2,6 | 0,087 | 1,41 | 0,21 | 0,064 | 9,2 |

En EuRoC completo (desde la primera pose) `eco` da ATE 0,110–0,119 m: el arranque dinámico usa Ceres multihilo con límite de tiempo y no es determinista.

CPU total del proceso con decodificación (s), comparable con Basalt a 1 CPU: TUM-VI Basalt 53 / original 48 / eco 23; EuRoC Basalt 89 / original 46 / eco 20. Basalt procesa todas las imágenes.

Apagón (imágenes negras desde t=80 s, `eco`): `valid` cae a los 0,44–0,63 s y vuelve 0,5–1,1 s después de recuperar imagen. Error respecto al marco previo (mediana): tras 2 s, 4,5–4,7 cm; tras 5 s, 9 cm (TUM) y 19 cm (EuRoC), frente a 3–6 cm sin apagón. **Tras una pérdida larga hay que volver a confirmar el suelo.**

## Límites

- Las cifras son de x86; no extrapolan al UNO Q. `update` p95 llega a 22 ms aquí, y la latencia simulada es 30 ms: con 100 ms el ATE de EuRoC sube a 0,15 m.
- `smooth_ms` reduce el salto máximo (30→12 mm TUM, 64→9 mm EuRoC) a cambio de saltos típicos algo mayores en TUM (p99 3,7→6,4 mm).
- El umbral `min_support=4` se ajustó sobre estas dos secuencias; el apagón es la única pérdida probada.
- Falta: calibración VITURE por unidad, puente con el dispositivo real, detección del plano del suelo y medición en el hardware.

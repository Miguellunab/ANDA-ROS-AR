# ANDA VIO

Odometría visual-inercial estéreo propia para ANDA, sin ROS, con pose a ritmo de IMU (200 Hz), capa de mapa con relocalización y mundo persistente. Corre offline, en tiempo real con un simulador de dispositivo y, compilada para ARM64, en el Arduino UNO Q. Desde el 14 dic está medida en el UNO Q con las VITURE e integrada de forma **experimental** en `anda_ar_linux` (`--pose-source lite`): [resultados](results/2026-12-14/LEEME.md). Sin validación métrica ni recorrido caminando.

## Estado consolidado (13 dic 2026)

- **Candidato principal: ANDA VIO Lite** (`--profile lite`, `backend=1`): estimador propio de `lite_vio.h` (código propio sobre Eigen y OpenCV) con la capa de mapa de v3. Es el perfil por defecto de `live.py` y de los scripts de la placa.
- **Alternativa intercambiable: OpenVINS** con la misma capa de mapa (`--profile v3`, o `unoq` con las optimizaciones de Sonnet; en la placa `PROFILE=openvins` / `--profile openvins`). Mismo binario, mismo protocolo y misma salida.
- **Pruebas físicas:** guía paso a paso en [docs/PRUEBAS_UNOQ_VITURE.md](../../docs/PRUEBAS_UNOQ_VITURE.md). Paquete ARM64 y flujo de banco en [dist/](dist/LEEME.md) (Git LFS).

| Pieza | Archivo |
|---|---|
| Motor (hilos IMU/visión, estados, reinicios, salida JSON) | `engine.cpp`, protocolo `stream.h` |
| Estimador Lite | `lite_vio.h` |
| Capa de mapa (relocalización, consenso, mundo persistente) | `relocal.h` |
| Simulador de dispositivo, visor y banco | `sim.cpp`, `live.py`, `viewer.html`, `sweep.py`, `anchor_metrics.py` |
| Placa y VITURE | `unoq/`: build cruzada, banco, puente RAW, `anda_calib`, `rig_to_kalibr.py`, `carina_check.sh`, `run_live.sh`, `loop_check.py` |

### Cambios de la consolidación

1. **Fusión** de Lite (`agent/claude/vio-lite`, 34e51ba) y del perfil unoq de Sonnet (`agent/claude/vio-unoq`, cf6d609): Hamming con popcount, constantes del bucle de IMU, `sync=1`, `imu_hz`, máscara reutilizada, parche de OpenVINS sin visualización ROS y build cruzada para el A53 con LTO y PGO. Una sola imagen x86 (`Containerfile`, `:lite`) para todos los perfiles.
2. **Reinicio en movimiento** (`lite_vi=1`): si al arrancar hay movimiento claro (≥ 0,3 m/s o ≥ 30 °/s), la estéreo del primer cuadro da puntos 3D, PnP da la pose de los siguientes ~0,45 s y una alineación lineal con el giróscopo y la doble integral del acelerómetro estima velocidad y gravedad (`p_k = v0·t − ½·g·t² + α_k`, como VINS-Mono pero sin escala). Comprueba que el giro visual cuadre con el giróscopo, que |g| ≈ 9,81 y el residuo. Quieto o despacio se usa el arranque anterior. Tras un reinicio parte de los sesgos del último estado sano (`lite_prior=1`).
3. **Poses dudosas** (`lite_suspect=1`): tres cuadros seguidos con la mayoría de medidas rechazadas o sin apoyo apagan la salida (`valid=0`); sesgos fuera de rango o velocidad sin observar reinician el estimador al momento. Eventos `{"k":"i"}` (modo de arranque y velocidad) y `{"k":"b"}` (motivo); NIS medio y contadores en la línea `end`.
4. **Herramientas VITURE**: `anda_calib info|imucam`, `rig_to_kalibr.py`, `carina_check.sh`, `run_live.sh`, `loop_check.py`; el puente acepta `--acc-scale`, `--gyro-scale` y `--gyro-first`.

### Resultados (x86, no son cifras del UNO Q)

Ryzen 7 5700, simulador ×2, 4 corridas en paralelo con un núcleo cada una, **2 repeticiones**; media de room1/2/3/5 y MH01, más room2 y MH01 con los cinco fallos. Barridos en `Cache/vio/runs/final/{base,vi5,abl}`.

| | a3 (°) | a10 (°) | a10 p95 (°) | ATE (m) | 1.ª pose (s) | válida (%) | reinicios | mundo recuperado (%) | CPU (% núcleo) | act. p95 (ms) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Lite fusionado (antes) | 0,526 | 0,767 | 2,01 | 0,046 | 0,67 | 98,2 | 0,71 | 65,3 | 4,4 | 4,8 |
| **Lite consolidado** | 0,535 | 0,713 | 2,13 | 0,047 | 0,74 | 97,7 | **0,57** | **68,3** | 4,3 | 4,7 |
| sin arranque en movimiento | 0,516 | 0,722 | 1,96 | 0,047 | 0,69 | 97,7 | 0,93 | 64,1 | 4,5 | 4,6 |

- **room2 con fallos** (caminando a 1,15 m/s y girando 40–60 °/s al reconectar): 3 → 2 reinicios (el mínimo: desconexión y pérdida de IMU obligan) y el mundo vuelve en el 71,4 % de las pérdidas frente al 62,5 %. Los dos arranques estiman 1,08–1,12 m/s. Sin el arranque en movimiento: 4,5 reinicios y 59 %. Este resultado se repitió en todas las variantes probadas.
- a3, a10, ATE y CPU no cambian más allá del ruido entre corridas (±0,05–0,1°). MH01 sigue siendo la secuencia más débil (a10 ≈ 1,1°; relocalización global que no engancha en la nave).
- La detección de poses dudosas apaga ~0,5 % del tiempo en secuencias limpias y baja el ATE de las poses válidas (0,045 → 0,042 m en la ablación). No ha producido reinicios espurios tras subir el límite de sesgo de giróscopo a 0,3 rad/s (EuRoC tiene ~0,1 rad/s reales).
- `anda_calib imucam` sobre 40 s de room1 recupera la rotación IMU–cámara de TUM-VI con ~0,5° y desfase 0 (el dataset está sincronizado por hardware).
- **ARM64**: el paquete final (PGO con Lite y OpenVINS) ejecutado bajo qemu sobre el flujo de banco da lo mismo que x86 (a3 0,572 frente a 0,574°, a10 1,31 frente a 1,30°, mismas actualizaciones y primera pose). Bajo emulación Lite gastó 29 s de CPU para 40 s de datos y OpenVINS 71 s: proporción orientativa, **no** es una medida del A53.

Probado y descartado en esta ronda: alineación en movimiento también a baja velocidad (en MH01, quieto pero con vibración, empeoraba el arranque); límite de sesgo de 0,1 rad/s (reinicios espurios en EuRoC); reiniciar por 15 cuadros sin apoyo (reiniciaba durante 5 s de oscuridad, de la que el filtro vuelve solo); `lost_reset_s=3` (más reinicios y peor retorno del mundo en MH01).

Pendiente: medir en el A53 (coste, cuadros perdidos, temperatura), puente con las gafas reales, calibración de la unidad, escenas dinámicas y cambios de luz, y eliminar la dependencia de OpenVINS para leer la calibración en el perfil Lite.

## Historia

Las secciones siguientes documentan, en orden, cómo se llegó aquí. Las cifras de cada una son de su momento.

## v1: OpenVINS con salida causal (12 dic 2026)

OpenVINS (`6948812`, **GPL-3.0**) con visión estéreo decimada y pose causal a ritmo de IMU (200 Hz).

## Usar

Requiere las imágenes y datasets de [vio_lab](../vio_lab/README.md).

```bash
cd research/anda_vio
podman build -t localhost/anda-vio:exp .
V="$HOME/Documentos/ANDA ROS AR/Cache/vio"
./run.py tumvi "$V/datasets/dataset-room1_512_16" "$V/runs/v1/demo"            # perfil eco
"$V/metrics-env/bin/python" evaluate.py "$V/datasets/dataset-room1_512_16" "$V/runs/v1/demo"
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

## v2: mapa local y relocalización (12 dic 2026, experimental; referencia)

El perfil `v2` usa la imagen `localhost/anda-vio:v2` con `reloc=1 reloc_rinf=100`. La versión anterior sigue disponible con `--profile v1` (imagen `:exp`). Con las claves v2 apagadas el motor nuevo reproduce v1.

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

## v3: odometría inmediata + mapa con consenso (13 dic 2026)

`live.py` usa por defecto `--profile v3` (construir con `podman build -t localhost/anda-vio:v3 .`; imagen `localhost/anda-vio:v3`, `reloc=1 reloc_v3=1 keep_map=1 mask=1 reloc_rinf=30`). v1 (`:exp`) y v2 (`:v2`) siguen como referencias con `--profile v1|v2`; con las claves v3 apagadas el motor reproduce v2.

Diagnóstico de v2: aplicaba ~3 correcciones por segundo, cada una de una sola medida (discrepancia mediana 0,48°), e interpolaba la guiñada alrededor del origen del mundo, lo que desplazaba temporalmente las líneas lejos de él. v3 separa las capas:

- **Capa inmediata**: la odometría de v1 a 200 Hz, sin cambios.
- **Capa de mapa** (`relocal.h`): las medidas de relocalización se agrupan en lotes de ~1 s. Solo corrige lo que respaldan al menos dos medidas coherentes con la mediana, y cada keyframe cuenta una vez porque sus medidas comparten error. Las discrepancias grandes que confirman varias zonas del mapa se aplican enteras (re-enganche). Con el mapa enganchado y coherente se consulta a 1 Hz.
- **Aplicación perceptiva** (`mask=1`): la diferencia entre la corrección del mapa y la mostrada se expresa alrededor del usuario y se aplica a 0,15°/s + 8 % del giro de cabeza (5 mm/s + 5 % de la velocidad lineal). Con la cabeza quieta casi no se mueve el mundo; un salto mayor de 3° o 30 cm se muestra con 0,15 s en negro.
- **Mapa persistente** (`keep_map=1`): tras un reinicio del estimador el mapa se conserva. Una relocalización global (ORB contra todos los keyframes, PnP-RANSAC, la inclinación debe cuadrar con la gravedad y dos candidatos coherentes) devuelve la pose al mundo anterior: `e` vuelve a su valor y el visor restaura las líneas. Si en 12 s de seguimiento no aparece, se abandona el mapa.
- **Higiene del mapa**: un punto que deja de emparejarse estando en imagen (5 fallos, casi ningún acierto) se ignora, lo que cubre objetos movidos. Al llenarse el mapa se elimina el keyframe más redundante, no el más antiguo.
- **Salida**: `e` = mundo, `rs` = reinicios, `lk` = enganchado al mapa (corrección confirmada en los últimos 2,5 s), `cf` = incertidumbre de la corrección vista a 2 m (grados).

Resultados (Ryzen, simulador ×3, 4 corridas en paralelo con un núcleo cada una, **2 repeticiones**). Media de room1/3/5 y MH01 (desarrollo) más room2 (independiente, nunca usada para ajustar):

| | a3 (°) | a10 (°) | a30 (°) | ATE (m) | CPU (% núcleo) |
|---|---:|---:|---:|---:|---:|
| v1 | 0,475 | 0,773 | 1,60 | 0,092 | 11,8 |
| v2 | 0,522 | 0,657 | 0,867 | 0,056 | 14,5 |
| **v3** | **0,486** | **0,653** | **0,859** | **0,056** | **13,3** |
| v3 sin `mask` (suavizado de v2) | 0,521 | 0,704 | 0,893 | 0,055 | 13,1 |

En room2 sola: v3 a3 0,44 / a30 0,53, v2 0,40 / 0,50, v1 0,46 / 2,16. Con los cinco fallos en room2, el mundo vuelve tras el 73 % de las pérdidas (v1 y v2: 60 %); tras desconectar, el estimador nuevo se engancha al mapa en <1 s desde que sigue. En MH01 con fallos la relocalización global no engancha (nave grande, puntos lejanos): abandona el mapa y se comporta como v1.

Probado y descartado: actualización robusta en vez de re-enganche (`robust=1`, sin mejora clara), odometría más ligera (sin calibración de intrínsecos y 15 puntos SLAM: −0,6 puntos de CPU, peor en room2) y arranque en caliente tras reinicio (`warm_init=3`, peor a3/a10). Barridos en `Cache/vio/runs/v3/{cmp1,lean,ablate}`; `sweep.py` acepta `nombre@perfil:clave=valor` y añade `slip` (velocidad aparente del anclaje con la cabeza casi quieta) y `ret` (error de un anclaje anterior a una pérdida cuando vuelve su mundo).

Pendiente: tras «Desconectar 3 s» en el visor hubo dos reinicios seguidos en vez de uno (en el banco, uno). La relocalización global no se ha probado con cambios de iluminación ni escenas dinámicas reales. Sigue faltando el puente VITURE → `stream.h`, la calibración por unidad y la medida en el UNO Q.

## Lite: estimador ligero con la capa de mapa de v3 (13 dic 2026, experimental)

`--profile lite` (imagen `localhost/anda-vio:lite`, `podman build -t localhost/anda-vio:lite .`) usa el mismo motor, protocolo, salida y capa de mapa que v3, pero cambia OpenVINS por `lite_vio.h` en la odometría (`backend=1`). `backend=0` (por defecto) conserva el camino de OpenVINS, así que v3 se reproduce igual que antes..

**Estimador** (`lite_vio.h`, unas 600 líneas, solo Eigen y OpenCV):

- Filtro de Kalman de error con 15 estados de IMU (θ, p, v, bg, ba) y hasta 3 clones de pose de keyframe que hacen de anclas: como máximo 33 estados. OpenVINS eco lleva unos 140 (8 clones, 25 puntos SLAM y calibración en línea).
- Landmarks fuera del estado: cada uno es un rayo con profundidad inversa en la cámara izquierda de su ancla, triangulado con la derecha al nacer. Su incertidumbre entra como ruido de medida (filtro de Schmidt). No hay triangulación multivista, proyección al espacio nulo ni puntos SLAM en el estado. Las medidas se blanquean y se comprimen por QR antes de la actualización.
- Frontal: KLT solo en la cámara izquierda (120 puntos, ventana 15, 3 niveles). La posición de partida de cada punto se predice proyectando el landmark con la pose propagada por la IMU, lo que tolera giros rápidos con ventanas pequeñas. FAST en rejilla y estéreo solo al crear un keyframe (menos del 60 % de los puntos siguen vivos). Un ancla que se queda sin puntos se descarta. Al descartar la más antigua, sus puntos pasan al ancla nueva.
- Arranque: la inclinación sale de la aceleración media de 0,4 s; la velocidad parte de cero con σ = 1 m/s y la compuerta χ² es 4 veces más ancha durante el primer segundo. La primera pose válida llega en 0,7 s; con OpenVINS tardaba de 3 a 7 s.
- Calibración fija (la de OpenVINS se refinaba en línea). Claves `lite_*` en `engine.cpp`.

**Relocalización más barata con el mismo resultado** (`relocal.h`, afecta también a v3 si se recompila): el emparejamiento estéreo de cada keyframe busca solo en una ventana angular alrededor del plano epipolar (antes recorría ~600×600 pares), la búsqueda en un radio de 24 px usa una rejilla, y la distancia de Hamming se calcula con popcount. Los candidatos se recorren en el mismo orden, así que la elección no cambia. Coste de la relocalización en room1: de 3,16 s a 2,24 s.

**Resultados** (Ryzen 7 5700, simulador ×3, 3 corridas en paralelo con un núcleo cada una, 2 repeticiones; v3 sale de `runs/v3/cmp1`, mismas condiciones). Media de room1/3/5 y MH01 (desarrollo), room2 (independiente, no se usó para ajustar) y room2/MH01 con los cinco fallos:

| | a1 (°) | a3 (°) | a10 (°) | a10 p95 (°) | a30 (°) | ATE (m) | 1.ª pose (s) | válida (%) | CPU (% núcleo) | actualización p95 (ms) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| v3 | 0,429 | 0,534 | 0,737 | 2,63 | 0,992 | 0,056 | 5,0 | 94,9 | 12,9 | 22,3 |
| **Lite** | **0,383** | **0,498** | **0,719** | **1,92** | **0,834** | **0,046** | **0,69** | **98,0** | **4,1** | **4,6** |

Solo room2: Lite a3 0,45 / a10 0,59 / a30 0,39 / ATE 0,019 m / CPU 3,9 %; v3 0,44 / 0,53 / 0,53 / 0,029 m / 13,0 %. En room2, de CPU de proceso (141 s de datos): Lite 5,7 s (odometría 3,8 y mapa 1,0), v3 18,2 s (odometría 15,5 y mapa 2,0). Memoria máxima: 118 MiB frente a 122 MiB (la mayor parte es la imagen y OpenCV).

Dónde queda peor:
- **MH01** (dron, nave grande): a3 0,60 y a10 0,98, frente a 0,52 y 0,87 de v3; ATE parecido (0,106 frente a 0,119 m).
- **Reinicialización caminando rápido**: en room2, tras «desconectar 3 s», la cámara va a 1,15 m/s y gira a 40–60 °/s. El primer reintento se desvía, el motor lo corta por `max_speed` y el segundo funciona, así que hay 3,5 reinicios frente a 2. El mundo vuelve en el 59 % de las pérdidas, frente al 73 % de v3.
- **Pocos datos**: solo dos repeticiones y cinco secuencias de dos plataformas.

Probado y descartado (barridos en `Cache/vio/runs/lite/{s1,s2,fix1,fix2}`, una repetición):
- Refinar la profundidad de cada punto con un filtro escalar, al estilo de SVO: reutiliza la misma medida y empeora a10 y el ATE.
- 5 anclas o 2 anclas en vez de 3.
- 150 puntos en vez de 120.
- σ de 1,5 px en vez de 1.
- Keyframe con el 75 % de puntos vivos en vez del 60 %.

**Licencias**: `lite_vio.h` es código propio. Reutiliza fundamentos publicados, no código: ESKF con perturbación a la derecha (Solà), clonación estocástica (Roumeliotis y Burdick; MSCKF, Mourikis y Roumeliotis), compresión QR y rejilla KLT al estilo de OpenVINS, profundidad inversa anclada (Civera et al.) y KLT con predicción inercial como Basalt. Solo depende de Eigen (MPL-2.0) y OpenCV (Apache-2.0). El motor todavía enlaza OpenVINS (GPL-3.0) para leer el YAML de calibración y los modelos de cámara que usa la relocalización. Un motor Lite sin OpenVINS necesita sustituir esas dos piezas: un lector de calibración Kalibr y los modelos radtan/equidistante, unas 150 líneas.

**Hacia el UNO Q**: con el mismo mapa, el coste total baja a un tercio y el p95 de la actualización a una quinta parte, y la memoria de trabajo del filtro es fija (33×33). Falta compilarlo y medirlo en aarch64 (el trabajo de portabilidad ARM64 va aparte), quitar la dependencia de OpenVINS y validarlo con la calibración VITURE.
## unoq: preparación para el Arduino UNO Q (13 dic 2026, sin medir en la placa)

Perfil `unoq` = v3 con menos trabajo. v3 (rama `agent/claude/vio-v3`, imagen `:v3`, `--profile v3`) sigue como referencia. **Ninguna cifra de aquí es del UNO Q**: no se sabe todavía si baja de los 86,9 puntos de un núcleo que gasta `MsckfVio` de Carina.

Cambios sin efecto en la estimación:

- OpenVINS dibujaba la visualización ROS y retriangulaba todas las pistas en cada cuadro (`unoq/patch_openvins.sh`).
- Hamming de ORB sin cabeceras `cv::Mat` por par; máscaras reservadas una vez; el bucle de IMU ya no busca parámetros en un `std::map` ni copia el estado si no cambió.
- ARM64: `-mcpu=cortex-a53`, LTO, PGO y OpenCV 4.5.4 mínimo compilado para el A53.

Cambios que sí la tocan: 100 puntos en vez de 150 y sin calibración de cámaras en línea (`UNOQ` en `run.py`). Descartados: media resolución (ATE el doble), integración discreta (incompatible con la configuración), `vision_hz` 7–8 (algo peor).

Validación en x86 (Ryzen, simulador ×2, 2 repeticiones, media de room1/2/3/5, MH01 y room2 con fallos):

| | a3 (°) | a10 (°) | a30 (°) | ATE (m) | Inclinación (°) | 1.ª pose válida (s) | CPU x86 (% núcleo) |
|---|---:|---:|---:|---:|---:|---:|---:|
| v3 | 0,54 | 0,71 | 0,86 | 0,057 | 0,38 | 5,3 | 15,4 |
| unoq | 0,56 | 0,71 | 0,87 | 0,053 | 0,38 | 5,8 | 10,3 |

Las medias empatan; por secuencia hay de todo: a30 empeora en room5 (0,80 → 1,05) y en room2 con fallos (0,36 → 0,80, con 76 → 71 % de mundos recuperados) y mejora en MH01 (1,9 → 1,46). El 33 % de CPU es una comparación relativa en x86.

ARM64 bajo emulación, mismo flujo grabado: mismos cuadros procesados; frente a x86 la pose difiere 2–3 cm de mediana y el ATE sale 0,017 contra 0,023 m (room1) y 0,089 contra 0,074 m (room3). x86 repetido es idéntico, así que la diferencia viene de la compilación; con dos secuencias no se distingue un sesgo de la variación numérica.

### Compilar

```bash
cd research/anda_vio
V="$HOME/Documentos/ANDA ROS AR/Cache/vio"
PYTHON="$V/metrics-env/bin/python" unoq/build.sh "$V/datasets/dataset-room1_512_16"   # con PGO, ~8 min con 4 hilos
PYTHON="$V/metrics-env/bin/python" unoq/make_stream.sh "$V/datasets/dataset-room3_512_16" 60 "$V/unoq/bench-room3"
```

Salida: `Cache/vio/unoq/work/anda-vio-unoq.tar.gz`, con sus bibliotecas, cargador y `MANIFEST.txt`. La imagen base, OpenCV y OpenVINS van fijados; los paquetes apt de bookworm no, así que no es idéntica bit a bit. El entrenamiento de PGO es room1: medir con otra secuencia.

### Probar en la placa (sustituido por la guía [docs/PRUEBAS_UNOQ_VITURE.md](../../docs/PRUEBAS_UNOQ_VITURE.md))

Copiar el paquete y `bench-room3/` (600 MB). Cerrar ANDA y Carina para la primera medida.

```bash
tar xzf anda-vio-unoq.tar.gz && cd anda-vio-unoq
```

```bash
./unoq_bench.py --config ~/bench-room3/config/estimator_config.yaml --stream ~/bench-room3/stream.bin --out ~/res-unoq
```

- `coste.cpu_pct_core`: CPU por segundo de datos, sin perder cuadros. Es la cifra que se compara con Carina.
- `vivo`: latencia, cuadros perdidos, CPU por hilo, memoria, MHz y temperatura al ritmo del sensor.
- Precisión: traer `engine.jsonl` al PC y pasarlo por `anchor_metrics.analyze(dataset, ruta)`.
- Carina, en las mismas condiciones de cámara: `./mide_cpu.py anda_ar_linux --seconds 60`, hilo `MsckfVio`.

Si no llega: probar `vision_hz=8` y comprobar después la precisión.

### VITURE

`unoq/viture_stream.h` convierte los callbacks RAW del SDK (`imu_cb`, `stereo_cb`) al protocolo del motor; se puede incluir en `anda_ar_linux`, que ya es dueño de las gafas. `anda_viture` es el puente suelto y graba o reproduce:

```bash
./bin/anda_viture --sdk /ruta/libglasses.so --pid 0x1234 --seconds 60 > ~/sesion.stream
```

(sustituir el PID). Probado solo con una librería falsa (`unoq/test/viture.sh`).

Por comprobar con las gafas:

1. Si el SDK sigue ejecutando `MsckfVio` aunque solo se pidan datos RAW (`mide_cpu.py anda_viture`). Si lo hace, ANDA VIO se sumaría a Carina en vez de sustituirla; probar `--dof`.
2. Orden y unidades de la IMU, reloj común IMU–estéreo y formato de imagen (supuestos en `viture_stream.h`).
3. Calibración Kalibr de la unidad en `unoq/config_viture/` (falla a propósito hasta rellenarla). Deja la calibración en línea activada: apagarla solo se validó con calibraciones de laboratorio.
4. `imu_hz=200` en el motor para la IMU de ~1 kHz. Solo se probó 200 → 100 Hz en room1 (ATE igual).

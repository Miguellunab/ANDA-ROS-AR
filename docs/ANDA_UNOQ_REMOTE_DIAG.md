# ANDA UNO Q · Diagnóstico remoto (la placa emite, el Mac observa y graba)

Rama `agent/claude/unoq-remote-diag` (base `agent/claude/unoq-spatial-fusion`).
Estado: **compila y corre en la placa (2026-12-11, SDK 2.4.3 y 2.4.1) y se probó en el Mac y por wifi con el binario en `--mock` y con imágenes sintéticas; sin probar todavía con las gafas** (ver §8).

Objetivo: entender qué pasa, visualmente y en los números, **antes, durante y después** de cada pérdida de seguimiento de Carina, con ANDA corriendo en la UNO Q y el Mac como estación de diagnóstico, cargando lo mínimo a la placa.

## 1. Qué recibe el Mac

| Fuente | Qué es | Coste en la placa |
|---|---|---|
| `rgb` | JPEG/MJPEG **original del SDK**, sin recodificar | `memcpy` del JPEG |
| `stereo` | planos **GRAY8 crudos** L/R tal cual el callback (`stereo_cb`) | `memcpy` de 2 planos (diezmado 1 de N) |
| `pose` | por cada consulta del bucle de pose: pose cruda `get_gl_pose`, predicha, **fusionada** (también en `shadow`), relativa que recibe el núcleo y la que dibuja el render, estado SDK, `dev/innov` de la fusión, velocidad, líneas visibles, deriva sospechosa, latencia de la consulta, contadores | 0,5 µs |
| `imu` | todas las muestras del callback IMU (~1 kHz), en lotes de 25 | 0,2 µs/muestra |
| `scene` | referencias visuales (quads y líneas, marco relativo) + parámetros de render (hfov, altura, offsets), ≤10 Hz | JSON pequeño |
| `perf` | 1 Hz: CPU por núcleo, **hilos de ANDA más activos**, otros procesos, temperatura, frecuencia, RAM/swap, carga, wlan0 (bytes, señal), contadores de la app (pose/imu/estéreo/rgb, render, drops, µs de fusión) y el **estado del propio emisor** (drops, colas, bytes, anillo) | lectura de `/proc` |
| `events` | transiciones `TRACK_LOST/TRACK_OK` (con duración), todo `ar_log` nativo (resets L1/L2, guardias, fusión, errores SDK), marcas del operador, pre-roll | — |
| `posecb` | opcional: callback de pose del VIO (matriz 4×4 a ritmo de cámara); registrarlo cambia el SDK, por eso está apagado | — |

Cada fuente se activa y desactiva **en caliente desde el Mac**, y el estéreo/RGB se diezman por separado (`stereo_div`, `rgb_div`), con selección de ojo (L, R o ambos).

## 2. Arquitectura y por qué cuesta poco

```
 UNO Q (anda_ar_linux --diag)                                  Mac (tools/remote_diag)
 callbacks SDK ──memcpy──► colas acotadas ─┐                    anda-diag live
   stereo_cb / rgb_cb / imu_cb / pose loop │ hilo SCHED_IDLE     ├─ hub.py: 2 conexiones TCP, decodifica, graba
   ar_log / eventos / perf (/proc)         ├─ TCP 50060 tel+ctrl ├─ wire_tel.bin / wire_img.bin (bytes tal cual)
                                           └─ TCP 50061 imágenes ├─ pose.csv, imu.csv, events/perf/scene .jsonl
                                                                 ├─ frame_stats.csv (brillo, nitidez... calculado AQUÍ)
                                                                 └─ server.py + dashboard.html (http://127.0.0.1:8765)
```

* **Sin cliente conectado, cada enganche cuesta una lectura atómica.** Con `--diag` pero sin Mac, ANDA se comporta como siempre.
* **Cero procesamiento en la placa.** No se decodifica, no se comprime, no se convierte. El JPEG viaja como llegó; los planos GRAY8 también. Brillo, nitidez, saturación, miniaturas, mapas y hojas de contacto se calculan en el Mac.
* **Dos canales TCP.** Una imagen de 500 kB nunca retrasa la pose: telemetría y control van por el puerto 50060, las imágenes por el 50061.
* **Contrapresión sin bloquear.** Si la red no da abasto, se descarta el cuadro *nuevo* de la cola de imágenes (tope 8 MiB), se cuenta y se ve en el panel (`drops`, cola). Nada espera a la red ni al disco del Mac.
* **El hilo emisor corre con `SCHED_IDLE`** (no compite con el SDK ni el render) y duerme en `poll()` (sin sondeo).
* **Pre-roll sin pagar todo el ancho de banda.** Con diezmado 1/3, los cuadros que se saltan se guardan en un anillo acotado (16 MB por defecto). Al perder el seguimiento (o con la tecla de marca) se **vuelcan al Mac marcados como pre-roll** y se envía a ritmo nativo durante `burst_s` (4 s). Así hay imágenes a ritmo completo justo antes, durante y después de la pérdida, y el resto del tiempo viaja 1/3.
* La placa **se desconecta sola** del cliente si el Mac se cae; ANDA sigue.

Coste medido en el Mac (M-series, `-O2`; en el A53 espera ~5–10×): `push_pose` 0,48 µs, `push_imu` 0,17 µs, `push_stereo` (2×640×400) 155 µs (un `memcpy`). En la placa (A53, wifi 192.168.0.x, ANDA `--mock --headless`, pose 60 Hz + IMU 1 kHz + perf): el proceso entero usa ~5–7 % de un núcleo y el hilo emisor no llega al 0,5 % (no aparece en la lista de hilos activos); 0 descartes de telemetría, ~105 kB/s. El coste del estéreo/RGB **reales** sigue sin medir (el `memcpy` de cada cuadro, ~1 ms estimado en el A53).

**Ancho de banda del wifi medido** (emisor sintético en la placa, estéreo 2×640×400 a ~20 Hz + JPEG ~12 Hz, hacia el Mac): con `stereo_div 3` llegan ~6 MB/s sin pérdidas apreciables (1 descarte en 14 s). Con `stereo_div 1` el wifi sostiene ~4,5 MB/s y el emisor descarta (221 cuadros en 14 s): el ritmo completo **no** se aguanta de forma continua, por eso el diseño usa diezmado + pre-roll/ráfaga.

Ancho de banda (estéreo = 2 planos × w×h): 640×400 a 25 Hz sería ~12,8 MB/s completo; con 1/3 ≈ 4,3 MB/s (~34 Mb/s). Si el wifi no sostiene eso, sube `stereo_div`, usa un solo ojo (`--eyes l`) o el perfil `ligero`. El panel muestra `kB/s` reales y los descartes.

## 3. Protocolo v1 (resumen; el contrato está en `anda_remote_diag.hpp` y `tools/remote_diag/wire.py`)

Mensaje = cabecera de 20 B (`magic "ADG1"`, tipo, flags, longitud, `mono_ns`) + payload, little-endian. `mono_ns` es `CLOCK_MONOTONIC` de la placa, el mismo reloj que las trazas del laboratorio Carina. Tipos: HELLO, RGB, STEREO, IMU, POSE (256 B), SCENE, PERF, EVENT, POSECB; Mac→placa: CTRL (JSON), PING; placa→Mac: PONG.

**Sincronización**: el Mac hace PING/PONG (cada 0,5 s al inicio, luego 2 s) y estima `offset = reloj_placa − reloj_Mac` con la muestra de menor RTT (estilo NTP); se guarda en `clock.csv`. Todo se alinea por `mono_ns` de la placa, que es único para cámaras, pose, IMU y eventos. Las marcas se estampan en la placa.

Los índices `cb_index` de estéreo/RGB permiten ver callbacks perdidos más allá del diezmado pedido.

## 4. Uso

En el Mac (siempre desde este worktree o con el symlink de `tools/remote_diag/anda-diag`):

```bash
# 1) la placa arranca ANDA con el emisor (lo coordina el usuario: usa las gafas)
tools/carina_lab/carina-lab-mac deploy                       # ~/ANDA-UNOQ-remote-diag (no pisa spatial-fusion ni el lab)
tools/carina_lab/carina-lab-mac run E4f --script marcha --diag   # o E2f/E2/E4; --diag añade el emisor
#    alternativa sin el protocolo del lab:  scripts/anda-unoq run --eco --direct --spatial-fusion on --diag

# 2) en otra terminal del Mac: panel + grabación
tools/remote_diag/anda-diag live --name E4f_marcha           # abre http://127.0.0.1:8765 y graba la sesión
tools/remote_diag/anda-diag live --profile ligero            # sin imágenes de entrada; ya las activas desde el panel
tools/remote_diag/anda-diag live --stereo-div 2 --eyes l     # solo ojo izquierdo, 1 de cada 2

# 3) después
tools/remote_diag/anda-diag inspect  ANDA-UNOQ-Diag/session_...        # integridad
tools/remote_diag/anda-diag report   ANDA-UNOQ-Diag/session_...        # informe de pérdidas + hojas de contacto
tools/remote_diag/anda-diag replay   ANDA-UNOQ-Diag/session_...        # mismo panel, desde los ficheros
tools/remote_diag/anda-diag test                                        # pruebas (sin placa)
tools/remote_diag/anda-diag selftest 50060 60                           # emisor sintético: probar el panel sin placa
```

Perfiles: `completo` (todo; estéreo 1/3), `ligero` (pose, escena, perf, eventos), `imagenes`, `telemetria`. El panel permite cambiar fuentes, diezmado, ojos, forzar una ráfaga, alternar fusión on/shadow en vivo (A/B en el mismo paseo) y **marcar** (barra espaciadora) cuando el usuario ve algo: la marca queda en `events.jsonl` con la hora de la placa y dispara pre-roll+ráfaga.

Una sesión por conexión: al caerse la placa se cierra y se vuelve a esperar; nunca se mezclan ejecuciones. Se guardan en `/Volumes/HumanDev/ANDA/ANDA-UNOQ-Diag/` (`ANDA_DIAG_DIR`); no se versionan.

## 5. Formato de la sesión (para que los agentes investiguen sin depender de las observaciones del usuario)

| Fichero | Contenido |
|---|---|
| `manifest.json` | versión, perfil pedido, HELLO de la placa (etiqueta, pid, fuentes), cambios de fuentes/órdenes, contadores, `closed` |
| `wire_tel.bin`, `wire_img.bin` | los mensajes **tal cual llegaron** (reproducibles, base de todo lo demás) |
| `pose.csv` | 1 fila por consulta de pose: `mac_rx_ns, t_req_ns, t_done_ns, gen, rc, status, pred_*, raw0..6, pred0..6, fused0..6, rel0..6, render0..6, fus_*, dev_mm/deg, innov_mm/deg, speed_mps, lines_visible, drift_suspect, recovery_flags, contadores` (pose = `[px,py,pz,qw,qx,qy,qz]`) |
| `imu.csv` | `mono_ns, sdk_ts, ax..gz` (unidades del SDK) |
| `rgb_index.csv`, `stereo_index.csv` | `mono_ns, offset, length, w, h, …, cb_index, flags` (offset dentro de `wire_img.bin`; flags: 1 pre-roll, 2 ráfaga) |
| `frame_stats.csv` | por imagen (RGB, L, R), calculado en el Mac: brillo medio, p1/p99, % oscuro (<20), % saturado (>235), varianza del Laplaciano (nitidez), Tenengrad (textura) |
| `events.jsonl` | eventos de la placa y del Mac (conexiones, marcas, grabación) |
| `perf.jsonl` | 1 Hz, todo lo de §1 |
| `scene.jsonl` | referencias visuales con sus parámetros de render |
| `clock.csv` | muestras de sincronización de reloj |
| `report/` | `report.md/json`, `episode_NN_sheet.jpg` y los fotogramas sueltos (`RGB/L/R` a −3 s, −1 s, −0,4 s, −0,1 s, pérdida, mitad, recuperación, +3 s) |

`anda-diag report` busca cada pérdida (`rc≠0` o `status≠0` en la consulta de pose, y huecos del propio flujo de pose), y para las ventanas *antes / durante / después* da movimiento (velocidad, °/s, saltos), desviación de la fusión, IMU (giroscopio, aceleración), estado de las imágenes frente a la mediana de la sesión, CPU/temperatura/RAM/wifi/descartes y los eventos. Las **pistas automáticas** (imagen oscura/saturada/borrosa/sin textura, giro o velocidad altos, impactos, CPU>95 %, calor, poca RAM, consultas de pose lentas, salto previo de la pose cruda, deriva) van siempre con sus números: son orientación, no veredicto; la hoja de contacto es la prueba.

## 6. Reutilizado

* Del grabador de macOS: la idea de sesión con manifiesto, contadores, `inspect` con `--strict`, `replay`, y la política de **no ocultar descartes** (se cuentan en la placa y en el Mac).
* Del laboratorio Carina: el reloj `CLOCK_MONOTONIC`, las convenciones de la pose y la integración con `carina-lab` (`--diag`).
* De la fusión espacial: `fused/dev/innov/flags` en cada pose, incluso en `shadow`.

## 7. Cambios en el binario nativo

`native/anda_linux_ar/src/anda_ar_linux.cpp`: opciones `--diag-port N` (0 = apagado), `--diag-sources`, `--diag-stereo-div`, `--diag-rgb-div`, `--diag-preroll-mb`, `--diag-burst-s`, `--diag-label` y enganches de una línea en `imu_cb`, `stereo_cb`, `rgb_cb`, `pose_cb_lab`, el bucle de pose (éxito y error), la recepción de escena y `ar_log`. Con las fuentes `rgb` permitidas se arranca la cámara RGB (sin el servidor TCP 50053 de ROS si nadie más la pidió). `scripts/anda-unoq` acepta `--diag` y los `--diag-*`; `scripts/carina-lab run … --diag`. Sin `--diag-port` el binario es idéntico en comportamiento.

## 8. Verificado y no verificado

Verificado (Mac): 6 pruebas (`anda-diag test`): disposición binaria C++↔Python de `PoseRec`/subcabeceras, resincronización del parser, sesión completa con pérdida y pre-roll contra el emisor C++ real, informe e `inspect`, activación/desactivación de fuentes en caliente (el estéreo se detiene y vuelve con otro diezmado), reproducción y cierre limpio al caer la placa; binario nativo `--mock --headless --diag-port` hacia el receptor (1097 poses con fusión `shadow`, eventos y perf); compilación de todo `anda_ar_linux.cpp` con las cabeceras reales del SDK 2.4.3 (`-fsyntax-only`, sin avisos).

Verificado además en la placa: compilación con ambos SDK, `--mock --headless --diag-port 50060` (2019 poses recibidas por wifi, `perf` de Linux con CPU por núcleo/hilos/temperatura) y ancho de banda con imágenes sintéticas (§2).

**No verificado:** callbacks reales de estéreo/RGB (tamaño real de los planos, ritmo, `l1/r1`); coste real del `memcpy` de esos cuadros en el A53; el panel con gafas puestas; el campo `wifi` (señal) salió vacío en la placa (`/proc/net/wireless` no se interpretó: pendiente). En el Mac el bloque `perf` sale vacío porque `/proc` es de Linux. La primera ejecución en la placa debería hacerse con el perfil `ligero` y subir fuentes mirando el CPU del emisor en el panel.

## 9. Límites conocidos

* Un solo cliente a la vez por canal (el nuevo sustituye al anterior).
* Las imágenes comparten reloj con la pose por llegada al callback; el SDK no documenta la latencia entre la exposición y el callback (igual que en el grabador de macOS).
* Los planos `l1/r1` del estéreo no se emiten (el formato ya tiene máscara para añadirlos).
* Sin cifrado ni autenticación: solo para la red local del banco de pruebas.

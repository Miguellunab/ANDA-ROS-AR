# Auditoría de rendimiento — ANDA en Arduino UNO Q

**Fecha:** 2026-12-10 · **Rama:** `agent/claude/unoq-audit` (sobre `platform/hardware`) · **Alcance:** solo medir y documentar; no se optimizó ni se modificó ningún programa de la placa.
**Datos:** `docs/audit-data/unoq-20261210/` · **Herramientas:** `tools/unoq-audit/` (`run_audit.sh`, `sampler.py`, `analyze.py`).

## 1. Resumen

| Pregunta | Respuesta medida |
| --- | --- |
| ¿Funciona el programa actual? | Sí. ECO directo con gafas reales: Carina 6DoF, render GLES2 en `FD702` (Adreno 702, driver freedreno/KMSDRM), 57 FPS de media, núcleo espacial a 28 Hz de media. |
| ¿Cuál es el cuello de botella? | **CPU.** Con las gafas conectadas ANDA usa ~260 % de 400 % (65 % de la placa). Con el monitor de rendimiento y el sistema, los 4 núcleos quedan entre 80 y 89 % de media y tocan 100 %. |
| ¿Y la GPU? | **No es limitante.** El governor de la GPU no subió de 355 MHz (mínimo; máximo 844 MHz) en todo el ECO real. El render GLES2 cuesta ~0,3 núcleos. |
| ¿RAM? | Suficiente en ECO: ANDA 181 MB RSS. Mínimo de RAM disponible 478 MB y 106 MB de swap, con escritorio y sesiones de agentes residentes. |
| ¿Térmica? | 70,5 °C máx. en ECO con la placa fría. Los registros del 9-dic (con escritorio activo) llegaron a 85,6 °C. Primeros umbrales pasivos en 90/95 °C. |
| ¿Qué falla? | (a) El presupuesto de 33 ms del núcleo espacial se supera con carga (p95 = 45 ms, picos de 85 ms; `plan_hz` baja hasta 16,6). (b) El hub USB de las gafas se desconectó dos veces en 14 min (sección 6). (c) Tras la desconexión, ANDA siguió emitiendo pose "OK" a 60 Hz sin detectar la pérdida del sensor. |
| ¿Qué versión es? | El port es **v0.3.3** (Estable/Híbrido progresivo). No contiene el estimador de rumbo, la recuperación de Carina ni la calibración de v0.3.4–v0.3.6-rc.1 de macOS. Hay que portarlas y volver a medir (sección 8, paso 5). |

## 2. Entorno medido

- Placa: Arduino UNO Q, Qualcomm Kryo-V2 (4 núcleos, un único dominio de frecuencia 0,3–2,016 GHz, governor `schedutil`), 1,7 GB de RAM, 870 MB de swap, disco de 9,8 GB al 95 % (566 MB libres).
- Kernel `7.2.11-arduino1+`, Debian con Python 3.13. Pila de ANDA en `~/ANDA-ROS-AR` (rama `research/uno-q-portability`, base `67504cb`) **con 1.201 líneas sin confirmar** de la sesión anterior (Antigravity). Copia de seguridad en `Backups/unoq-wip-20261210/board-uncommitted.patch`. La medición usa ese estado tal cual.
- Sin ROS 2 nativo (`/opt/ros` no existe; hay una imagen Docker `ros:jazzy-ros-base`). Se usa el runtime `--direct`.
- Gafas VITURE Luma Ultra (`35ca:1104`) por el hub USB `1a86:8091`; pantalla `DP-1` conectada; cámara UVC `0c45:636b`.
- Había una sesión `claude --continue` (compañero) y el escritorio Xorg/xrdp/xfce residentes; no se tocaron.

## 3. Metodología

`tools/unoq-audit/sampler.py` lee cada segundo `/proc` y `/sys` (CPU por núcleo y por hilo, frecuencias, 10 zonas térmicas, frecuencia GPU por `devfreq`, memoria, swap). En paralelo `scripts/anda-unoq perf` guarda las métricas del propio ANDA (FPS, `plan_hz`, p95, latencia pose→render). Las dos fuentes se contrastan.

Escenarios previstos: reposo, ECO directo, ECO `--pin-cpus`, DEV directo. **Solo el ECO directo pudo medirse con gafas reales** (sección 6). Además se midió el núcleo espacial con pose sintética caminando (`--mock --headless`, sin Carina ni GL) y se le hizo `cProfile`.

Limitaciones: ECO real = 43 s útiles; las gafas estaban quietas con la mirada oculta (`ACTIVE_GAZE_HIDDEN`, 0 líneas visibles), así que el coste de proyectar líneas visibles está en la medición sintética, no en la real; el monitor `perf` consume ~15 % de un núcleo y está incluido; no hay medición de energía (el hardware no la expone) ni de utilización real de la GPU (solo `devfreq`).

## 4. Resultados

### 4.1 Reposo del sistema (sin ANDA)

| Condición | CPU media | Frecuencia media | RAM libre mín. |
| --- | --- | --- | --- |
| Con sesión de agente y escritorio activos (20:57) | 28,6 % | 1,34 GHz | 616 MB |
| Tras cerrarse esa actividad (21:07) | 9,1 % | 1,15 GHz | 757 MB |

El sistema de fondo cuesta entre 0,4 y 1,2 núcleos antes de arrancar ANDA.

### 4.2 ECO directo con gafas reales (43 s, `eco_direct.jsonl`)

| Métrica | Valor |
| --- | --- |
| CPU por núcleo (media) | 80,2 / 84,6 / 88,9 / 88,7 % (total 85,6 %, máx. 99,8 %) |
| Frecuencia CPU | 2,016 GHz fija (máx.) |
| Frecuencia GPU | 355 MHz en todas las muestras |
| Temperatura máx. | 70,5 °C (`cpuss1`) |
| RAM libre mín. / swap | 478 MB / 106 MB |
| Render | 57,2 FPS de media (mín. 54,5), `frame` p95 ≤ 22,5 ms, 3 fotogramas perdidos |
| Pose→render | 26,0 ms de media (máx. 33,8) |
| IMU / pose nativa | 1000 Hz / 60 Hz; UDP al núcleo 30 Hz, 0 paquetes perdidos |
| Núcleo espacial | `plan_hz` 28,0 de media (mín. 16,6); mediana 21,2 ms; **p95 medio 44,9 ms, máx. 84,9 ms** (presupuesto: 33 ms) |
| Deriva VIO | 1 evento al arrancar (0,60 m/s con IMU quieta) |

**Reparto por hilo** (porcentaje de un núcleo, media de la ventana):

| Hilo | Proceso | % núcleo |
| --- | --- | --- |
| `MsckfVio` | SDK Carina (VIO) | 81,8 |
| `python` | núcleo espacial (`direct_runtime`) | 61,7 |
| `System` | SDK Carina | 46,2 |
| `anda_ar_linux` | render + puente | 30,7 |
| `CommandMonitor` | SDK Carina | 15,9 |
| `python` | `perf_monitor` (instrumentación) | 15,5 |
| `Client` | SDK Carina | 6,9 |
| `LocalMapping` + `LoopClosing` | SDK Carina | 1,0 |
| **Total ANDA** | | **≈ 260** |

Carina (VIO + hilos auxiliares) consume ≈ 150 %, el 58 % del total de ANDA. Es una librería binaria del SDK; no es código nuestro.

### 4.3 Núcleo espacial con pose sintética caminando (`--mock --headless`, 32 s)

`plan_hz` 30,2; 17,1 ms por paso (p95 19,2 ms); proceso Python 62 % de un núcleo; 5 de 13 líneas visibles. Sin la carga de Carina, el núcleo cabe holgadamente; con Carina compitiendo por los 4 núcleos el mismo código sube a 21 ms de mediana y 45 ms de p95.

**Perfil `cProfile` (1.102 pasos, `step()` = 91 % del ciclo):**

| Función | Llamadas | Tiempo acumulado |
| --- | --- | --- |
| `pose_buffer.quad_visible_in_display` | 14.299 | 7,5 s (36 % de `step`) |
| `spatial_core.to_gl_quad` + `corners_world` | 14.299 | 2,7 s |
| `spatial_core.corners_xy` | 28.598 | 2,1 s |
| `motion_filter.update` | 1.089 | 2,0 s |
| `spatial_core._update_track_rows` | 1.089 | 1,7 s |
| `json.dumps` (métricas) | 2.241 | 0,6 s |

El patrón dominante son miles de operaciones `numpy` sobre arrays de 3–4 elementos, una línea a la vez (13 líneas por paso). En un A53 el sobrecoste del intérprete supera al cálculo.

### 4.4 Referencia previa (9-dic, Antigravity, `.runtime/logs/perf_*.json`)

| Escenario | ANDA CPU | `plan_hz` | Temp máx. |
| --- | --- | --- | --- |
| ECO directo (tracking perdido) | 112–122 % | 30,3 | 81–86 °C |
| DEV con cámara V4L2 1080p MJPEG | 248 % | **6,3** (p95 163 ms) | 84 °C |

Las medidas de ECO del 9-dic eran con `TRACKING_LOST`: Carina estaba sin mapa y solo costó ~1 núcleo. Con tracking activo (hoy) el total de ANDA sube a ~260 %. **Esas cifras subestiman el coste real al caminar.**

## 5. GPU

La GPU no limita: render GLES2 3.1 por KMSDRM con freedreno, ~0,3 núcleos de CPU para controlarla y frecuencia mínima constante. El monitor de ANDA no puede medir su utilización (`gpu_avg_pct: null`); `devfreq` solo da frecuencia. Para medir carga real haría falta `perfetto` o `gpu_busy` de msm; no se midió.

## 6. Estabilidad del enlace USB (hallazgo crítico)

Dos desconexiones de **todo el hub** (`usb 1-1` y sus tres dispositivos) en `dmesg`:

| Hora | Contexto |
| --- | --- |
| 20:57:00 | Reposo, sin ANDA corriendo (solo lecturas `/sys`). Las gafas volvieron a las 21:01:48. |
| 21:08:55 | A 48 s del ECO real, con CPU a 97 %. La tasa de IMU cayó 1000 → 968 → 842 Hz en los 8 s previos. |

No hay evidencia de causa. Hipótesis: alimentación del hub (hub Hagibis/PD) o renegociación Type-C asociada al trabajo de kernel del compañero; la segunda coincide con saturación de CPU. Esto bloqueó DEV y `--pin-cpus`.

**Seguridad:** tras la desconexión (IMU = 0 Hz) la pose nativa siguió a 60 Hz con estado OK y el núcleo permaneció en `ACTIVE_GAZE_HIDDEN` durante 15 s sin pasar a `TRACKING_LOST`. El invariante "sin tracking, pantalla negra" no queda garantizado ante la pérdida del dispositivo.

## 7. Disco y recursos que no son de ANDA

No se borró nada: `sudo` **pide contraseña** (se esperaba sin contraseña) y no se usó. Candidatos, de mayor a menor:

| Recurso | Tamaño | Nota |
| --- | --- | --- |
| Imagen Docker `ros:jazzy-ros-base` | 924 MB | No se usa con `--direct`. |
| Imagen Docker `python-apps-base` (Arduino App Lab) | 893 MB | No es de ANDA; es de Arduino. |
| `~/.arduino15` | 1,1 GB | Núcleos de Arduino; necesario si se flashea el MCU. |
| `~/.codex` | 640 MB | Caché de otro agente. |
| `~/ANDA` | 410 MB | Copia antigua (14-oct), sin repo. |
| `/usr/lib/chromium` | 330 MB | Requiere `sudo`. |
| `~/ANDA-ROS-AR/.runtime/backup-container-image` | por medir | Copia de contenedor. |

Residentes que compiten por CPU/RAM durante una caminata: sesión `claude` (~21 % de RAM, ~25 % de CPU), Xorg+xrdp+xfce (~25 % de CPU), `dockerd`+`containerd`, `tailscaled`, montaje `rclone` de Google Drive.

## 8. Plan de mejora propuesto (no implementado)

Ordenado por valor/riesgo. Cada paso se mide con `tools/unoq-audit/run_audit.sh` antes y después.

1. **Estabilizar el USB** (bloqueante). Medir con otro cable/alimentación del hub, registrar `dmesg` durante ECO, coordinar con el compañero que toca kernel/PD. Sin esto, ninguna otra medición es repetible.
2. **Detectar la pérdida del dispositivo.** Si `imu_hz`=0 o `pose` congelada >X ms, el puente debe pasar a `TRACKING_LOST` y pantalla negra. Añadir una prueba con `--mock`.
3. **Liberar CPU sin tocar el algoritmo.** Sesión sin escritorio (`systemctl isolate multi-user.target`, o servicio systemd con ANDA por KMSDRM), parar `claude`, `rclone`, docker durante caminatas; `perf` solo en pruebas, no en caminata (−15 % núcleo); `nice`/`SCHED_FIFO` para el hilo IMU/render y `nice` para el visor. Ganancia esperada: 0,8–1,5 núcleos.
4. **Medir `--pin-cpus` y `--floor-algorithm optimized`** (ya existen). El benchmark propio del 10-dic (`floor_algorithms_viture.json`, pose simulada + cámara) da `optimized`: 52 % CPU y p95 18 ms frente a `original`: 124 % y p95 54 ms. Verificar equivalencia geométrica con `scripts/anda-unoq verify` antes de adoptarlo; la estabilidad de líneas no se negocia.
5. **Portar v0.3.4–v0.3.6-rc.1.** Rumbo robusto, recuperación de Carina y calibración; tras portarlos, repetir esta auditoría: su coste es desconocido y puede reabrir el presupuesto de CPU.
6. **Vectorizar el cálculo de líneas.** Proyectar y recortar las 13 líneas en una llamada `numpy` (o una función en C/Cython): apunta a 3–5 ms por paso frente a 17–21 ms. Es el único cambio que afecta al código matemático; exige regresión contra la línea base del Mac (`config/uno_q/p01_mac_baseline.json`).
7. **Revisar el coste de render con 0 líneas.** El hilo `anda_ar_linux` gasta 31 % de un núcleo y hace swap a 57 FPS aunque no hay líneas; la optimización "dejar de hacer swap tras 3 frames negros" no parece activa. Investigar.
8. **Hilos del SDK.** `CommandMonitor` (16 %) y `Client` (7 %) parecen sondeo activo; consultar si hay parámetros del SDK. Carina (≈150 %) es coste fijo; la única palanca es el afinado de afinidad.
9. **Sesiones ligeras sin RGB.** ECO ya no abre la cámara (`rgb_rx_hz = 0`). Grabar pose, IMU, estado y `plan_ms` en JSONL (sin vídeo) para analizar en el Mac; DEV con 1080p MJPEG decodificado en Python lleva `plan_hz` a 6 Hz y no es apto para caminar. Si hace falta imagen, usar resolución baja o submuestreo.
10. **Disco y térmica.** Con aprobación: retirar imágenes Docker y copias antiguas (≈2,9 GB liberables sin `sudo`; ver sección 7). Añadir `thermal_zone*` a las grabaciones ligeras y vigilar los 90 °C.

## 9. Diferencias con macOS

No hay medición comparable de macOS en este repositorio; solo se puede afirmar lo estructural: en el Mac, Carina corre en cores de rendimiento, el render usa Metal/Cocoa y el audio CoreAudio; en el UNO Q, Carina, GLES2 y el núcleo Python comparten cuatro Cortex-A53 a 2 GHz con un dominio de frecuencia común. Sin ese margen el Python y la VIO se interfieren (picos de p95).

## 10. Pendiente de medir

ECO `--pin-cpus`, DEV directo y ECO caminando con líneas visibles (requieren las gafas estables); utilización real de GPU; coste de `optimized` con Carina real; sesión de 10 min para comprobar la deriva térmica.

Reproducir: en la placa, `tools/unoq-audit/run_audit.sh idle eco eco_pin dev` y `python3 tools/unoq-audit/analyze.py ~/anda-audit/run_*/*.jsonl`.

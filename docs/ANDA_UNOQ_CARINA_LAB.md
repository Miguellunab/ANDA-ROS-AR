# Laboratorio Carina en Arduino UNO Q

En la rama de Codex, el despliegue E4 y la prueba de recuperación usan el [procedimiento del ciclo de vida supervisado](ANDA_UNOQ_CARINA_LIFECYCLE.md).

Rama `agent/claude/unoq-carina-lab`, creada desde `agent/codex/unoq-v036-perf` (`d995d6a`). Copia de pruebas en la placa: `~/ANDA-UNOQ-carina-lab` (binarios, caché VITURE y ejecuciones propios). `~/ANDA-UNOQ`, `~/ANDA-ROS-AR` y `~/ANDA-UNOQ-v036-perf` no se tocan.

El objetivo es averiguar de dónde vienen la vibración, el desplazamiento del anclaje con cada paso, las divergencias de Carina y las recuperaciones lentas o bloqueadas. El laboratorio separa el SDK, la integración nativa, la competencia por CPU, la latencia, el sistema de coordenadas y el núcleo de ANDA, y añade capas una a una.

## 0. SDK 2.4.3 y lo que enseñó el primer E0 (11-dic)

**SDK.** El laboratorio trabaja con Carina **2.4.3** (`~/anda-sdk/viture-2.4.3`, la misma versión que macOS) y conserva **2.4.1** (`~/VITURE_XR_Glasses_SDK_for_Linux_arm64`) como referencia. Cada versión tiene sus binarios en `.runtime/native/sdk-<V>/`, enlazados por RPATH a su propio directorio; `build` comprueba con `ldd` que no se cruzan (esta comprobación detectó en el primer despliegue que el entorno heredado forzaba 2.4.1). La 2.4.3 trae su propia `libusb`; `libcarina_vio` la carga `libglasses` desde su mismo directorio. Cada ejecución:

- lleva `_sdk243` o `_sdk241` en el nombre de la carpeta;
- guarda `sdk.json` con la versión, la cabecera compilada, las rutas, los SHA-256 de las bibliotecas y de los binarios, y el `ldd`;
- registra el evento `SDK_IDENTITY` con `GetVersionString()` y las `.so` que el proceso cargó de verdad (`/proc/self/maps`). Si la versión pedida y la cargada no coinciden, el informe lo marca;
- usa una caché VITURE propia de cada versión;
- deja un `MANIFEST.sha256` que el Mac comprueba al descargar.

La advertencia de Codex sobre `get_thread_id` era real: 2.4.3 escribe hasta `VITURE_THREAD_ID_COUNT` = 4 enteros y nuestro buffer tenía 2, así que el sondeo y `anda_ar_linux` habrían corrompido la pila. Ahora el buffer tiene 8 enteros iniciados a −1.

**Callback de pose frente a consulta: la diferencia de ~1 m no era un error de Carina.** El header documenta 7 floats `[px,py,pz,qw,qx,qy,qz]`, pero el callback entrega una **matriz 4×4 por columnas**. En los 3 700 callbacks del E0, el elemento 3 vale exactamente 0, y los elementos 0–2 y 4–6 son vectores unitarios ortogonales (|·| = 1 ± 5·10⁻⁴, producto escalar < 2·10⁻⁴). La traza v1 copiaba solo 7 floats, así que la traslación del callback no quedó grabada. Comparando solo rotaciones con `lab_conventions.py`, que estima la relación fija R_cb = A·R_poll·B y el desfase temporal:

- **En reposo**, en las fases de soporte y parada, el callback y la consulta coinciden con un residuo de 0,03° y 1,0°, y el extrínseco B es la identidad. Es la misma estimación expresada en **otro marco de mundo** (A ≈ 50–86°).
- A cambia entre segmentos separados por pérdidas de seguimiento: el marco GL de la consulta se reancla al recuperar.
- En giros y marcha el residuo sube a 3–10°. Hay que confirmarlo con trazas v2 antes de interpretarlo.
- `llegada − marca` del callback vale ~100 ms en todas las fases, frente a 0,25 ms en la IMU y 27 ms en el estéreo. Que sea latencia real o una marca referida a otro instante solo se decide con la traslación completa (v2): `lab_conventions.py` busca el desfase que mejor alinea ambas trayectorias.

Por eso `E2cb` (dibujar con la pose del callback) queda **bloqueada** hasta validar el marco con un E0 en v2. Si se dibujara hoy, las líneas aparecerían en otro mundo.

**Marcas temporales de la consulta.** `get_gl_pose` propaga hasta la última muestra IMU recibida, no hasta el instante de la llamada. La IMU llega a ráfagas, y algunas consultas repiten la pose anterior. El informe usa ahora como instante de cada pose la marca de la última IMU, descarta las repeticiones y muestra la edad de la pose. Así se evitan falsos saltos de velocidad × retardo. Con este criterio, el E0 de 2.4.1 queda en 4,3 saltos/s (p95 1,6 mm) en reposo, 42 saltos/s (p95 8,8 mm) en giros y 22 saltos/s (p95 3,8 mm) en parada.

**Lo que hubo en el E0.** La IMU muestra que la marcha real ocupó solo ~12 s (t = 60–72 s) de los 30 s anunciados, y que en la fase `de_pie` hubo movimiento fuerte. Por eso el informe añade la columna «Actividad IMU», medida y no anunciada. Hubo pérdidas de seguimiento entre t = 27–33 s (al ponérselas), en t = 38 s y en t = 69–74 s (durante la marcha). Con cada recuperación el origen GL saltó varios metros: (0,0,0) → (2,9; −0,8; −4,0) → (0,5; −0,1; −1,2). Es el comportamiento esperado del reanclaje, no una deriva.

## 1. Lo que ya dicen las grabaciones (sin gafas)

Análisis con `tools/carina_lab/lab_analysis.py` sobre las cuatro sesiones del 11-dic (UNO Q) y las dos de macOS V0.3.6 del 10-dic. Todo se calcula sobre `raw_pose`, la pose del SDK **antes** de cualquier transformación de ANDA. Resultados en `Results/unoq-carina-lab-20261211/`.

| | UNO Q (4 sesiones) | macOS V0.3.6 (2 sesiones) |
| --- | ---: | ---: |
| Residuo aceleración VIO − IMU caminando, RMS | 17,6–27,7 m/s² | 1,8 m/s² |
| Correlación VIO/IMU caminando | 0,02–0,04 | 0,35–0,56 |
| Residuo en reposo, RMS | 3,5–8,3 m/s² | 0,7–1,9 m/s² |
| Traslación de alta frecuencia caminando (x/z), RMS | 12–19 mm | 4–6,5 mm |
| Energía de aceleración de traslación | 30–150× la de macOS, 70–80 % entre 9 y 15 Hz | dominada por la marcha (<3 Hz) |

Ambas plataformas se comparan a 30 Hz. La pose de la placa no se repite entre muestras, así que el fenómeno no se explica por poses duplicadas. Con la cabeza casi quieta, la velocidad en z de la placa oscila en diente de sierra con periodo de ~100–130 ms y amplitud de ±0,2 m/s. Eso equivale a correcciones de varios milímetros que se repiten varias veces por segundo y llegan al render. Encaja con lo que se ve: las líneas se trasladan unos centímetros con cada paso y luego se asientan.

Conclusiones provisionales:

1. **El desplazamiento por paso nace en la traslación que entrega Carina en la placa, antes de las matemáticas de ANDA.** La rotación es comparable a la de macOS (auditorías previas). El núcleo puede añadir efectos propios, como realineamientos de rumbo o seguimiento del suelo, pero no explica este diente de sierra.
2. **El IMU de la sesión 152426 no se reanudó tras el reinicio de Nivel 2**, aunque el estéreo sí siguió llegando: `imu=56610` fijo desde 63,4 s y estéreo 1436 → 1603. Después, el segundo Nivel 2 se quedó colgado en `xr_device_provider_stop`: el log termina sin ningún mensaje del SDK. En 151704 el mismo Nivel 2 sí recuperó la IMU, así que el fallo es intermitente. El diario del kernel de ese arranque no registra ninguna desconexión USB, lo que apunta al SDK o a su estado interno y no al enlace físico.
3. **Diferencia de integración con macOS**: macOS registra los callbacks `pose_cb` y `vsync_cb` del SDK y el port Linux pasaba `nullptr`. El SDK documenta un callback de pose a ritmo de cámara (25 Hz) con marca de tiempo. Ese callback permite medir la latencia real del VIO y comparar su pose con la de `get_gl_pose`.
4. Las gafas comparten un hub USB 2.0 con una cámara UVC (`0c45:636b`, puerto 1-1.2). Si esa cámara emite vídeo, compite por ancho de banda con el estéreo.
5. Tres de los cinco disparos de la guardia de divergencia ocurrieron durante giros de cabeza (`gyr` 0,82–1,03 rad/s), con velocidades de traslación de 1,6–1,9 m/s. Queda por ver si el ruido de traslación del punto 1 alimenta falsos positivos de la guardia.

## 2. Hipótesis y qué etapa las separa

| # | Hipótesis | Prueba que la decide |
| --- | --- | --- |
| H1 | El SDK en Linux entrega la traslación con correcciones visibles aunque Carina funcione solo | E0: saltos/s, tamaño del salto y energía 4–20 Hz con el SDK aislado |
| H2 | La competencia por CPU retrasa el VIO (`MsckfVio` al ~95 % de un núcleo) y agranda las correcciones | E0 → E2 → E3 → E4: latencia del VIO (callback de pose) y tamaño de salto frente a la CPU |
| H3 | Registrar `pose_cb`/`vsync_cb`, como hace macOS, cambia el comportamiento del SDK | E0 frente a E0n |
| H4 | La predicción de 12 ms amplifica las correcciones al proyectarlas hacia delante | `pred` frente a pose en `poll.bin`, y E2 frente a E2p0 de forma visual |
| H5 | El render usa poses viejas o desalineadas con el VSync | E2: edad de la pose al presentar y fase frente al VSync |
| H6 | Dibujar con la pose de ritmo de cámara es más estable que con la pose IMU propagada | E2 frente a E2cb, de forma visual y con trazas |
| H7 | Sistema de coordenadas o marco IMU/cuerpo erróneo | `lab_analysis` estima la rotación IMU→cuerpo; el fenómeno aparece ya en `raw_pose` |
| H8 | La IMU no vuelve tras recrear el proveedor y `stop()` se bloquea después | E5 y E5d: `IMU_RESUMED` / `IMU_DEAD_AFTER_RECREATE` / `SDK_HANG` |
| H9 | La guardia de divergencia dispara por el ruido de traslación y provoca pérdidas que Carina no tendría | E1 en modo `observe`: disparos registrados sin reset; ¿se recupera solo Carina? |

## 3. Etapas

| Etapa | Qué corre | Render | Python | Recuperación |
| --- | --- | --- | --- | --- |
| E0 | `carina_probe`: callbacks del SDK y `get_gl_pose` a 500 Hz | no | no | no |
| E0n | E0 sin callbacks de pose ni de VSync | no | no | no |
| E1 | `anda_ar_linux --headless` | no | no | observación |
| E2 | `anda_ar_linux` con ancla fija en el suelo (`--diag-anchor`) | GLES | no | observación |
| E2cb / E2p0 | E2 dibujando con la pose del callback VIO o sin predicción | GLES | no | observación |
| E3 | E2 + carga sintética (2 hilos al 45 %) | GLES | no | observación |
| E4 | ANDA completo (`anda-unoq record --eco --direct`) + trazas | GLES | sí | normal |
| E5 / E5d / E5r | `carina_probe` recreando el proveedor cada 15 s (sin pausa o con 1,5 s) o con reset cada 10 s | no | no | scripted |

En modo observación, las guardias registran el disparo y siguen ocultando las líneas, pero no ejecutan resets ni reinicios. Así se ve si Carina se recupera solo. Solo se usa en el laboratorio. E4 conserva todas las protecciones de ANDA.

## 4. Qué se graba y cuánto cuesta

`trace/` (formato en `native/carina_lab/lab_trace.hpp`, lector en `tools/carina_lab/lab_trace.py`):

- `imu.bin`: cada muestra IMU (~1000 Hz), con marcas del SDK y monotónica.
- `stereo.bin`: cada fotograma estéreo (~25 Hz), con brillo y textura de cada cámara.
- `posecb.bin`: pose del VIO a ritmo de cámara, con su marca de tiempo.
- `vsync.bin`: VSync de las gafas.
- `poll.bin`: cada `get_gl_pose`, con duración, estado, pose y pose predicha.
- `render.bin`: cada cuadro, con pose usada, edad y si hubo contenido.
- `lab_events.jsonl`: llamadas al SDK con duración, reinicios, guardias, hilos USB del SDK y log nativo.

Además: `markers.jsonl` (fases del guion), `system.jsonl` (CPU por hilo, frecuencia y temperatura a 1 Hz con reloj monotónico), `run.json` y logs.

Los callbacks solo copian 40–92 bytes a memoria; un hilo vuelca a disco cada 200 ms. Una ejecución de ~100 s ocupa ~10 MB (E0 a 500 Hz) o ~5 MB (E1–E4). Todos los tiempos usan `CLOCK_MONOTONIC`, el mismo reloj que usan el runtime Python y las marcas de fase, lo que permite alinear trazas, sesión ANDA y CPU sin ajustes.

## 5. Procedimiento físico

Necesitas las gafas conectadas a la placa, un soporte fijo donde dejarlas apuntando a una zona con textura (mesa con objetos, no una pared lisa), un pasillo de unos 6–8 m y el Mac con sonido para oír las instrucciones. Comprueba que nadie más use las gafas ni la placa.

Una vez, desde el Mac:

```bash
cd /Volumes/HumanDev/ANDA/worktrees/agent-claude-unoq-carina-lab
```

```bash
tools/carina_lab/carina-lab-mac deploy
```

Todas las pruebas usan **SDK 2.4.3** salvo que añadas `--sdk 2.4.1`. Antes de empezar puedes comprobar lo instalado con `tools/carina_lab/carina-lab-mac sdks`.

Cada prueba es un comando. El Mac dice en voz alta cada fase; sigue las instrucciones. Al terminar descarga los datos a `Results/unoq-carina-lab-20261211/runs/` y muestra el informe. `Ctrl-C` detiene la prueba y conserva lo grabado.

El guion `estandar` (~100 s) consta de: gafas en el soporte 15 s → ponértelas 10 s → quieto de pie 10 s → giros de cabeza 15 s → caminar 30 s → parada 10 s.

**Bloque 1 · Carina aislado (≈ 15 min).** Decide H1 y H3 y valida el marco del callback. En el soporte deja las gafas **en su posición normal** (patillas abiertas, lentes hacia la zona con textura), no boca abajo: así la fase de soporte es comparable entre ejecuciones y versiones.

```bash
tools/carina_lab/carina-lab-mac run E0
```

```bash
tools/carina_lab/carina-lab-mac run E0n
```

Referencia con la versión anterior, mismo guion y mismo recorrido:

```bash
tools/carina_lab/carina-lab-mac run E0 --sdk 2.4.1
```

**Bloque 2 · Capas nativas (≈ 15 min).** Decide H2, H5 y H9. En E2 verás un rectángulo verde fijo en el suelo, a ~1,8 m delante del punto donde arrancó el seguimiento. Míralo mientras caminas y anota si se desplaza con cada paso.

```bash
tools/carina_lab/carina-lab-mac run E1
```

```bash
tools/carina_lab/carina-lab-mac run E2 --script marcha
```

```bash
tools/carina_lab/carina-lab-mac run E3 --script marcha
```

**Bloque 3 · Fuente de pose del render (≈ 10 min, comparación visual).** Decide H4 y H6. Haz las tres seguidas con el mismo recorrido y anota cuál se ve más fija.

```bash
tools/carina_lab/carina-lab-mac run E2 --script marcha --note "A/B render"
```

```bash
tools/carina_lab/carina-lab-mac run E2p0 --script marcha
```

`E2cb` está bloqueada hasta que `lab_conventions.py` valide el marco del callback con un E0 de 2.4.3 (sección 0).

**Bloque 4 · ANDA completo (≈ 5 min).** Referencia instrumentada con las mismas medidas.

```bash
tools/carina_lab/carina-lab-mac run E4
```

**Bloque 5 · Recuperación (≈ 6 min, gafas quietas en el soporte).** Decide H8. Si una prueba termina con `SDK_HANG`, la sonda sale sola tras 8 s; espera a que el informe aparezca.

```bash
tools/carina_lab/carina-lab-mac run E5
```

```bash
tools/carina_lab/carina-lab-mac run E5d
```

```bash
tools/carina_lab/carina-lab-mac run E5r
```

Opcional: `run E0 --script oclusion` (tapar y destapar las cámaras) mide la recuperación visual sin tocar el USB.

Entre pruebas, deja las gafas en el soporte. Si algo falla, `tools/carina_lab/carina-lab-mac fetch` descarga lo que haya y `tools/carina_lab/carina-lab-mac report` rehace el informe de todas las ejecuciones.

**Espacio en la placa.** Quedan ~840 MB; cada E0 ocupa ~8 MB y un E4 bastante más. `run` se niega a empezar con menos de 400 MB libres. Las ejecuciones descargadas se verifican con SHA-256. Para liberar espacio, primero lista lo que se puede borrar:

```bash
tools/carina_lab/carina-lab-mac prune
```

y después bórralo de la placa (solo lo ya descargado y verificado):

```bash
tools/carina_lab/carina-lab-mac prune --yes
```

## 6. Cómo leer el informe

| Columna | Qué indica |
| --- | --- |
| Saltos/s, salto p95, mm/s corregidos | Correcciones de traslación que no corresponden a ningún movimiento físico posible (más de 1 mm de residuo a 500 Hz). Es la medida directa del desplazamiento del anclaje. |
| Retardo del salto p50 | Tiempo desde la llegada del último fotograma estéreo hasta la corrección. Si crece con la carga, la corrección llega tarde por CPU. |
| Latencia VIO p50 | Llegada del callback de pose menos la marca de tiempo de su fotograma. |
| cb−poll p95 | Diferencia entre la pose del VIO y la pose IMU propagada en el mismo instante. |
| Acc 4–10 / 10–20 Hz | Energía de aceleración de traslación: en macOS es baja; en la placa domina. |
| Edad de pose del render p95 | Antigüedad de la pose cuando se presenta el cuadro. |
| IMU congelada | Segundos sin IMU mientras el estéreo sigue llegando. |

Reglas de decisión:

- Si E0 ya muestra saltos y energía alta, el origen está en el SDK y su VIO en esta placa (H1). Entonces E0n separa el efecto de los callbacks y E5 el de la recuperación.
- Si E0 sale limpio y E3 o E4 no, la causa es la carga (H2).
- Si E2cb se ve más fijo que E2 y las trazas lo confirman, la integración debe dibujar con la pose de ritmo de cámara más una extrapolación propia (H6). Ese cambio no oculta nada; cambia de qué estimación del SDK se dibuja.

## 7. Análisis en el Mac

```bash
tools/carina_lab/carina-lab-mac report
```

```bash
/Volumes/HumanDev/ANDA/anda_env/ros2_ws/.pixi/envs/default/bin/python3 tools/carina_lab/lab_analysis.py "/Volumes/HumanDev/ANDA/Arduino Recordings/session_20261211_152646" /Volumes/HumanDev/ANDA/ANDA-V036-Recordings/session_20261210_152316
```

`lab_analysis.py` funciona con cualquier sesión ANDA (`poses.jsonl` de macOS o UNO Q). `lab_report.py` lee las trazas del laboratorio. Las sesiones E4 incluyen además la sesión ANDA completa en `session/`, de modo que el replay del núcleo (`anda-unoq benchmark`) puede ejecutarse con exactamente las mismas poses que vio el render.

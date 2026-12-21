# Plan: encontrar por qué las líneas en UNO Q no se sienten como en macOS

Estado al 2026-12-11. Rama `agent/claude/unoq-v036` (worktree `agent-claude-unoq-audit`), último commit `f1ea5e1`. Nada publicado ni etiquetado.

## Síntoma (caminata tras `f1ea5e1`)
- Las líneas ya son más estables y aparecen más rápido que antes, pero **no como en macOS**.
- Siguen temblando algo y se colocan peor que en macOS (también se nota en el video exportado).
- Pregunta del usuario: ¿el procesador va al límite?, ¿el SDK de VITURE rinde peor en Linux arm64?, ¿otra cosa?

## Lo que ya sabemos (medido)
- Pose UDP a 30 Hz reales (mediana 33,3 ms, p95 35,8 ms) con gafas quietas.
- Callbacks en reposo: IMU ~955/s, estéreo ~25/s, sin resets de Carina.
- `verify_unoq_v036` (841 pasos sintéticos) es equivalente a la línea base de macOS: la lógica del core no difiere con la misma entrada.
- En el Mac, `plan_ms` p95 = 6,9 ms. **Aún no medido en la placa.**
- Auditoría v0.3.3: ~260 % de 400 % de CPU. v0.3.6 no se ha medido.

Conclusión parcial: la matemática es igual; la diferencia debe venir de (a) la **entrada** (calidad/latencia de la pose del SDK), (b) la **carga/tiempos** (CPU, planificación de hilos, render) o (c) el **render/pantalla**. Hay que separarlas con datos, no con hipótesis.

## Hipótesis
| # | Hipótesis | Cómo se vería |
|---|-----------|---------------|
| H1 | CPU saturada: el core Python, el puente nativo y el render compiten | un núcleo al 100 %, `plan_ms` alto, bucle de 60 Hz con saltos, UDP de escena irregular |
| H2 | Render GLES/SDL en Adreno 702 sin frame pacing estable | `dt` entre frames con picos, vsync/modo de pantalla distinto, latencia pose→pantalla alta |
| H3 | Pose del SDK Linux más ruidosa o con más latencia que macOS | desviación típica de posición/yaw en reposo mayor que en el Mac; saltos; estado ≠ 0 intermitente |
| H4 | Confirmación de suelo/líneas más lenta por pose peor o menos muestras útiles | tiempo hasta primeras líneas y hasta líneas nuevas mayor que en el Mac con la misma caminata |
| H5 | Throttling térmico o gobernador de CPU | `system.jsonl`: MHz bajando, temperatura alta |
| H6 | Diferencia de SDK (versión, parámetros Carina, frecuencia estéreo) | tasas de callback/estado distintas a macOS; ver changelog del SDK |

## Plan por fases

### Fase 0: analizar la caminata que ya existe (sin tocar nada)
1. Traer la última sesión de `~/anda-recordings/session_*` a `/Volumes/HumanDev/ANDA/Arduino Recordings/` (la contraseña va solo por `UNOQ_PW` a `uq.sh`; no se escribe en ningún archivo).
2. Con `system.jsonl`: CPU por núcleo y por hilo (`anda_ar_linux` vs `python`), MHz, temperatura, `viture_usb`. Responde H1 y H5.
3. Con `poses.jsonl`: jitter de dt, % de status 0, saltos de pose, ruido en los tramos casi quietos, velocidad angular frente a posición. Responde H3.
4. Con `states.jsonl` y `metrics`: `plan_ms`, tiempo hasta primeras líneas, frecuencia de actualización de líneas. Responde H4.
5. Con `native.log`: eventos Level/Divergence, "frozen", tiempos de cierre.
6. Comparar con una sesión de macOS equivalente (`ANDA-V03x-Recordings/`) usando las mismas métricas.

### Fase 1: separar entrada, cálculo y render con *replay*
- **A. Pose de UNO Q → core en el Mac** (`poses.jsonl` reproducido en el core del Mac). Si en el Mac las líneas salen mal, el problema es la **pose del SDK Linux** (H3/H6). Si salen bien, el problema es la placa (H1/H2/H5).
- **B. Pose de macOS → core en la placa**, mismo replay. Si en la placa se ve mal con una pose buena, es **carga o render** de la placa.
- Dato clave: la comparación A/B decide el camino sin necesidad de otra caminata.

### Fase 2: medir la placa bajo carga real
- Perfil por hilo con `top -H`/`pidstat`, y `py-spy` (si cabe en disco) sobre el core.
- Añadir al puente nativo un histograma de `dt` de frames y de latencia pose→render, escrito a `native.log`/`metrics`. Hoy no se mide.
- Contar escenas UDP recibidas por el nativo por segundo y su edad.
- Ver si el hilo de render comparte núcleo con el hilo del SDK.

### Fase 3: pruebas controladas (solo si la fase 0/1 apuntan a la placa)
- Gobernador `performance` y frecuencias fijas (requiere permisos: **preguntar al usuario**, no se usó sudo).
- Prioridad/afinidad de hilos (`nice`, `taskset`, `SCHED_FIFO` para render y SDK) para aislar del core Python.
- Resolución/modo de pantalla de las gafas y vsync en SDL/EGL frente a lo que hace macOS (60 Hz, 3D SBS).
- Reducir trabajo del core que no cambia matemáticas (frecuencia de métricas, logs, grabación) para probar sensibilidad. **Solo para diagnosticar**, no optimizar todavía.

### Fase 4: si apunta al SDK
- Comparar versiones y notas del SDK macOS vs Linux ARM64, parámetros de `xr_device_provider` y tasas de callback.
- Revisar si en macOS se activa algo que en Linux no (calibración, modo de pantalla, frecuencia estéreo/IMU).
- Preparar un reporte para VITURE con datos (ruido en reposo, latencia, resets).

## Criterios de decisión
| Resultado | Siguiente paso |
|-----------|----------------|
| Replay A malo en Mac | atacar pose/SDK (Fase 4) |
| Replay A bueno, Replay B malo en placa | atacar carga/render (Fase 2-3) |
| CPU sostenida >85 % en un hilo | reparto de hilos/optimización dirigida |
| Frecuencia baja o temperatura alta | térmico/gobernador |
| Ruido en reposo mayor en Linux con CPU holgada | SDK/parámetros |

## Pendiente heredado
- Primer ~2 s de cada sesión en tracking lost (arranque), sin investigar.
- Watchdog de cierre forzado sin probar contra un SDK colgado de verdad.
- `~/ANDA-UNOQ` en la placa no es un clon git: `anda-unoq update` no funciona ahí.
- `anda-unoq test` falla en la placa por `rclpy` (excluir `test_v034_auditory.py`).
- Disco de la placa al 95 %; no se borró nada; el sudo pide contraseña (no se usó).
- **Publicar, etiquetar `unoq-v0.2.0-preview` y consolidar en `platform/hardware` siguen pausados** hasta que la caminata sea satisfactoria.

## Reglas que siguen vigentes
- No interferir con el trabajo del compañero (kernel/audio, su sesión de Claude en la placa).
- Sin contraseñas en código, docs, repo ni chat. SSH solo con `UNOQ_PW` y `uq.sh` (en el scratchpad de sesión; si no existe, recrear el wrapper con `SSH_ASKPASS`).
- Sin líneas simuladas: sin tracking o sin suelo confirmado, negro puro.
- Rama temporal `agent/claude/...`, commits `tipo(área): resumen` con trailer de coautoría, merge `--no-ff` solo tras pasar tests. Sin force-push.
- Las pruebas físicas con gafas son del usuario; yo hago las pruebas headless por SSH.

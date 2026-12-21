# Metrónomo adaptativo para ANDA LAB (UNO Q): prototipo y evaluación

Estado: **prototipo aislado, probado solo en el Mac con sesiones grabadas**. No se ha usado la placa ni las gafas, y no se ha
tocado `./anda-probar`, `./anda-libre`, `./anda-demo`, `~/ANDA-LAB`, `~/anda-audio-dp24` ni `~/anda-oficina-audio`.
Todo vive en `research/anda_lab_adaptativo/` y `scripts/anda-adaptativo-prueba`. Sin commit.

## Conclusión corta

- **Viable con el IMU, no con la pose del motor.** La pose Lite es limpia como señal (200 Hz exactos, huecos ≤ 6 ms, 98–99 % válida),
  pero su oscilación vertical pierde pasos (≈ 80 % de los que ve el IMU) y casi nunca da «marcha estable» (0–36 % del tiempo andando).
- **El controlador del Mac sirve tal cual** (`AdaptiveMetronomeController`: tope +10 %, paso máx. 0,8 BPM / 2,5 s, banda muerta,
  confianza mínima). Solo cambia la fuente de cadencia.
- **No se puede validar la exactitud con los datos que hay**: los tramos de marcha miden 2–6 s a ~0,5 m/s, con giros en el sitio.
  Falta una grabación con marcha continua (≥ 30 s) y una verdad externa de pasos. Hasta entonces la prueba física solo comprueba
  que el lazo se comporta (no que la cadencia sea exacta).
- **El reproductor con BPM variable funciona sin cortes ni clics** (comprobado sobre el PCM generado). Falta la fuente del IMU en vivo
  en la placa: es el único hueco técnico real para pasarlo al programa final.

## 1. Decisión: qué señal alimenta la cadencia

| Opción | Qué hay en la placa | Veredicto |
|---|---|---|
| Pose del motor (`motor.jsonl`, eje z) → `GaitCadenceTracker` del Mac | 200 Hz; el rastreador se diseñó a 60 Hz y aquí se diezma por tiempo | Pierde pasos; marcha estable casi nunca |
| **IMU (acelerómetro, ~1000 Hz en `sensores_1.bin`)** → detector nuevo `ImuStepTracker` | el motor ya lo recibe; `lab_run` lo ve como `imu` en cada paquete de pose | **Elegida** |

Motivo: en 5 sesiones de marcha el IMU encuentra más pasos que la pose, no depende de que el motor siga bien, y no necesita la altura
(z) que el motor suaviza. La pose se usa solo como **interruptor de seguridad**: si el motor pierde el seguimiento, el BPM se congela.

## 2. Evaluación offline (sesiones del 14-dic de la placa)

Datos: `Results/anda-lab-20261214/sesiones/` (11 sesiones con `motor.jsonl`; solo 6 conservan `sensores_1.bin`; de ellas, 3 con marcha).
Los comandos están en `scripts/anda-adaptativo-prueba`; la tabla sale de `comparar_senales.py` y `eval_motor.py`.

**Calidad de la pose como señal.** Mediana 200,0 Hz, p99 del intervalo 5,0–5,1 ms, máximo 5,9–6,0 ms, válida 98–99 %. No es un problema
de tasa ni de huecos: los 60 Hz del Mac se obtienen diezmando.

**Pasos por tramo de marcha** (velocidad horizontal > 0,25 m/s; la cadencia de la tabla incluye arranque y frenada, por eso es baja):

| Sesión | Tramos | Marcha (s) | Pasos pose | Pasos IMU | Pose / IMU |
|---|---|---|---|---|---|
| 03 Marcha 1 m | 5 | 11,2 | 9 | 11 | 82 % |
| 04 Marcha 3 m | 5 | 23,5 | 27 | 32 | 84 % |
| verificación de anclaje | 4 | 21,3 | 19 | 24 | 79 % |

Sesiones 07–09 (Marcha 1 m, 3 m, Escala 3 m, sin `sensores_1.bin`): solo pose; 39–75 spm por tramo y CV de intervalos 19–37 %. Con la
pose, «marcha estable» ocurre el 0 % (03, 07), 30 % (04), 36 % (08) y 32 % (09) del tiempo andando. El controlador necesita estable
para fijar la línea base: con la pose, en 2 de 5 sesiones no la fija nunca.

**Falsos positivos del IMU.** Sesión 01 (estabilidad) y 02 (rotación de cabeza), 55 s cada una: **0 pasos**; el BPM no se mueve de 50.

**Controlador sobre IMU** (`replay_sesion.py`, arranca en 50 BPM como las pruebas de oficina):

| Sesión | Línea base | Tope (+10 %) | BPM final | Cambios | Máx. salto tras el primero | Violaciones del tope |
|---|---|---|---|---|---|---|
| 04 Marcha 3 m | 78,9 spm | 86,8 | 85,2 | 6 | 0,8 | 0 |
| verificación de anclaje | 72,3 spm | 79,5 | 78,3 | 4 | 0,8 | 0 |
| 03 Marcha 1 m | no se fija (tramos de ~2 s) | — | 50 | 0 | — | 0 |

Observación para el responsable: la cadencia medida de Miguel en estas sesiones (≈ 72–79 spm) es muy superior al metrónomo fijo de
50 BPM de las pruebas de oficina. Un adaptativo lo llevaría a ~76–83 BPM (+5 %).

**Límites de la evaluación.** (1) Sin verdad externa: pose e IMU se comparan entre sí; que el IMU vea más pasos es coherente con
la cinemática (0,48 m/s a ~82 spm ⇒ ~0,35 m por paso) pero no es una medida. (2) Tramos de 2–6 s: no se ven derivas ni regímenes
estables. (3) Un solo participante y poco material con IMU. (4) El primer cálculo mostraba 4 pasos de pose frente a 7 del IMU por tramo; con
la velocidad por ventana de 1 s y el rastreador completo la proporción es la de la tabla (≈ 80 %): la pérdida de pasos por tramo corto
depende de cuándo empieza el tramo, así que la cifra fiable es el total.

## 3. Lo que se reutilizó y lo que es nuevo

Reutilizado sin cambios (importado de `src/anda_ar_v03`): `AdaptiveMetronomeController`, `AdaptiveCueConfig`, `GaitCadenceSnapshot`,
`BiquadButterworth`; y `beat`/`pack` de `anda_audio.py` (timbre Madera, S24_LE) para que suene igual que el fijo.

Nuevo (`research/anda_lab_adaptativo/`):

| Archivo | Para qué |
|---|---|
| `cadencia_imu.py` | `ImuStepTracker`: |a| diezmado a 100 Hz, paso banda 0,6–2,6 Hz, máximos con prominencia ligada a la amplitud, intervalos 0,34–1,75 s, cadencia por mediana, confianza por CV, «estable» tras 2,8 s |
| `adaptativo.py` | `AdaptativoLab`: IMU + estado del motor → controlador a 30 Hz. Se queda quieto sin seguimiento (`sin_seguimiento`) o sin IMU 0,5 s (`sin_imu`) |
| `reproductor.py` | `Planificador` + reproductor ALSA: el BPM se decide al comienzo de cada pulso; el periodo se acumula en muestras (fase continua); rampa 6 BPM/s; órdenes por UDP `127.0.0.1:50071` (`bpm 63.5`); `--log` registra cada pulso |
| `replay_sesion.py`, `eval_motor.py`, `comparar_senales.py` | evaluación offline |
| `escuchar_sesion.py` | WAV del metrónomo tal como habría sonado en una sesión (se oye en el Mac) |
| `test_adaptativo.py` | 8 pruebas, todas pasan |
| `scripts/anda-adaptativo-prueba` | `pruebas`, `simular`, `escuchar`, `pose`; no toca la placa |

**Sin cortes ni clics (verificado en el PCM).** Cada pulso dura 10 560 muestras y acaba con la envolvente en 0; el periodo mínimo (140 BPM)
es 20 571 muestras, así que cambiar el BPM entre pulsos no puede cortar ni solapar. La prueba genera 40 s con dos cambios de BPM (50→83→60) y
comprueba: fronteras de pulso en silencio (|x| < 10⁻³), salto máximo entre muestras ≤ el del propio timbre, BPM dentro de los extremos y
rampa ≤ 6 BPM/s. Latencia de una orden: hasta un pulso (≈ 1,2 s a 50 BPM).

**Salto inicial.** El controlador del Mac fija la línea base +5 % de golpe (aquí 50→83 BPM). El reproductor lo suaviza con rampa de 6 BPM/s
(~5,5 s, unos 8 pulsos). Es una decisión mía; el responsable debe confirmar si prefiere el salto único del Mac o un arranque a la cadencia ya medida.

## 4. Pruebas automáticas hechas en el Mac

`scripts/anda-adaptativo-prueba pruebas` → 8 pruebas OK: rampa y límites del planificador; fase continua (sin deriva en 200 pulsos);
flujo sin cortes ni clics; marcha sintética a 100 spm (cadencia 90–110, tope = línea base ×1,10, pasos ≤ 0,8 BPM y ≥ 2,5 s); quieto
sin seguimiento y sin IMU; parado sin pasos; bajada de cadencia; replay real (sesión 04 sin violaciones; sesiones 01 y 02 sin pasos).
No se ejecutaron las pruebas del resto del repo (no se tocó nada de `src/`). Nota: al probar `escuchar` sonó ~20 s por los altavoces del Mac.

## 5. Qué falta para pasarlo al programa final

1. **Fuente de IMU en vivo en la placa** (bloqueante). `lab_run` recibe `imu` dentro de cada paquete de pose; hay que llamar a
   `AdaptativoLab.push_imu` ahí (un segundo consumidor, sin tocar el motor ni el grabador) o leer del `anda_tap`. Leer el
   `sensores_1.bin` en vivo no sirve: el grabador lo escribe con un búfer de 256 KB (≈ 3–4 s de retraso).
2. **Verdad de pasos y marcha continua.** Grabar ≥ 3 caminatas de 30–60 s por participante (pasillo), con pasos contados (vídeo o
   cuenta manual por tramos) y, si es posible, a cadencias distintas. Ajustar `walk_rms` (0,22 m/s²) y la prominencia con eso: hoy son
   valores de una sola persona. Repetir `comparar_senales.py` y fijar un criterio de aceptación (p. ej. error de cadencia ≤ 5 % en ≥ 90 % de ventanas).
3. **Integración del reproductor**: pasar `metronomo iniciar` a `reproductor.py --bpm N` (misma unidad systemd y `BindsTo`), enviar
   el BPM por UDP desde el proceso que hospede `AdaptativoLab`, y decidir el modo (`fixed`/`auto_fixed`/`adaptive`) como opción de
   `anda-probar`, apagado por defecto. Registrar BPM, cadencia y estado en el `lines.jsonl`/sesión para auditar cada prueba.
4. **Prueba física corta** (solo cuando el responsable la autorice y la placa esté libre según `COORDINACION_AGENTES.md`): 3–5 min,
   verificar audio continuo e imagen estable con el reproductor nuevo en modo C, y que el BPM se congela al cubrir las gafas / perder seguimiento.
5. **Decisión clínica pendiente**: salto inicial vs. rampa; +5 % de empuje y +10 % de tope se heredan del Mac, sin validación para este público.

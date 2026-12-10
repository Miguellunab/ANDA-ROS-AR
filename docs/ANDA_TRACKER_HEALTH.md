# ANDA — salud del tracker y recuperación sin recalibrar (`research/robust-walking-heading`)

Objetivo: cuando Carina deja de ser fiable (deriva, saltos, pérdida), ANDA lo **detecta**, **oculta las líneas** (negro, nunca líneas inventadas), **se recupera sola** y conserva la **calibración del usuario**: mismo tamaño de líneas, suelo a la misma altura relativa y rumbo coherente, sin recalibrar.

## Diagnóstico que motivó el módulo (sesión `20261210_140707`)

Mirada casi vertical (80–88°) sobre suelo blanco liso. Carina divergió entre 37 y 45 s: trayectoria de 12.4 m frente a ~3 m reales (por pasos), velocidades de 1.8–5 m/s, altura de cabeza entre 0.27 y 2.7 m. El estimador siguió fielmente la pose corrupta: 17 realineaciones y pérdida total a los 53.9 s sin recuperación. La causa raíz (suelo sin textura + mirada vertical) es una **hipótesis** coherente con los datos, no está demostrada.

## Arquitectura (capa de defensa en profundidad)

| Pieza | Archivo | Qué hace |
|---|---|---|
| `TrackerHealthMonitor` | `tracker_health.py` | Estados HEALTHY / DEGRADED / LOST. Salto (>0.12 m en 0.1 s), velocidad (>1.5 m/s en 0.5 s), velocidad vertical (>0.30 m/s), desvío vertical respecto a una referencia lenta, velocidad fantasma con IMU quieta y pose obsoleta. Histéresis: recupera tras 1.2 s limpios. |
| `YawBridge` | `tracker_health.py` | Integra el giroscopio alrededor de la gravedad: da el giro de la cabeza durante la pérdida aunque el marco de Carina cambie (error mediano 0.8–2.9° cada 6 s). |
| Seguidor de suelo | `spatial_core.py` | `z_suelo = z_ref − H`, con `H` la altura de calibración **conservada**; `z_ref` se mueve despacio (0.05 m/s) y solo con tracker sano. |
| Recuperación | `spatial_core._apply_recovery` | Restablece suelo, rumbo y líneas sin pedir calibración; evento `TRACKER_RECOVERED`. Bloqueo de realineaciones 1.5 s tras recuperar. |
| Estimador de rumbo | `heading_estimator.py` + `spatial_core` | Mantiene el gait_cycle; añade guardas de evidencia (ver abajo). |

### Regla de rumbo tras recuperar (medida con marcha real)

Con huecos de 1.5 / 3 / 5 s sin tracking, el rumbo previo envejece rápido (error mediano 27 / 44 / 58°) y la **mirada** es mejor prior (15°). Por eso: se conserva el rumbo previo solo si el hueco ≤ 2 s y coincide con la mirada (≤ 30°); en otro caso se reancla a la mirada. Si el marco de Carina cambió (`gen`), el giro se transporta con el puente giroscópico. Parámetros: `health_keep_heading_max_s`, `health_keep_heading_agree_deg`.

### Guardas del estimador de rumbo

* Vía rápida (media zancada): se descarta si σ > 20° (`heading_fast_max_sigma_deg`). Evita el realineo de 32.1 s de la sesión 140707 (σ = 35.7° en pausa).
* Sin evidencia por debajo de 0.10 m/s (`heading_min_speed_mps`).
* Confirmación 0.35 → **0.25 s** (`heading_confirm_s`): respuesta a giros más rápida (p90 4.5 → 2.8 s) con casi las mismas realineaciones innecesarias.

## Alturas separadas

* `user_stature_m`: estatura (futuro: app móvil). `physical_eye_height_m`: altura real de las gafas = 0.97 × estatura (1.70 m → 1.65 m).
* `eye_height_m`: altura de **render** (confort visual). Por defecto 1.303 × la física (1.65 m → 2.15 m).
* Ejemplo: `scripts/anda-v034 run --estatura 1.70` o `--eye-height 2.15` (explícito, tiene prioridad). `resolve_heights()` en `calibration.py`.
* La recuperación conserva `H` (altura de render), por lo que el tamaño de líneas no cambia tras una pérdida.

## Uso en campo

* `--salud on|off` al arrancar; tecla **[J]** alterna en vivo (el HUD del visor muestra `SALUD: OK/DEGRADADO/PERDIDO/OFF`). Todo se registra: evento `TRACKER_HEALTH_GUARD`.
* En `states.jsonl`: `tracker_health`, `tracker_health_reason`, `tracker_risk`, `floor_h_target_m`, `z_floor_m`, `tracker_guard_on`. En eventos: `TRACKER_DEGRADED`, `TRACKER_RECOVERED`, `FRAME_RESET_DEFERRED`.
* Corrección de `--audio`: el YAML de lanzamiento convertía `true` en booleano y el nodo declaraba texto (`v03_node` abortaba). Los cuatro parámetros `auto|true|false` usan ahora tipado dinámico y el launch los envía como texto. Verificado con `rclpy`: antes `InvalidParameterTypeException`, ahora carga.

## Resultados offline

* Falsas alarmas: 0 en las 3 sesiones limpias (161436, 081807, 090021).
* Inyección en esas 3 sesiones: deriva vertical detectada en ~1.1 s y recuperada en ~4.3 s; salto de 0.6 m detectado al instante; ráfaga de 2.5 m/s en ~0.5 s. Altura tras recuperar 2.14–2.18 m (objetivo 2.15) frente a 2.9–3.3 m sin guarda en la deriva.
* Pérdida de 2.5 s + marco nuevo girado: error de rumbo tras recuperar 1.4–8.3° con guarda frente a 6–62° sin ella.
* Sesiones con fallos reales: la guarda anticipa las pérdidas (p. ej. 120354: aviso 34.6 s, pérdida 35.4 s; 093711: 40.1 vs 41.0 s) y oculta un 0–6 % extra (15 % en 140707, la sesión divergente). Ojo: en 3 sesiones el episodio inicial aparece como `0.0s DEGRADED` por una pérdida de arranque; es normal.
* Inyección de fallos (deriva vertical, salto, ráfaga de velocidad, pérdida con marco nuevo girado): ver `results_tracker_health/results.md`.
* Barrido de variantes del estimador sobre tramos sanos: `results_robust_v2/heading_sweep.md`.
* Replay completo de 140707: sin guarda, 20 realineaciones; con guarda, 8, y las líneas reaparecen con la altura de calibración tras cada recuperación.

## Limitaciones

* La guarda no arregla la causa: si Carina diverge, las líneas se ocultan hasta recuperar (en 140707 el tracking real se perdió definitivamente a los 53.9 s; sin recuperación nativa no hay nada que recuperar). La recuperación nativa de Antigravity es complementaria.
* Con mirada casi vertical prolongada sobre suelo liso el tracker puede volver a fallar: se recomienda mirar más adelante (pitch < ~72°). Aviso al usuario aún no implementado.
* El puente giroscópico acumula deriva en huecos largos; por eso la regla prefiere la mirada.
* Los umbrales provienen de 9 sesiones de una sola persona/entorno; hay que revalidarlos con más usuarios.
* La métrica de rumbo usa como referencia el movimiento medido, no verdad-terreno.

## Integración con la recuperación nativa de Antigravity (AGY)

Contrato: Python solo consume `status`, cambios de `gen` e `imu`; **no se tocó el código nativo**. Si AGY fuerza `status=1` y reinicia Carina, esta capa lo trata como una pérdida: mantiene negro, espera estabilización y reancla con el puente giroscópico. Posibles conflictos de fusión: `v03_node.py`, `launch/anda_v030.launch.py`, `calibration.py`, `scripts/anda-v034`. Al sincronizar: (1) rebasar sobre la base común, (2) ejecutar `scripts/anda-v034 test` y `python -m anda_ar_v03.lab_tracker_health all`, (3) revisar umbrales si la recuperación nativa cambia la cadencia de `gen`.

## Lista de prueba física

1. `scripts/anda-v034 record --audio --estatura 1.70` (debe arrancar con audio).
2. Caminar 1–2 min con mirada natural; confirmar `SALUD: OK` y líneas estables.
3. Repetir con mirada baja (suelo liso) para provocar fallos; observar negro → líneas de vuelta con el mismo tamaño y rumbo coherente.
4. Repetir con `--salud off` (o tecla [J]) para comparar.
5. Marcar incidencias con [M]; revisar `TRACKER_*` en eventos y `tracker_health` en `states.jsonl`.
6. Un giro franco de ~90° a ritmo normal: respuesta esperada ≈ 1–3 s.

## Reproducir

```bash
python -m anda_ar_v03.lab_tracker_health all --out docs/results_tracker_health
python -m anda_ar_v03.lab_heading_sweep --out docs/results_robust_v2
```

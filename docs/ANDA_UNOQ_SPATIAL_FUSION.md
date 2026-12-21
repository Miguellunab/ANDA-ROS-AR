# ANDA UNO Q · Fusión espacial IMU + Carina (experimental)

Rama `agent/claude/unoq-spatial-fusion` (base `agent/claude/unoq-carina-lab`, Carina 2.4.3).
Estado: **experimental, validada por replay y simulación; sin probar todavía con las gafas**.
Desactivada por defecto (`--spatial-fusion off`): sin la opción, el binario se comporta exactamente como antes.

## 1. Diagnóstico: de dónde viene el temblor

Con las grabaciones E0, E0n, E2, E2p0 y E4 (`Results/unoq-carina-lab-20261211/runs`), la pose de `get_gl_pose` tiene tres defectos que se ven como «la referencia vibra y se desplaza unos centímetros con cada paso»:

1. **Diente de sierra de traslación.** El SDK propaga la pose con la IMU hasta la última muestra recibida, pero la velocidad que usa es mala. En reposo deriva unos −50 mm/s entre actualizaciones del VIO (~50 ms) y vuelve 2–4 mm en cada actualización. Al caminar, el error es de varios cm por paso. La latencia del VIO es de 45–110 ms.
2. **Correcciones de rotación, sobre todo de guiñada.** De 2–12° en una sola consulta de 16 ms durante la marcha. No son picos: persisten y forman excursiones de ±10–25° que se revierten en segundos. A 1,8 m, 1° mueve el ancla ≈ 43 px. **La guardia de divergencia nativa solo vigila la traslación**, así que estos saltos llegan enteros a las gafas.
3. **Ruido de alta frecuencia de rotación** (0,15–0,5° RMS en 3–20 Hz al caminar), bastante mayor que el del giróscopo.

Ocurre con ancla fija y sin el núcleo de ANDA porque está en la pose del SDK, no en la lógica de líneas.

Verificaciones del montaje: IMU→cuerpo `R_bi = [[-1,0,0],[0,0,1],[0,1,0]]` (residuo del giróscopo frente a la velocidad angular de los cuaterniones: 0,15°); desfase temporal IMU/pose de 0 ms; la marca de la IMU del SDK tiene un desfase constante respecto a `CLOCK_MONOTONIC` (jitter ~0,4 ms).

## 2. Diseño

Dos filtros de Kalman en cascada (`native/viture_bridge/include/anda_spatial_fusion.hpp`, solo cabecera, sin dependencias):

- **Rotación:** EKF de error de 6 estados `[dθ, b_g]`. Se propaga con el giróscopo a 1 kHz y se corrige hacia la orientación de Carina (`Log(R_c Rᵀ)`).
- **Traslación:** KF de 9 estados `[p, v, b_a]`, con `a = R·R_bi·(f − b_a) − g`. La medida es la posición de Carina, fechada con la marca de la última IMU que usó el SDK.

Contrato «no ocultar errores» (no es un suavizado):

| Situación | Comportamiento |
|---|---|
| Diferencia con Carina < `soft_dev` (12 mm / 0,8°) | La corrige el filtro: es el ruido que se quiere quitar |
| Diferencia > `soft_dev` | Se aplica entera, repartida en `blend_tau_s` = 0,30 s (bandera «corrección repartida») |
| Cota dura `max_dev` (60 mm / 10°) | La fusión nunca se separa de Carina más que esto (bandera «cota») |
| Innovación > 0,15 m o > 25° | Se muestra el salto de golpe, como Carina; se registra y se avisa en el log |
| `status≠0`, cambio de época del VIO o hueco > 0,25 s | Reinicio a la pose de Carina; la pose fusionada no es válida mientras no hay seguimiento |

En baja frecuencia (<1 Hz) la salida **sigue a Carina**: no corrige su error absoluto, solo quita el ruido y los saltos que el VIO no puede tener físicamente. La extrapolación al instante de render (`predict_ms`) usa la velocidad y la velocidad angular del filtro.

**Protecciones intactas.** La guardia de divergencia, la detección de deriva, el bloqueo de referencia y la recuperación siguen usando la pose cruda. La fusión entra después de las guardias. Si cualquiera de ellas invalida la pose, la fusión también se invalida y las gafas siguen en negro.

Perfiles (`--fusion-profile`): `conservador` (`sigma_pos` 0,010 m / `sigma_rot` 0,4°), `medio` (0,015 / 0,6, por defecto) y `firme` (0,025 / 1,0). Cuanto más firme, más filtra y más se aleja de Carina.

## 3. Resultados

Datos completos en `Results/unoq-spatial-fusion-20261211/` (`replay_*.json|txt`, `sintetico.*`, `paridad_coste_mac.txt`, `README.md`).

### Replay de las 7 grabaciones con trazas (media; ancla en el suelo a 1,8 m)

| Pose | Fase | Ancla px RMS | Paso p95 px | Cuadro p99 px | Cuadro máx px | Rot HF ° | Desv. LF frente a Carina p95 | Retardo T / R |
|---|---|---|---|---|---|---|---|---|
| Carina cruda | marcha | 5,3 | 49 | 32,5 | 75 | 0,25 | — | — |
| EMA 3 Hz (referencia de lo que *no* hay que hacer) | marcha | 4,9 | 33 | 12,8 | 25 | 0,17 | **43 mm / 4,8°** | **+42 / +35 ms** |
| Fusión solo traslación | marcha | 4,8 | 44 | 23,1 | 77 | 0,25 | 4,4 mm | ≈0 |
| **Fusión, perfil medio** | marcha | **2,6** | **18** | **8,9** | **35** | **0,09** | 4,5 mm / 0,7° | ≈0 / ≈0 |
| Fusión, conservador | marcha | 3,0 | 22 | 10,3 | 30 | 0,11 | 3,0 mm / 0,5° | ≈0 |
| Fusión, firme | marcha | 2,2 | 15 | 7,4 | 35 | 0,08 | 7,4 mm / 1,0° | ≈0 |
| Carina cruda | de pie | 2,6 | 25 | 7,3 | 51 | 0,07 | — | — |
| **Fusión, perfil medio** | de pie | **1,0** | **9** | 4,3 | **10** | 0,02 | 2,1 mm / 0,3° | — |

Lectura: la mayor parte de la mejora viene de la rotación (los saltos de guiñada). Solo con la traslación, el salto entre cuadros apenas baja. El salto por paso baja ~2,7× y el salto entre cuadros p99 ~3,6×, sin añadir retardo (medido contra la doble integral de la IMU en 0,7–3 Hz). Un filtro paso bajo consigue menos y a cambio se retrasa 40 ms y se separa 4–5 cm del mundo.

### Simulación con verdad (5 semillas, `sf_synthetic.py`)

| Pose | Vibración del ancla >1 Hz (px) | Salto máx. entre cuadros (px) | Error de pos. RMS | Giro real de 40°: error máx. | Paso lateral real de 0,3 m: error máx. |
|---|---|---|---|---|---|
| Carina simulada | 17,9 | 238 | 9,5 mm | 20,7 mm | 21,3 mm |
| EMA 3 Hz | 31,0 | 64 | 45,9 mm | 54,6 mm / 8,0° | 62,3 mm |
| **Fusión** | **10,9** | **39** | **6,8 mm** | **14,4 mm / 4,5°** | **12,7 mm** |

La fusión sigue los movimientos reales mejor que Carina, a diferencia del suavizado. El error absoluto de rotación (~4°) es igual al de Carina, como exige el contrato.

### Paridad y coste

- C++ frente a Python (E0, E2, E4; los cuatro perfiles): diferencia de posición < 10⁻¹⁴ m y banderas idénticas en el 100 % de las poses.
- Mac M-series: 0,3–1,4 µs por pose y 27 ns por muestra de IMU (0,01 % de un núcleo a 60 Hz + 1 kHz). En el binario simulado, `fusion_us_per_update` ≈ 8 µs. En el A53 de la UNO Q se espera <50 µs por pose; **pendiente de medir** con `bench`.

## 4. Uso

```bash
# Binario de la UNO Q
scripts/anda-unoq run --spatial-fusion on --fusion-profile medio   # o shadow: calcula y registra, pero dibuja la cruda
# En ejecución: tecla f (SDL) o UDP {"cmd":"spatial_fusion","value":true|false} alternan on/shadow (solo si se arrancó con on o shadow)
```

Telemetría: el UDP de pose gana `"fusion":[modo, fused_ok, flags, dev_mm, dev_deg, innov_mm, innov_deg]`. El render escribe `pose_source = 3`. El JSON de métricas gana `spatial_fusion`, `fusion_profile`, `fusion_us_per_update`, `fusion_resets`, `fusion_jumps_shown`, `fusion_rot_blends` y `fusion_trans_blends`. La traza del laboratorio gana `fusion.bin` (152 B por pose: cruda, fusionada, desviaciones, banderas y sesgos).

## 5. Prueba física propuesta (con coordinación; no se ha hecho)

```bash
tools/carina_lab/carina-lab-mac deploy            # ~/ANDA-UNOQ-spatial-fusion, no pisa el laboratorio base
tools/carina_lab/carina-lab-mac bench              # coste en el A53 con eventos reales, sin gafas
tools/carina_lab/carina-lab-mac run E2  --script marcha    # referencia: ancla fija, pose cruda
tools/carina_lab/carina-lab-mac run E2f --script marcha    # lo mismo con la fusión dibujada
tools/carina_lab/carina-lab-mac run E2f --script marcha --fusion-profile firme
tools/carina_lab/carina-lab-mac run E4f --script marcha    # ANDA completo con fusión
```

Tras cada `run` con `fusion.bin` se genera `fusion_informe.md|json` en la carpeta de la ejecución (`tools/spatial_fusion/sf_live_report.py`). El informe compara la pose cruda, la fusionada en la placa y la referencia Python, y comprueba la paridad en la placa.

Qué mirar en las gafas: que la línea no «salte» de lado al apoyar el pie, que un giro real de cabeza no deje la línea atrás y que, al perder el seguimiento, la pantalla siga en negro.

## 6. Límites conocidos

- La fusión no corrige la deriva lenta ni el error absoluto de Carina; por contrato, la sigue.
- Un salto de guiñada mayor de 10° se aplica en ~0,3 s en lugar de golpe. Sigue siendo visible (deliberadamente), pero ya no es un latigazo de un cuadro. Por encima de 25° se muestra de golpe.
- Validado solo por replay y simulación. No se ha compilado en la placa (no respondía por SSH durante el trabajo) ni se ha probado con las gafas.

## Herramientas

`tools/spatial_fusion/`: `sf_data.py` (carga y alineación temporal), `sf_estimators.py` (referencia Python), `sf_replay.py` (métricas sobre grabaciones), `sf_synthetic.py` (simulación con verdad), `sf_calib.py` (calibración IMU→cuerpo), `sf_parity.py` (paridad y coste C++), `sf_live_report.py` (informe de ejecuciones físicas), `test_sf_fusion.py` (tests). C++: `native/spatial_fusion/sf_replay.cpp`.

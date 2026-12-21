# Fase 0 · VIO estéreo en Fedora

12 de diciembre de 2026 · worktree `agent/codex/vio-fase-0`, basado en `origin/lab/sensing-calibration` en `b8ecdf7`. Se eligió la rama que ya contiene el grabador multisensor y la calibración guiada. El clon de `main` sigue en `cf30e4c`. El backup del 11 de diciembre se usó como fuente de lectura. No hubo publicación remota.

## Decisiones

- Podman rootless en x86-64, con base Ubuntu Jammy fijada por digest, perfil headless, CPU acotada y los volúmenes del dataset montados para lectura. No se usa la RTX 3050 para cómputo VIO. Se eligió empezar con CPU porque es el recurso limitante que documentó el informe del UNO Q y porque permite repetir la prueba sin una GPU específica.
- Basalt 0.1.7 desde el release oficial y OpenVINS `6948812` compilado con `ENABLE_ROS=OFF`. El adaptador ASL de OpenVINS alimenta IMU hasta la primera muestra posterior a cada frame corregido por el desfase estimado. Pasa ambas imágenes en el mismo evento y registra la pose de IMU en CSV con tiempo en ns. Conserva la configuración upstream por dataset excepto hilos de OpenCV y ejecución síncrona. [Basalt](https://cvg.cit.tum.de/research/vslam/basalt) · [API sin ROS de OpenVINS](https://docs.openvins.com/gs-installing-free.html)
- Primero TUM-VI `room1` de 512×512 con referencia en el recorrido completo. EuRoC `MH_01_easy` comprueba que el laboratorio admite otro rig y otra escena. Esta fase mide los perfiles upstream completos, incluidos los costes de entrada y la carga de E/S. [TUM-VI](https://cvg.cit.tum.de/data/datasets/visual-inertial-dataset) · [EuRoC](https://projects.asl.ethz.ch/datasets/euroc-mav/)
- La auditoría del 11 de diciembre en `resultados/unoq-v036-performance-20261211/INFORME.md` atribuye al hilo `MsckfVio` de Carina una media de 86,9 puntos de un núcleo en 21 ventanas de líneas visibles. Hay además carga del compositor, SDK y Python. El número del UNO Q orienta qué medir en la placa. La CPU del Ryzen se interpreta dentro de su propio benchmark.

## TEST_01

El SQLite de 201.252.864 bytes pasó el control profundo del grabador en una copia local. La copia y el original tienen SHA-256 `cfc3983c4b3b124af924e443a7587d02d7e2c43ed81d30c4112883c546c68ab8`. El commit del grabador registrado, `8abfef4`, también está en el bundle del backup. La sesión dura 10,001 s y declara SDK 2.4.3 y perfil ECO.

| Flujo | Muestras | Observación |
| --- | ---: | --- |
| Estéreo | 243 pares | L0/R0 completos, mono8 de 640×480, máscara 3. Mediana SDK de 40 ms y hueco máximo de 160,2 ms |
| IMU | 9.852 | Mediana SDK de 1 ms y hueco máximo de 36 ms |
| Pose VIO de Carina | 221 | Referencia comparativa del SDK, con su propia cadencia y convención |
| Pose consultada y predicha | 593 de cada una | 573 reportadas estables en cada flujo. El reloj de consulta omitió 7 ticks |

El grabador registró cero descartes por cola y cero registros inválidos de estéreo e IMU. Los 243 avisos de planos ausentes corresponden a L1/R1, que el perfil solicitó además de L0/R0. El export conservó ambas cámaras y los dos relojes en `Cache/vio/anda/TEST_01-export`. La cercanía de los valores SDK de las cámaras e IMU sugiere una base de reloj compartida. Todavía se requiere medir el desfase efectivo, confirmar unidades y ejes y repetir en un movimiento controlado.

La sesión declara `opaque_cache_if_available` y carece de una calibración adjunta. El árbol de calibración del backup contiene material de adquisición y un inventario de poses para un intento, pero carece de un `rig.json` con intrínsecos y extrínsecos validados para este rig. La calibración del producto para RGB/display tiene un propósito distinto. La longitud de `TEST_01` limita la verificación de deriva y recuperación sostenidas.

## Resultados offline

Corridas iniciales del Ryzen 7 5700 con límite de dos CPU lógicas. Las CPU-segundo suman usuario y sistema. ATE y desplazamiento se calculan sobre los **2.624 frames comunes** de TUM-VI y los **2.762 frames comunes** de EuRoC, en el marco de IMU alineado rígidamente a la referencia.

| Dataset | Algoritmo | CPU (s) | CPU ms/par de entrada | Pared (s) | RSS pico (MiB) | Cobertura (%) | Primera pose (s) | ATE RMSE (m) | Error de desplazamiento 1 s p95 (m) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| TUM-VI room1 | Basalt | 67,84 | 24,05 | 38,56 | 47,6 | 100,00 | 0,00 | 0,105 | 0,042 |
| TUM-VI room1 | OpenVINS | 47,95 | 17,00 | 40,93 | 131,3 | 95,32 | 6,60 | 0,056 | 0,031 |
| EuRoC MH_01_easy | Basalt | 91,73 | 24,91 | 46,24 | 87,2 | 100,00 | 0,00 | 0,058 | 0,020 |
| EuRoC MH_01_easy | OpenVINS | 50,88 | 13,82 | 48,82 | 136,4 | 75,61 | 44,90 | 0,108 | 0,047 |

El orden inicial fue Basalt → OpenVINS en TUM-VI y OpenVINS → Basalt en EuRoC. Los cuatro replays terminaron con pose hasta el último frame y sin huecos de pose mayores de 100 ms después de arrancar. La cobertura incluye toda la secuencia. En EuRoC, OpenVINS publicó el 75,61 % de las poses y tardó 44,90 s en arrancar. Su perfil upstream usa inicialización estática y el trabajo antes de arrancar difiere del de un estimador activo. El ahorro de CPU total incluye ese periodo y deja por medir la diferencia en régimen. En el tramo común de EuRoC, Basalt tuvo menor error. Basalt emite una estimación desde el primer frame, que por sí sola aporta evidencia de disponibilidad de salida.

La repetición de TUM-VI en orden inverso obtuvo **57,83 s de CPU en Basalt** y **48,26 s en OpenVINS**, con 28,97 y 43,20 s de pared. OpenVINS consumió entre **16,5 % y 29,3 % menos CPU total** en las dos corridas y tuvo ATE de 5,6 cm frente a 10,5 cm. Emitió la misma trayectoria byte por byte. Basalt varió 0,003 mm en ATE, con la misma cobertura. La primera corrida de Basalt coincidió con actividad de construcción y disco en el host. La variación de tiempo entre repeticiones y el arranque tardío de OpenVINS impiden extrapolar un porcentaje de ahorro al UNO Q.

La prioridad para ANDA es conservar Basalt como referencia de precisión y disponibilidad, y evaluar en OpenVINS la inicialización y el coste después de arrancar. Estos resultados miden posición y continuidad de salida offline. Quedan por medir error angular, latencia de presentación, pérdida y recuperación física y coste frente a Carina bajo las mismas condiciones.

Tiempos, trayectorias y manifiestos en `Cache/vio/runs/{tumvi,euroc}`. Las imágenes probadas fueron `35a3762ef3c6` (Basalt) y `3dbe7d785fb3` (OpenVINS), con OpenCV 4.5.4, Ceres 2.0.0 y Clang 14 en OpenVINS. El MD5 de TUM-VI coincidió con el publicado por TUM. EuRoC pasó la comprobación de tamaño y CRC del miembro oficial de ETH. SHA-256 de los archivos completos:

- `dataset-room1_512_16.tar` · `20354392eab5cc82c9770ed29cf0130c5acce0db54a257571499008fb34c398f`
- `MH_01_easy.zip` · `5f4ecbc563e7bf04950efab76fc3b14e126d4c91a1dd1134c33124fe18a4bfc6`

Pasaron la autocomprobación de la métrica, la sintaxis de los lanzadores y el replay de ambos algoritmos en ambos datasets. La suite anterior `scripts/replay_lab` requiere `cv2` y `rclpy` en su entorno anfitrión. La ejecución en el Python del Fedora se detuvo al importar esas dependencias. El trabajo nuevo se ejecutó en sus contenedores y entorno de métricas.

## Fase 1

1. Confirmar repetibilidad con al menos tres corridas alternadas por estimador y dataset en el Ryzen. Medir el coste con presupuestos de uno y dos núcleos. Fijar un criterio de CPU, continuidad y precisión antes de ajustar el número de features o la ventana. Evaluar latencia por frame con replay sincronizado para observar plazos y colas.
2. Recuperar las mismas VITURE e identificar la unidad y el modo de `TEST_01`. Reutilizar el flujo ChArUco de ANDA para intrínsecos, distorsión y L0→R0. Capturar también secuencias con excitación para calibración cámara–IMU y desfase, y una IMU estática para ruido y bias. Validar la calibración en capturas reservadas y repetir si la unidad o el modo cambian. [Guía de calibración](../../docs/CALIBRACION_CAMARAS.md)
3. Exportar ASL con un adaptador que use las muestras SDK verificadas y conserve huecos y trazabilidad. Ejecutar `TEST_01` como prueba de ingestión, después capturar trayectos más largos con pérdida y recuperación y una referencia externa. Evaluar Carina y los candidatos sobre el mismo montaje en el UNO Q, con CPU por hilo, edad de pose, deriva, jitter, recuperación y pruebas de anclaje. La decisión de integrar depende de esos datos y del comportamiento de pérdida de tracking.

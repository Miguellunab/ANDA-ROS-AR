# ANDA Lite · Pruebas del 14 de diciembre de 2026

Base local `0a03d5a`, rama `agent/codex/anclas-lite`. Se mantienen la app y los perfiles de `~/ANDA-UNOQ-vio`. En el UNO Q el ejecutable nuevo reside en `~/ANDA-anclas-lite/bin`. Se usaron cabeceras SDL2 extraídas localmente sin instalar paquetes del sistema. La fuente nativa de partida coincide por SHA-256 con la desplegada y el YAML de cámaras solo difiere en un comentario.

## Repetir sin sustituir instalaciones

En la placa, con la sesión anterior cerrada y el equipo libre, en suelo plano conocido y sin caminar para el diagnóstico.

```sh
# Cuadro. Duración en segundos y altura inicial de ojos en metros
~/ANDA-anclas-lite/ancla_lite.sh 45 1.2
# Con imagen estéreo privada y poses sincronizadas en /tmp/anda-par.* (~330 MiB)
~/ANDA-anclas-lite/captura_ancla.sh
# Verificar transporte con el nodo Python, sin imagen en gafas ni uso de sensores
~/ANDA-anclas-lite/direct/run.sh --mock --headless --duration 7
# Referencia anterior sin cambios
~/ANDA-UNOQ-vio/anda-vio-unoq/ab_app.sh lite 45 --diag-anchor --eye-height 1.2
```

La prueba con el nodo de `~/ANDA-UNOQ` recibió 210 de 210 mensajes UDP en 7 s. El modo simulado omite el motor. Falta comprobar el flujo directo con sensores, confirmación de suelo y apagado al perder seguimiento antes de probar señales de marcha. Nunca usar mock con pantalla. No mezclar diagnóstico de cuadro y evaluación de líneas.

## Qué se midió

Los JSON de la ronda anterior no incluyen las imágenes. El cierre de 24,3 cm en horizontal es de la cabeza estimada. A 52 s todavía estaba cerca del origen y el cambio principal apareció al sentarse. Quedó estable alrededor de 24 cm en el eje Y del motor y 5 cm en altura. No hay evidencia de reinicio. No se puede recuperar de esos JSON la postura real final.

Nueva toma RAW sentada, giros, de pie y regreso (44,17 s, 44.170 IMU y 552 pares). Repetición en el UNO Q con la misma configuración y `sync=1`. El estimador usa ruido medido en reposo, extrínsecas fijas, traslación supuesta y un modelo simplificado de características. Probé una única alternativa de ponderación, `lite_noise=5` (25 veces la covarianza de proceso, incluidos los paseos aleatorios). Reduce la confianza en el modelo inercial. Es una elección empírica, no una calibración del ruido. Desactivar el mapa por separado empeoró la última comparación de 1,80 a 3,85 cm.

`check_return.py` triangula puntos SIFT en el par inicial, resuelve PnP robusto con la izquierda posterior y transforma ambas poses al marco de la IMU inicial. Usa imágenes independientes de la integración temporal y del mapa de Lite, pero comparte intrínsecos y extrínsecas. No certifica escala ni sustituye una referencia externa. En movimiento también influyen el desfase, el suavizado y la proximidad de la muestra. Las ventanas quietas son las más interpretables.

| Discrepancia frente a PnP | Base | Ajuste |
|---|---:|---:|
| Regreso en 38 / 40 / 42 / 43,8 s, cm | 5,34 / 1,79 / 4,65 / 1,80 | 1,70 / 1,81 / 1,30 / 1,29 |
| Mediana de 9 instantes válidos, cm / grados | 1,69 / 0,41 | 1,29 / 0,49 |
| Grabación previa de giros, 11 instantes, mediana cm / grados | 6,68 / 1,03 | 4,09 / 0,97 |
| Giros en 72 s, cm / grados | 10,55 / 2,17 | 6,12 / 1,56 |

A 30 y 32 s de la primera toma faltan correspondencias fiables. En giros a 14 s empeora la orientación de 0,76° a 1,24°. No se ha eliminado la deriva. En la primera toma, llegada mediana de cámara ~31 ms tras la línea base de IMU, distinta del desfase físico de exposición de −2 ms. No sumar 31 ms a la calibración.

## Aplicación y coste

La pose, época y predicción se leen juntas. Se rechazan datos atrasados ≥150 ms también por reloj de sensor. La predicción angular añade al horizonte de 12 ms el mayor del tiempo desde recepción y el retraso frente a la IMU, limitado a 30 ms. No predice la traslación. `--lite-batch5` agrupa escrituras sin diezmar la IMU. Se vacía el resto al cerrar. `--lite-tuned` activa el ajuste de ruido. Ambos son opcionales.

Prueba con pantalla `run.ftAQxH`, sin copia de imágenes, 30 s de medición. App 79,8 %, motor 39,8 %, total 119,6 % frente al 135 % anterior. 100 % equivale a un núcleo. Distintos movimientos y frecuencia variable, sin atribuir toda la diferencia al cambio. El escritor bajó de ~1103 a 337 cambios de contexto/s y el hilo principal del motor de 1063 a 332. El p95 del tiempo de callback a publicación subió de 1,59 a 4,86 ms, sin incluir pantalla. Cero huecos de IMU, reinicios o pérdidas de pares en motor, dos cuadros perdidos en render. Cierre horizontal de cabeza 12,5 cm, vertical +4,7 cm, guiñada −1,06°. El usuario vio el giro derecho fijo, menor estabilidad a la izquierda, acercamiento de 10–15 cm de pie y alejamiento final de 10–15 cm respecto al origen.

Los dos hilos identificados al iniciar el proveedor, CommandMonitor y System todavía suman 63,5 puntos. Agrupar en ANDA no reduce la frecuencia USB. Próxima optimización local en engine.cpp, despertar visión al tener imagen e IMU suficiente y calcular reposo a ritmo de salida si no se usa hold_still. Verificar primero en replay y después a igual frecuencia. Pedir a VITURE adquisición RAW sin fusión ni telemetría adicional, entregas agrupadas con timestamps originales y tasas configurables. Posponer reemplazar el transporte USB.

## Hallazgo principal · Escala sobre baldosa de 60 cm

La toma sincronizada rXuSHF registró 44.536 IMU, 557 pares y 8.901 poses. El usuario situó el cuadro en 35 cm, luego sobre la junta cercana (0 cm) y finalmente en 40–45 cm. Cierre horizontal de cabeza 1,8 cm, vertical +2,0 cm. La orientación a 44 s discrepó 2,46° respecto al PnP de 140 inliers desde 8 s. Al rotar la aceleración RAW al mundo con la orientación publicada, su media se apartó de la vertical 0,04° en 5–15 s, 1,41° en 23–28 s y 1,30° en 36–43 s. Incluye sesgo y movimiento residual. Conviene registrar ba, bg y corrección del mapa durante las transiciones. El PnP de puntos naturales no tuvo suficientes inliers de pie.

La referencia métrica proviene de las juntas del suelo. En cada cámara se ajustan cuatro líneas tras deshacer distorsión, se calcula pose plana con IPPE para un cuadrado de lado 0,60 m y se interseca el rayo del centro de la marca virtual con el suelo. Se usa la baldosa inmediatamente anterior a la de referencia. Hipótesis de óptica ideal, ojo en IMU, suelo plano, altura virtual 1,20 m, ancla a 1,80 m y pose cercana en el tiempo. El método no incluye latencia real de pantalla. Los dos ojos del usuario no son las dos cámaras.

Con el perfil original, triangular L0/R0 devuelve lados de 71,4–84,1 cm en la toma sincronizada. Por separado las cámaras estiman subida de 35–37 cm y avance de 39–41 cm. Lite a 25 s da 43 y 47 cm. La mediana de los 12 lados reconstruidos ronda 73 cm. Se aplicó 60/73 ≈ 0,82 a ambas columnas de traslación IMU→cámara, conservando giro, tiempo e intrínsecos. Base efectiva 115,6 mm frente a los 141 mm supuestos. **Esta corrección local compensa el error conjunto de calibración. No demuestra que la separación física sea de 115,6 mm.** Queda dependencia de distancia, con algún lado de hasta 69 cm. Evitar multiplicar la salida de pose otra vez.

| Toma y perfil | Sentado cm L/R | De pie cm L/R | Regreso cm L/R |
|---|---:|---:|---:|
| Simultánea 8/25/42 s, original con ajuste de ruido | 37,9 / 38,2 | 22,8 / 23,5 | 38,9 / 39,8 |
| Mismos RAW, cfg82 en replay | 37,8 / 38,0 | 38,6 / 39,8 | 37,2 / 38,1 |
| Otra toma 8/31/42 s, original con ajuste de ruido | 28,5 / 29,2 | 14,0 / 14,4 | 29,2 / 29,4 |
| Otra toma, cfg82 en replay | 28,7 / 29,2 | 29,6 / 29,9 | 28,3 / 28,2 |

Se verifica una parte geométrica de ~15 cm de acercamiento. Los otros ~20 cm percibidos en la toma simultánea siguen sin explicación única. El modelo predice menos de 2 cm respecto al inicio en los instantes comprobados con cfg82. No es una cota de error en vivo. En ambas repeticiones cfg82 hubo cero reinicios, saltos y pérdidas de pares.

## Reproducción y traspaso

En Mac, desde este worktree. Datos privados en `/Volumes/HumanDev/ANDA/Cache/vio/anclas`, tablas en `/Volumes/HumanDev/ANDA/Results/anclas-20261214`. No publicar los RAW. La copia temporal de la placa se retiró al verificar SHA-256.

```sh
C=/Volumes/HumanDev/ANDA/Cache/vio/anclas
P=$C/env/bin/python
U=research/anda_vio/unoq
B=research/anda_vio/results/2026-12-14/calib_luma01
$P "$U/perfil_baldosa.py" "$B" "$C/cfg82-repro"
$P "$U/tile_check.py" "$C/par/raw.stream" "$C/par/poses.jsonl" "$B/kalibr_imucam_chain.yaml"
$P "$U/tile_check.py" "$C/par/raw.stream" "$C/par/test82.jsonl" "$C/cfg82/kalibr_imucam_chain.yaml"
$P "$U/tile_check.py" --other "$C/anclas14.stream" "$C/other82.jsonl" "$C/cfg82/kalibr_imucam_chain.yaml"
$P "$U/check_return.py" "$C/par/raw.stream" "$C/par/poses.jsonl" "$B/kalibr_imucam_chain.yaml" 8 14 22 25 28 36 39 42 44
```

Motor de la placa con entrada stream por stdin, `anda_engine RUTA/estimator_config.yaml backend=1 reloc=1 reloc_v3=1 keep_map=1 mask=1 reloc_rinf=30 sync=1 lite_noise=5`. Quitar sync en vivo. El perfil nuevo se prueba con `~/ANDA-anclas-lite/baldosa.sh`. Para el adaptador directo se selecciona con `ANDA_LITE_CFG=$HOME/ANDA-anclas-lite/cfg82`. Sin esta variable los lanzadores generales conservan cfg original.

### Reparto para el jueves 17

1. **Calibración, martes 15.** Repetir estéreo ChArUco simultáneo con regla comprobada, medir los centros ópticos, fijar intrínsecos por unidad y validar 60 cm en otra distancia y orientación. Pedir a VITURE el perfil de esta unidad y la declaración soportada, versión, unidades, orden de cámaras, sentido de transformaciones y reloj de `carina_get_cam_param`. Comprobé ambos símbolos exportados en SDK 2.4.3, sin declaración en los headers instalados. No se invocaron con una firma supuesta. Comparar proyección de juntas y residuo epipolar antes de sustituir cfg82. La calibración de cámaras no determina por sí sola la óptica del display.
2. **Óptica y render, martes 15.** Medir altura del ojo sentado y de pie, y vector del origen modelado al centro binocular. `--lite-eye-mm X Y Z` aplica ese vector en cabeza GL (derecha, arriba, atrás) antes de referenciar pose y predicción. Por defecto cero. Con origen IMU supuesto a mitad de las cámaras, no aplicar a la vez otra compensación de esa traslación. El cambio Z arriba → Y arriba y la vista inversa pasan la revisión de ejes. El render usa una proyección única de 1920×1080, focal común, HFOV nominal 44,5° y sin corrección binocular por ojo. Ajustar centro, pitch y focal con blancos medidos centrados y laterales, separando izquierda y derecha. Una palanca de 4 cm a 30° solo explica 2,1 cm de cambio de origen. Comprobar aparte retraso de pantalla en movimiento, sin confundirlo con error estático.
3. **Estimador, martes 15.** Usar las dos sesiones conservadas, sin barrido. Comparar vertical en reposo con aceleración corregida por sesgo. Revisar sobreconfianza en ba y conflicto entre lotes de un segundo y consultas a 1 Hz con mínimo dos medidas. Registrar motivo de rechazo antes de cambiar puertas. No ocultar el fallo congelando la pose ni recentrar al sentarse.
4. **Integración, miércoles 16.** En la placa libre, probar primero `direct/run.sh --headless --duration 45` con sensores, luego pantalla en suelo conocido y supervisión. Verificar altura real, que no haya una segunda fusión ni otra calibración óptica aplicada por el perfil del lanzador. Exigir negro sin seguimiento o suelo confirmado. Medir con batería, marca de un metro y retorno repetido al punto inicial. Criterio propuesto para la demo de ancla, desplazamiento visible ≤5 cm en tres repeticiones y sin saltos ni reinicios. Si falla, mostrar solo el diagnóstico acotado y no presentarlo como asistencia de marcha validada. Conservar la versión previa como respaldo. Congelar el miércoles por la tarde.

## Decisión final · Prueba de ancla aprobada por el responsable

Mantener cfg82, ajuste de ruido y lotes de cinco en el diagnóstico de esta unidad. No retocar más antes de la integración. En `run.GC9nDL` el responsable observó una mejora clara y dio la prueba por aprobada. La silla con ruedas se desplazó hacia atrás al sentarse y el usuario se acomodó. No asignar los 9,7 cm de cierre horizontal a deriva ni deducir una precisión física de 2 cm. La posición media del motor pasó de (0,2 / 0,3 / 0,3) cm a (−1,7 / −33,0 / 38,2) de pie y (2,0 / 9,5 / 2,1) al volver. En 35–39 s la variación pico a pico fue 0,7 / 0,3 / 0,2 cm.

CPU 80,2 + 44,7 = 124,9 % en 25 s, latencia de publicación p95 4,85 ms. Primera pose válida a 0,87 s. 39.535 IMU, 494 pares, 396 actualizaciones, ningún hueco, salto, reinicio o pérdida de imagen en el motor. Un cuadro perdido en el render. Sin captura de imágenes en esta ronda. Pruebas de regresión, 82 aprobadas en Mac y lite_pose_test aprobado en Mac y placa. No se ha validado marcha ni seguridad clínica. La próxima prueba debe ser la integración, sin nuevas variaciones de este perfil salvo evidencia independiente.

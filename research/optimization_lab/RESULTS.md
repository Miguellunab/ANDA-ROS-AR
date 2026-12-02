# Primera campaña · ANDA V0.2.2

Esta campaña parte de `3ef3cb1` con instrumentación de Dataset Lab. Los resultados describen replay Jazzy en Fedora x86-64 a 10 Hz. Se ejecutó también un control intacto compilado desde el commit original. La campaña reservada usó el pipeline normal sin introducir máscaras, pose ni geometría externas.

## Ajuste y validación reservada

La primera matriz ejecutó siete perfiles sobre CITEC y Riverside. Elevar la confianza de 0,50 a 0,65 en Riverside elevó `LOST` del 4,69 % al 23,21 % y redujo de 93,10 % a 65,52 % la visibilidad en 29 sellos comunes. La línea de 0,55 m mejoró la visibilidad en CITEC del 22,00 % al 34,00 % en 50 sellos comunes y la redujo en Riverside del 89,36 % al 61,70 % en 47 sellos comunes. El perfil de 0,55 m con longitud fija registró más cambios de visibilidad que el baseline en ambas escenas. La máscara con caducidad de 450 ms mostró resultados mixtos. En CITEC aumentaron los cambios de visibilidad y las salidas faltantes, mientras en Riverside bajaron las salidas faltantes. La combinación de 5 Hz y memoria de 4 s necesita un ensayo factorial para atribuir cada efecto.

Se probó `opencv-2` como cambio localizado de concurrencia. Conserva ONNX, la semántica y los parámetros de geometría. Fue el único candidato trasladado al conjunto reservado. Redujo salidas faltantes en los dos vídeos de ajuste, con un aumento de `LOST` en CITEC. En los dos vídeos reservados aumentaron las salidas faltantes y en Zúrich también aumentó `LOST`. **Se conserva el perfil de referencia.**

| Split | Escena | Salidas faltantes baseline → opencv-2 | LOST baseline → opencv-2 | Visibilidad en sellos comunes |
| --- | --- | --- | --- | --- |
| Ajuste | CITEC | 60,59 → 48,24 % | 63,16 → 70,00 % | 22,39 → 20,90 % · 67 |
| Ajuste | Riverside | 22,50 → 19,17 % | 0 → 0 % | 67,06 → 74,12 % · 85 |
| Reservado | Metro | 23,08 → 47,69 % | 83,49 → 81,48 % | 15,49 → 15,49 % · 71 |
| Reservado | Zúrich | 39,29 → 46,43 % | 32,63 → 40,62 % | 34,38 → 32,81 % · 64 |

Las pérdidas están calculadas sobre telemetría V0.2 asociada. Los medios pueden faltar aunque haya telemetría de ese mismo sello. En Metro, el baseline observó siete recuperaciones completas con p95 de 0,7 s. El límite de dos hilos observó cero completas y 25 pérdidas censuradas. Los intervalos interrumpidos por telemetría faltante quedan censurados.

## Negativos

| Escena | Baseline con líneas | OpenCV-2 con líneas |
| --- | --- | --- |
| Roca de cerca | 0/104 (0,00 %) | 0/78 (0,00 %) |
| Agua | 7/61 (11,48 %) | 5/58 (8,62 %) |

En los 43 sellos de agua con telemetría en ambos ensayos, cada perfil dibujó en 5 (11,63 %), con coincidencia a los 4,4 s, 4,5 s y 4,6 s. A los 4,5 s, percepción clasificó el 89,9 % de la imagen como suelo y ambos perfiles pintaron cinco guías sobre el agua. La confianza media de percepción fue 0,785. La razón de suelo y la confianza agregada pueden ser elevadas aunque la escena carezca de suelo transitable. El algoritmo normal recibe evidencia semántica incorrecta en este caso.

## Diagnóstico con pose y profundidad TUM

| Control | LOST | Deriva p95 de centros persistentes | Posible invasión por profundidad | Píxeles evaluados |
| --- | --- | --- | --- | --- |
| RGB y modelo nativo | 20,51 % | 0,081 m | 2,60 % | 18.311 |
| Máscara de referencia | 16,67 % | 0,026 m | 0,00 % | 17.104 |
| Pose y plano de referencia | 0,00 % | 0,000 m | 1,48 % | 17.488 |
| Máscara, pose y plano de referencia | 0,00 % | 0,000 m | 0,00 % | 27.562 |

En 36 sellos donde ambas ejecuciones pintaron guías evaluables por profundidad, la posible invasión pasó de 2,85 % a 0,00 % al sustituir la máscara. A los 2,833 s del recorte se observa en el vídeo la superposición con el pie de la silla, que desaparece con la máscara de referencia. La persistencia de pérdidas en ese control dirige una investigación distinta hacia el flujo, las referencias naturales y la reconstrucción. La comparación pose y plano con y sin máscara muestra que la geometría correcta por sí sola deja invasiones observables en esta escena.

Con máscara y pose/plano de referencia hubo cinco fotogramas con estado activo y plan, pero sin una línea que superara el recorte final. Uno se observa a los 3,901 s. Al disponer de ambas referencias, la revisión pasa a memoria, planificación y render. Puede ser una supresión apropiada cerca de la silla. Los valores de deriva cercanos a cero confirman el control de proyección, sin evaluar la capacidad del estimador visual que fue sustituido.

## Cambios propuestos para la siguiente iteración

1. **Añadir una regresión obligatoria de agua y borde no transitable.** Evalúa el veto de clases nativas agua/río/lago antes de su agregación y la coherencia temporal del plano. Conserva el caso original para comparar backends de Antigravity. Repite los dos positivos exteriores para evitar un veto que también suprima caminos válidos. Los dos perfiles dibujaron sobre agua a los 4,5 s.
2. **Evaluar la oclusión en muebles bajos antes de flexibilizar el render.** Usa el sello de 2,833 s como regresión y añade patas de silla, mobiliario estrecho y pies de peatones. Prueba dilatación localizada de obstáculos y un veto por incertidumbre de máscara posterior a giros, manteniendo la cobertura de líneas en Riverside. La referencia de pose y plano por sí sola dejó 1,48 % de posible invasión agregada.
3. **Registrar el salto entre capturas que realmente procesa el tracker.** Prioriza el control de reentrada al perder flujo o cambiar escala en CITEC. Evalúa cuánto influyen la textura, la diferencia de sellos, los inliers y la antigüedad de la máscara antes de reducir el umbral de seguimiento. La variante estricta aumentó los cambios de visibilidad en ambos clips de ajuste.
4. **Exponer por qué una línea planificada se descarta.** Registra por separado la proyección fuera de campo, el recorte mediante máscara y el área renderizable insuficiente. El control doble conservó cinco casos con plan activo y sin guías visibles.
5. **Mantener el límite de OpenCV como candidato específico del equipo.** Ajusta por separado los hilos de percepción y seguimiento, repite con carga estabilizada y conserva los umbrales de calidad. La prueba reservada dio regresiones con el límite conjunto de dos hilos.

## Rendimiento y referencia original

La compilación de `3ef3cb1` desde `git archive` ejecutó el launch original en Riverside. La referencia recibió 6,72 FPS con 35,83 % de salidas faltantes y p95 de latencia de 105,28 ms bajo carga concurrente. Sirvió de comprobación funcional del commit de origen.

El benchmark sin vídeo ni geometría rasterizada fijó la afinidad a las CPU lógicas 0, 2, 4 y 6 mediante `taskset`. Se completaron tres repeticiones por perfil. Se observó carga externa de hasta 3,06 núcleos y presión CPU de hasta 23,87 % durante la campaña. **Los datos de este benchmark son concurrentes. El aislamiento del host quedó sin verificar.**

| Mediana de tres repeticiones en Riverside | Baseline | OpenCV-2 |
| --- | --- | --- |
| FPS de salida | 3,58 | 3,97 |
| Salidas faltantes | 64,17 % | 60,83 % |
| Latencia p95 de replay | 152,15 ms | 124,51 ms |

Las diferencias describen esta condición de carga. La latencia se mide entre publicación de RGB y recepción aumentada por el observador ROS. Los valores incluyen transporte y planificación. Las campañas con vídeo también incluyen el coste de capturar la evidencia.

## Límites de la evidencia

Seis recortes públicos, un caso RGB-D y ocho fotogramas con polígonos ofrecen una primera cobertura. Los intrínsecos de vídeos públicos son aproximados, el clip de Metro está acelerado y los candidatos se probaron una vez por escena en la matriz de calidad. Las regiones no anotadas son desconocidas. Las tasas de oclusión se basan en píxeles muestreados y profundidad disponible, sin estimar todos los obstáculos. El control de máscara también cambia la entrega del proveedor. Las conclusiones sobre fallos de IA, sincronización y reconstrucción son diagnósticos del caso observado.

No se usó webcam, hardware VITURE ni modelos nuevos. La integración futura acepta el launch de Antigravity con artefactos identificados por SHA-256.

[Comandos y estructura de salidas](../../docs/OPTIMIZATION_LAB.md) ·
[Métricas por ejecución](results/metrics.csv) · [Comparaciones emparejadas](results/paired.json) ·
[Procedencia y carga](results/provenance.json) · [Anotaciones](incidents.json).

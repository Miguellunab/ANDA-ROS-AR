# ANDA Dataset Lab · Resultados de vídeo real

Matriz del 1 de diciembre de 2026 en Fedora x86-64, Ryzen 5 3500U
(8 hilos lógicos), ROS 2 Jazzy en Podman. Todos los casos usaron el
modelo SegFormer-B0 ADE20K INT8 de Replay Lab y la misma ventana por
perfil. El perfil `pi4` se ejecutó en el Ryzen. Los nombres de perfil
se refieren a la configuración del launch, incluida la cadencia de
percepción. Los tiempos de captura se mantuvieron al reproducir a ×1.

## Reproducción

```bash
./scripts/anda build
./scripts/anda download-model
./scripts/dataset-lab prepare
./scripts/dataset-lab run --label real --domain 87 --video
./scripts/dataset-lab summarize --label real --out research/dataset_lab/real
```

[Catálogo y licencias](DATASETS.md) · [Configuración de casos](cases.json) ·
[SHA-256 de los archivos fuente](sha256.json) ·
[Datos agregados CSV](real.csv) · [Métricas, modelo y commits JSON](real.json).

El JSON conserva el SHA-256 de cada bag y el del modelo, los comandos de
launch, los parámetros de la cámara, los denominadores y los picos
medidos de carga. El hash de un bag reconstruido puede cambiar por la
serialización y las versiones del contenedor. Los SHA-256 de las fuentes
identifican el material original. Las seis ventanas reales cubren 85 s y suman 849 imágenes por perfil.
Cada perfil recibe las mismas entradas con una rejilla de muestreo de
10 Hz. QoS y la ejecución asíncrona cambian las imágenes procesadas
entre perfiles.

## Comportamiento por escenario

Los porcentajes de líneas, pérdidas y cambios de presencia se calculan
sobre telemetría asociada. «Sin vídeo asociado» usa los fotogramas
enviados como denominador. Consulta ambas cifras al comparar perfiles.

| Escenario | Perfil | Con líneas % | Parpadeo % | LOST % | Sin vídeo asociado % | FPS observados |
| --- | --- | --- | --- | --- | --- | --- |
| TUM suelo | pc | 71,43 | 6,41 | 12,38 | 31,43 | 6,99 |
| TUM suelo | pi4 | 82,44 | 4,00 | 0,00 | 10,00 | 9,27 |
| TUM suelo | quality | 74,24 | 3,45 | 21,21 | 72,86 | 2,88 |
| TUM personas | pc | 37,98 | 14,29 | 10,08 | 12,86 | 8,82 |
| TUM personas | pi4 | 72,93 | 3,97 | 10,53 | 6,43 | 9,48 |
| TUM personas | quality | 12,07 | 3,96 | 11,21 | 22,14 | 7,94 |
| TUM giro | pc | 82,95 | 5,00 | 11,36 | 63,09 | 3,72 |
| TUM giro | pi4 | 84,27 | 7,81 | 14,61 | 50,34 | 5,04 |
| TUM giro | quality | 66,27 | 4,35 | 30,12 | 59,73 | 4,23 |
| ETH3D luz | pc | 8,84 | 5,22 | 65,99 | 12,50 | 8,94 |
| ETH3D luz | pi4 | 13,33 | 8,06 | 65,56 | 58,75 | 4,26 |
| ETH3D luz | quality | 8,64 | 13,95 | 69,14 | 66,88 | 3,33 |
| CITEC pasillo | pc | 43,28 | 0,00 | 47,76 | 71,43 | 3,12 |
| CITEC pasillo | pi4 | 22,37 | 0,00 | 46,05 | 62,14 | 3,90 |
| CITEC pasillo | quality | 40,79 | 8,70 | 34,21 | 67,14 | 3,33 |
| Sendero exterior | pc | 79,22 | 0,00 | 0,00 | 52,50 | 4,90 |
| Sendero exterior | pi4 | 92,59 | 0,00 | 3,70 | 41,67 | 6,07 |
| Sendero exterior | quality | 73,91 | 2,38 | 4,35 | 53,33 | 4,76 |

- **Suelo de madera.** Los tres perfiles dibujaron guías con la mayor
  parte de la telemetría disponible. Los centros de una misma línea se
  mantuvieron en centímetros de su anclaje inicial en los tramos
  observables. La trayectoria horizontal de la cámara tuvo errores mucho
  mayores. Un ID puede desaparecer o reiniciarse tras una pérdida, por lo
  que la deriva condicionada a un ID visible omite parte del fallo.
- **Personas cruzando.** `pi4` mantuvo más guías visibles que `pc` y
  `quality`. Alrededor del 15% de los píxeles evaluables de `pc` y
  `pi4` pudo quedar por delante de la intersección esperada con el suelo.
  El 0% de `quality` provino de 165 muestras válidas, con líneas en
  12,07% de la telemetría. El área observada fue mucho menor.
- **Giro del Pioneer.** Las guías siguieron apareciendo en buena parte de
  la telemetría disponible, pero la deriva de sus centros fue 59–73 cm
  p95 según perfil. Se asociaron 81 pares de profundidad de 149 entradas.
  El montaje tenía unos 0,56 m de altura y 5,4° de inclinación inicial
  frente a los valores de lanzamiento de 1,20 m y 30°.
- **Pasillo y exterior.** CITEC mostró pérdidas durante giros y pasos por
  el vestíbulo. El sendero permitió dibujar guías en 74–93% de la
  telemetría de seguimiento. Los dos MP4 tienen focal aproximada y alta
  pérdida de cuadros de salida bajo carga. En el sendero vertical se
  ve texto recortado en el HUD.
- **Cambios de luz.** ETH3D combinó exposición muy baja, cambios de luz
  y planos de mesa. Los tres perfiles estuvieron en `LOST` alrededor
  de dos tercios de la telemetría. La corrida tuvo carga concurrente
  importante y el caso también contiene tramos sin suelo libre visible,
  de modo que el porcentaje atribuye el resultado a la condición conjunta.

## Geometría y recuperación

| Escenario | Perfil | Deriva línea p95 m | Muestras deriva | Paso p95 m | Error cámara XY p95 m | Posible invasión % | Píxeles evaluados | Recuperaciones completas/episodios | Recuperación p95 s |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| TUM suelo | pc | 0,030 | 252 | 0,013 | 3,478 | 0,00 | 17 107 | 0/5 | — |
| TUM suelo | pi4 | 0,024 | 314 | 0,009 | 1,518 | 0,14 | 20 305 | 0/0 | — |
| TUM suelo | quality | 0,048 | 150 | 0,016 | 1,657 | 1,54 | 13 530 | 0/9 | — |
| TUM personas | pc | 0,034 | 37 | 0,031 | 0,106 | 15,02 | 2 244 | 1/2 | 0,704 |
| TUM personas | pi4 | 0,037 | 89 | 0,033 | 0,313 | 15,60 | 5 384 | 2/2 | 0,704 |
| TUM personas | quality | 0,048 | 10 | 0,026 | 0,168 | 0,00 | 165 | 1/3 | 0,704 |
| TUM giro | pc | 0,732 | 144 | 0,450 | 2,688 | 1,04 | 8 115 | 0/6 | — |
| TUM giro | pi4 | 0,591 | 132 | 0,490 | 2,757 | 1,67 | 10 929 | 0/10 | — |
| TUM giro | quality | 0,624 | 102 | 0,533 | 2,753 | 1,85 | 8 588 | 0/13 | — |

Los ajustes del plano lograron errores RMS de 3,7 mm en `tum-floor` y
14,4 mm en `tum-walking` y 7,8 mm en `tum-turn` dentro de las regiones seleccionadas. El ajuste
valida esas muestras locales. En Freiburg 1 y 2 se aplican los intrínsecos
RGB publicados, con incertidumbre residual de la profundidad ya registrada.
La rotación/traslación de cámara se alineó al comienzo. La métrica de
oclusiones es un proxy frente a profundidad en imagen y puede incluir
muebles, personas y errores de sincronización. Un denominador cero
indica falta de medición. La posición deseada de cada guía requeriría
anotaciones adicionales.

## Rendimiento observado

La matriz con AVI mide el comportamiento end-to-end con un observador que
también codifica vídeo. Cada escenario tiene una corrida por perfil.
Durante la matriz se detectaron procesos de AI Lab. El máximo de ETH3D
fue 5,52 núcleos equivalentes externos, 98,9% de CPU ocupada y PSI CPU
`avg10` de 26,26%. Las cifras de FPS y latencia de esa corrida son
exploratorias. Las cifras de la matriz completa tampoco se usan como
benchmark definitivo por hardware. La presión fue aún mayor en CITEC (PSI 43,08%) y el sendero llegó al
100% de CPU ocupada. Se hicieron las comparaciones en el Ryzen de
desarrollo, con ROS en red aislada.

## Control con altura e inclinación de referencia

Se repitió el caso de madera sin grabar AVI. Cada perfil se ejecutó con su
inicio por defecto y con 0,62 m de altura, 37,6° hacia el suelo y −2,3° de
roll. Estos parámetros redondean la primera pose de la cámara respecto
al plano de profundidad. No se entregó pose de referencia al pipeline
durante el recorrido.

| Perfil | Error cámara XY p95, inicial → ajustada [m] | Deriva de línea p95, inicial → ajustada [m] | Cobertura de telemetría, inicial → ajustada [%] |
| --- | --- | --- | --- |
| pc | 2,031 → 0,327 | 0,035 → 0,171 | 51,43 → 36,43 |
| pi4 | 1,856 → 1,021 | 0,022 → 0,204 | 80,00 → 72,14 |
| quality | 1,741 → 0,915 | 0,027 → 0,054 | 62,14 → 55,00 |

Bajó el error de cámara y aumentó el desplazamiento de las líneas
observables en los tres perfiles. Las secuencias efectivamente
procesadas difirieron entre corridas. Se detectaron picos de 5,66 y
6,40 núcleos externos, respectivamente, y la corrida ajustada abarcó
el cambio de día entre perfiles. Este control orienta qué medir en una
repetición con menor carga.

```bash
./scripts/dataset-lab run --label control-default tum-floor
./scripts/dataset-lab run --label control-floor-pose \
  --launch-arg camera_height_m:=0.62 --launch-arg camera_pitch_deg:=37.6 \
  --launch-arg camera_roll_deg:=-2.3 tum-floor
./scripts/dataset-lab summarize --label control-default --out research/dataset_lab/control-default tum-floor
./scripts/dataset-lab summarize --label control-floor-pose --out research/dataset_lab/control-floor-pose tum-floor
```

[Control inicial CSV](control-default.csv) · [Control inicial JSON](control-default.json) ·
[Control con pose inicial CSV](control-floor-pose.csv) · [Control con pose inicial JSON](control-floor-pose.json).

## Vídeos y verificación

La matriz conserva 18 vídeos MJPEG locales en
`.dataset-lab/results/real/<caso>/<perfil>/augmented.avi`. FFprobe decodificó los 18 archivos y 1392 imágenes en total.
El AVI de ETH3D conserva 738 de las 739 columnas de entrada por el
redondeo del codificador MJPEG. La telemetría sigue usando 739 columnas.
El código, el catálogo y las métricas agregadas se incluyen en la entrega. Los
vídeos derivados siguen los términos y las atribuciones de sus fuentes.

Compilaron los 9 paquetes de ANDA con colcon en ROS 2 Jazzy. Pasaron las
64 pruebas de los paquetes y de Replay/Dataset Lab, incluidas importación
MP4 con PTS externos, sincronización de profundidad, posición, actitud
e IMU, y recuperación con observaciones censuradas.

## Prioridades para el sistema completo

1. Medir la altura y la inclinación de inicialización por montaje. La
   discrepancia entre estabilidad local y trayectoria estimada merece
   pruebas separadas sobre giro y pérdida de seguimiento.
2. Medir cuánto tarda el sistema en retirar una guía cuando una persona
   cruza. Revisar conjuntamente sincronización, cadencia de percepción
   y recorte, con un denominador comparable de píxeles evaluables.
3. Añadir una regresión de baja luz y de giros con trayectorias más largas.
   Registrar recuperación, aparición de IDs nuevos y cobertura de salida
   durante cada evento.

La [guía técnica](../../docs/DATASET_LAB.md) explica el protocolo,
los modos y cómo incluir una captura propia sin webcam.

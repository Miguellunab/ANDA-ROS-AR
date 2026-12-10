# ANDA Optimization Lab

Optimization Lab reproduce vídeo grabado por ROS 2 Jazzy y mide el comportamiento de ANDA V0.2.2 en los mismos instantes para cada configuración. Conserva la instrumentación de Dataset Lab y usa los nodos de ANDA para la evaluación normal. El commit `3ef3cb1` también se puede compilar y ejecutar desde un archivo Git independiente.

## Preparación

Ejecuta estos comandos desde la raíz del worktree con Podman, Python 3.11+, FFmpeg y curl en el host.

```bash
./scripts/optimization-lab build
./scripts/anda download-model
./scripts/optimization-lab prepare
./scripts/optimization-lab test
```

La imagen predeterminada es `localhost/anda-ros-ar:jazzy-portability`. Puedes seleccionarla con `ANDA_OPT_IMAGE` y, si hace falta, compilarla con `ANDA_IMAGE="$ANDA_OPT_IMAGE" ./scripts/anda image`. Los contenedores efímeros del laboratorio tienen nombre propio, red deshabilitada y dominio ROS 91. No se montan dispositivos de vídeo ni se abre un visor. El directorio `.optimization-lab/` contiene fuentes, bags, compilación e informes completos. La descarga de las fuentes públicas se hace en el host y comprueba SHA-256.

## Biblioteca y separación

| Split | Caso | Ventana en la fuente | Cobertura |
| --- | --- | --- | --- |
| Ajuste | `citec-lobby` | 66–83 s | Cámara ocular, mesa, giro, gente y contraluz en vestíbulo. Conserva el puntero de mirada de la fuente |
| Ajuste | `riverside-path` | 5–17 s | Paseo exterior vertical, borde, textura y cono |
| Reservado | `zurich-alley` | 30–44 s | Adoquines, peatones, vehículos y giro al salir del callejón |
| Reservado | `metro-light` | 11–24 s | Pasillo, escaleras, peatones y salida a exterior nocturno. Grabación GoPro TimeWarp para estrés de seguimiento |
| Negativos | `rock-face` | 39–51 s | Roca cercana durante una trepada. No hay un plano transitable para las líneas |
| Negativos | `water-only` | 13–21 s | Agua y borde rocoso junto a la cámara. No hay un plano transitable |

Las fuentes, licencias y créditos de Rüdiger Müller, Shironsilentpond, Albinfo, Svetlov Artem, Mad Jack y Munkaila Sulemana están en el [catálogo verificable](../research/optimization_lab/catalog.json). Los recortes se normalizan a 10 Hz, sin audio y con el lado mayor de hasta 640 px. Cada recorrido se asigna a un solo split mediante `group`. Los polígonos incluidos cubren ocho fotogramas con regiones interiores conservadoras. Los bordes ambiguos quedan sin evaluar. Los recortes reservados conservan fotogramas de referencia para evaluar la decisión una vez elegido el candidato.

Los vídeos de celular pueden importarse como MP4 o MOV. Mantén el teléfono a altura de las gafas, en horizontal, con el suelo próximo visible y sin cortes durante la escena. Un recorrido con luz normal, giro y obstáculos y otro grabado en otro lugar o sesión aportan variación para la validación.

```bash
./scripts/optimization-lab import celular-pasillo ~/Videos/pasillo.mov \
  --split tune --group sesion-pasillo-01 --start 2 --seconds 16 --fps 10
./scripts/optimization-lab annotate celular-pasillo 4.2 planning "La línea cruza la pata de la silla" --end 4.8
```

El tiempo de las notas y máscaras empieza en el primer fotograma del recorte. Las notas se guardan en `.optimization-lab/cases/<caso>/annotations.json` y se asocian al intervalo o al fotograma más cercano. Para una cámara calibrada, `--intrinsics FX FY CX CY` conserva el tamaño del vídeo y espera coordenadas de píxel en la orientación final de FFmpeg. Los casos con intrínsecos aproximados se evalúan en imagen. Para PTS originales o RGB-D con pose externa, usa el importador de [Dataset Lab](DATASET_LAB.md) y adjunta su bag con `attach`.

### Anotaciones y referencias externas

```json
{
  "events": [{"start_s": 4.2, "end_s": 4.8, "kind": "planning", "note": "Línea sobre la pata"}],
  "masks": [{
    "start_s": 4.2,
    "end_s": 4.2,
    "background": "ignore",
    "polygons": [
      {"class": "floor", "points": [[0.1, 1.0], [0.9, 1.0], [0.7, 0.65], [0.3, 0.65]]},
      {"class": "obstacle", "points": [[0.57, 0.82], [0.62, 0.82], [0.62, 0.58], [0.57, 0.58]]}
    ]
  }]
}
```

Las coordenadas normalizadas van de izquierda a derecha y de arriba abajo. Las clases admitidas son `floor`, `wall`, `obstacle`, `person`, `ignore`. Los últimos polígonos sobrescriben los anteriores. Usa intervalos disjuntos. En vídeo con movimiento, dibuja por fotograma para mantener la alineación. Un `annotations.json` local sustituye las anotaciones incluidas para ese caso. `annotate` incorpora las incluidas al crear la copia local.

Un caso RGB-D con plano y pose óptica permite generar una máscara por sello de captura. Se consideran suelo los puntos de profundidad a hasta 4,5 cm del plano y posibles obstáculos los de altura mínima 10 cm. Los puntos ambiguos o fuera del rango 0,2–8 m se omiten. La referencia viene del sensor y del ajuste del plano, por lo que está sujeta a oclusiones, ruido y desgaste de calibración.

## Campañas y diagnóstico

```bash
./scripts/optimization-lab run ajuste --split tune \
  --configs baseline confidence-065 tracker-strict mask-fast-expiry short-lines fixed-lines low-update
./scripts/optimization-lab run ajuste-cpu --split tune --configs baseline opencv-2
./scripts/optimization-lab run reservadas --split holdout --configs baseline opencv-2 --tuning-run ajuste-cpu
./scripts/optimization-lab run negativos --split negative --configs baseline opencv-2
```

Cada ejecución debe tener un nombre nuevo. La validación reservada acepta un candidato cuyo perfil y pesos coincidan con una campaña de ajuste completada. `--repeat` permite estimar variación temporal. `--no-media` quita el coste del codificador y conserva las métricas. Cada ensayo conserva la resolución de parámetros, el comando, las huellas de las fuentes y del modelo, la identidad de la imagen, el commit, la afinidad y la telemetría.

Para diagnosticar, adjunta un bag de Dataset Lab que tenga pose externa y un plano. Los controles se habilitan únicamente en el split `diagnostic`. En modo `normal` se publican a ANDA solo RGB y CameraInfo. Las referencias se usan para puntuar las salidas por sello de captura.

```bash
./scripts/optimization-lab attach tum-moving-floor ../anda-dataset-lab/.dataset-lab/bags/tum-floor \
  --split diagnostic --group tum-fr1-floor \
  --plane ../anda-dataset-lab/.dataset-lab/planes/tum-floor.json --credit 'TUM RGB-D CC BY 4.0'
./scripts/optimization-lab run diagnostico --split diagnostic --cases tum-moving-floor \
  --control normal mask pose mask-pose
```

| Comparación | Qué aporta |
| --- | --- |
| Normal y máscara de referencia | Sustituye la inferencia por una máscara por captura, con una entrega experimental de 20 ms. Si mejora, revisa IoU, cobertura, latencia y categorías semánticas. El cambio de cadencia también puede modificar el resultado |
| Normal y pose/plano de referencia | Sustituye el seguimiento visual y proporciona la homografía suelo–imagen calculada a partir de la pose óptica y la geometría conocidas. Usa el estimador normal de máscaras |
| Máscara y máscara + pose | Mantiene el proveedor de máscaras fijo. Destaca fallos de flujo, relocalización y reconstrucción. Comprueba inliers, error de reproyección, deriva, intervalos censurados y movimientos de IDs |
| Máscara + pose ante un error residual | Consulta edades de captura, entregas sincronizadas, celdas libres/bloqueadas, líneas planificadas, recorte y líneas realmente visibles. Una línea planificada ausente puede deberse a frustum, recorte o umbral de área del render |
| Renderizado y coste | Compara tiempos de inferencia, planificación, render y proceso, salidas faltantes, cobertura de telemetría y latencia observada extremo a extremo en el replay |

El control de máscara requiere una anotación o referencia generada para cada fotograma. La clase ignorada se inyecta como desconocida. La pose se interpola dentro de la tolerancia de Dataset Lab y una pose indisponible se registra como pérdida. La prueba de pose y plano sustituye dos etapas juntas. Atribuye causalidad con comparaciones repetidas y regiones anotadas, especialmente si cambiar la máscara y la cadencia produce resultados similares.

Si una línea viola el borde u ocupa una persona, revisa primero el mismo sello para máscara, pose y cobertura de profundidad. La evaluación muestrea la huella que el renderer llegó a pintar y la compara con referencias externas. La deriva métrica requiere pose y plano. El movimiento de cajas en vídeo RGB incluye movimiento real de cámara, recorte y temblor. Las referencias anotadas permiten estimar IoU solo en observaciones comunes, y la cobertura se conserva en el reporte. Un resultado sin salida queda explícito en la comparación visual.

## Modelos de Antigravity

`matrix.json` acepta `perception`, `tracker` y `v02` con parámetros explícitos. Para el nodo nativo de SegFormer se puede indicar `model` y variar umbral, tamaño de entrada, hilos ONNX, frecuencia y suavizado. `tracker` expone inliers, umbral de arranque, escala y recuperación. `v02` expone vigencia de la máscara, persistencia de celdas, erosión/dilatación, longitud, grosor, cantidad y adaptación. `opencv_threads` prueba un límite local en los dos procesos nativos.

Cuando esté disponible la implementación de Antigravity, compílala en el overlay utilizado por el laboratorio y declara su launch y hashes de artefactos mediante `backend`.

```json
{
  "baseline": {},
  "antigravity-topformer": {
    "backend": {
      "package": "paquete_de_antigravity",
      "launch": "perception.launch.py",
      "arguments": {"model_path": "/workspace/models/topformer.onnx"},
      "artifacts": ["models/topformer.onnx"]
    }
  }
}
```

El launch conecta la percepción a los tópicos ROS del pipeline. Debe suscribirse a `/camera/image_raw` y `/camera/camera_info`, publicar `/anda/semantic_mask` en mono8 con la taxonomía ANDA y el sello de captura original y emitir `/anda/perception_metrics` con el mismo sello. Los nombres del ejemplo son ilustrativos. Los límites de datos, la taxonomía, el modelo y su conversión pertenecen a la implementación de percepción que se integre.

## Rendimiento y evidencia

```bash
./scripts/optimization-lab build-reference
./scripts/optimization-lab run original --split tune --cases riverside-path --no-media \
  --reference .optimization-lab/reference-3ef3cb1
./scripts/optimization-lab run cpu-afinidad --split tune --cases riverside-path \
  --configs baseline opencv-2 --no-media --repeat 3 --load isolated --cpus 0,2,4,6
```

Ajusta la afinidad a la máquina. El modo de benchmark apaga la telemetría de geometría rasterizada y el guardado de vídeo. `host_load.json` separa carga concurrente observada, aislamiento observado y host compartido o sin verificar. El muestreo de CPU y PSI indica carga visible, dentro de los límites del muestreo. La afinidad por sí sola no garantiza exclusividad del host.

En `.optimization-lab/runs/<campaña>/` están `report.md`, `summary.csv`, `summary.json` y `host_load.json`. Los CSV de fotogramas incluyen estados, tiempos y sellos. Los MP4 y PNG se encuentran en `<caso>/<control>/rN/visual/<baseline-vs-candidato>/`. En controles múltiples, `<caso>/controls-rN/` contiene comparaciones directas con el modo inicial. Los MP4 siguen la cadencia mediana de captura y muestran el tiempo real de cada fotograma. Excluye activos locales al publicar y conserva los resúmenes ligeros.

[Primera campaña de resultados](../research/optimization_lab/RESULTS.md).

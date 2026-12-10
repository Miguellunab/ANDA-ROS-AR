# ANDA Dataset Lab

Dataset Lab convierte secuencias reales a rosbag2 y ejecuta el mismo pipeline de
ANDA V0.2.2 que Replay Lab. Cada perfil inicia un proceso nuevo con la cámara y
la interfaz gráfica desactivadas. La entrada a ANDA se limita a RGB y
`CameraInfo`. Profundidad, pose e IMU quedan como referencias independientes
en el bag. El modelo de segmentación es el INT8 de la rama base.

[Resultados comparativos](../research/dataset_lab/RESULTS.md) ·
[Fuentes y licencias](../research/dataset_lab/DATASETS.md) ·
[Replay Lab](REPLAY_LAB.md)

## Reproducir la matriz pública

Desde la raíz de ANDA-ROS-AR, con Linux, Python 3.12+, Podman, curl y FFmpeg:

```bash
./scripts/anda image             # si la imagen Jazzy de ANDA aún falta
./scripts/anda build
./scripts/anda download-model

./scripts/dataset-lab prepare
./scripts/dataset-lab run --label real --domain 87 --video
```

`prepare` acepta nombres de casos y conserva los archivos bajo
`.dataset-lab/`. La matriz completa descarga unos 2,5 GiB de archivos
comprimidos. El código fija los orígenes y SHA-256 en el catálogo. La mayoría
de los archivos de origen son contenedores comprimidos por secuencia. El
bag guarda solo la ventana indicada y aplica una rejilla de muestreo de
10 Hz conservando los tiempos de captura. Los vídeos de Commons se
recortan, se quita el audio y se transcodifican a MP4 para probar esta vía de
entrada.

`run` acepta un subconjunto de casos y perfiles. Cambia `--label` para
repetir una comparación. El runner registra carga de CPU, presión del
planificador Linux y concurrencia observada de procesos o contenedores
identificados como Antigravity/ANDA AI Lab. El campo
`external_cpu_observed_ge_1_core` indica al menos un núcleo equivalente de
carga detectada durante un intervalo de muestreo. El campo
`cpu_pressure_observed_ge_20_pct` señala al menos una muestra con PSI CPU
`some avg10` de 20% o más. Son señales de contexto. Un proceso breve o
ejecutado con otra identidad puede quedar fuera de la muestra. Para medir
rendimiento, repite sin `--video` y compara los registros de carga.
Usa `--launch-arg` para repetir con parámetros explícitos de inicialización. En
Podman, la reproducción usa red aislada y un contenedor desechable.

## Importar clips propios

```bash
mkdir -p .dataset-lab/input
./scripts/anda replay import .dataset-lab/input/celular.mp4 .dataset-lab/bags/celular \
  --start 2 --seconds 15 --fps 10
./scripts/anda replay compare .dataset-lab/bags/celular \
  --out .dataset-lab/results/celular --domain 87 --reference-geometry --video
./scripts/anda replay evaluate .dataset-lab/bags/celular .dataset-lab/results/celular
```

Para vídeo, OpenCV usa los PTS disponibles en su decodificador. Algunas
combinaciones de códec y backend devuelven PTS repetidos. Para vídeo de
cadencia constante puedes pasar `--source-fps` con la cadencia original.
Para conservar tiempos de vídeo de cadencia variable, extrae PTS por
fotograma con FFprobe y pasa `--video-timestamps` con el archivo. La
calibración debe corresponder a la resolución, recorte y orientación
que entrega el decodificador.

```bash
ffprobe -v error -select_streams v:0 -show_frames \
  -show_entries frame=best_effort_timestamp_time -of json .dataset-lab/input/celular.mp4 \
  | python3 -c 'import json,sys; [print(f["best_effort_timestamp_time"]) for f in json.load(sys.stdin)["frames"]]' \
  > .dataset-lab/input/celular.pts
```

Para secuencias indexadas, el directorio de entrada tiene `rgb.txt` con
`timestamp archivo` y, opcionalmente, `depth.txt` con el mismo formato.
Usa segundos en un único reloj, con rutas relativas al directorio.
`groundtruth.txt` usa `timestamp tx ty tz qx qy qz qw`. La pose transforma
del marco óptico RGB al mundo. Usa metros y un cuaternión con el escalar
al final. `imu.txt` usa `timestamp wx wy wz ax ay az` en rad/s y m/s².
Para acelerómetro solo, usa `--imu-format accel` y omite las tres columnas
de velocidad angular. Puedes indicar `--pose-file` y `--imu-file` externos.
Para sensores con relojes diferentes o poses del cuerpo del robot,
sincroniza y aplica las extrínsecas antes de importar. Conserva las
convenciones de la IMU en `--imu-frame`. La IMU se almacena con su
cadencia y sus campos ausentes marcados.

```bash
./scripts/anda replay import .dataset-lab/input/rgbd .dataset-lab/bags/rgbd \
  --format indexed --intrinsics 535.4 539.2 320.1 247.6 --depth-scale 5000 \
  --seconds 12 --fps 10
./scripts/replay-lab play .dataset-lab/bags/rgbd \
  --depth-topic /anda/replay/depth --pose-topic /anda/replay/pose --imu-topic /anda/replay/imu
```

El ejemplo de `play` usa ROS 2 Jazzy nativo con el workspace cargado.
Inicia primero el consumidor de RGB e intrínsecos en el mismo dominio ROS
y selecciona solo tópicos presentes en el bag.
La profundidad debe estar registrada en el plano de imagen RGB como
PNG de 16 bits con Z en unidades del sensor y cero para faltantes.
Al importar se convierte a `32FC1` en metros con NaN para los faltantes.
La coincidencia RGB–D admite 20 ms por defecto. Los encabezados preservan
el espaciado original mediante un desplazamiento común. Los parámetros
`--start`, `--seconds`, `--fps` y `--max-frames` permiten acotar la conversión.
El manifiesto `dataset.json` registra resolución, intrínsecos, ventana y
cobertura. Replay Lab también admite `--depth-topic` al grabar o reproducir
bags ROS existentes. En un entorno nativo Jazzy, carga `install/local_setup.bash`
y usa `./scripts/replay-lab` directamente.

Para TUM, usa `--format tum --tum-camera freiburg1|freiburg2|freiburg3`.
ETH3D usa `--format eth3d` y lee `calibration.txt`. El importador descarta
poses con timestamps ambiguos y admite calibración pinhole con cinco
parámetros de distorsión Brown-Conrady. Cuando una entrada carece de
calibración, se utiliza una focal aproximada y se etiqueta como
`approximate_visual`. El vídeo aumentado sigue siendo útil para inspección.

## Evaluación y lectura de los resultados

Cada comparación escribe `results.json`, `summary.csv`, `report.md` y
`frames.csv` de Replay Lab. `evaluate` verifica el hash del bag y añade
`dataset_metrics.json`, `dataset_report.md` y un `dataset_frames.csv` por
perfil. Con `--video`, cada perfil escribe también `augmented.avi` en
MJPEG según llegan las salidas. Para localizar pérdidas o eventos, usa el
timestamp del CSV. El AVI tiene cadencia constante y las pérdidas acortan
su duración visual.

Para métricas externas, ajusta un plano mundial a regiones que contengan
suelo visible, con profundidad y pose disponibles. Los segundos de la ROI
son relativos al primer frame del bag. Puedes suministrar un plano
independiente `nx ny nz d` con normal orientada hacia arriba.

```bash
./scripts/anda replay floor-plane .dataset-lab/bags/tum-floor \
  --roi 0 120 241 355 435 --roi 8 95 315 365 454 \
  --out .dataset-lab/planes/tum-floor.json
./scripts/anda replay evaluate .dataset-lab/bags/tum-floor \
  .dataset-lab/results/real/tum-floor --floor .dataset-lab/planes/tum-floor.json
```

- **Parpadeo y recuperación.** Replay Lab mide cambio de presencia y conteo
  de líneas entre imágenes consecutivas con telemetría. Dataset Lab registra
  también rotación de identificadores de línea y duración desde el primer
  `LOST` observado hasta el primer estado válido. Una pérdida con huecos
  queda censurada. Las recuperaciones desde una pérdida ya en curso
  se especifican como cotas inferiores.
- **Anclaje y estabilidad.** El renderer exporta opcionalmente el centro de
  cada línea si quedó visible tras el recorte. El evaluador interpola la
  pose RGB dentro de 50 ms por vecino e intersecta su rayo con el plano de
  referencia. Compara puntos de la misma línea con su primera aparición y
  con la imagen consecutiva. Exporta deriva y paso p95 en metros, y el
  residuo de reproyección del primer anclaje en píxeles.
- **Trayectoria.** Se alinea una vez el XY y rumbo iniciales con la referencia
  externa. Se mide el error horizontal, de altura y de rumbo sin ajustar
  escala durante la corrida. Cerca de una orientación vertical se pierde
  observabilidad del rumbo.
- **Posible invasión.** Se muestrean los píxeles dibujados tras el recorte
  semántico, antes del HUD, usando una rejilla de 4 px. Un píxel es un candidato si la superficie medida
  queda al menos 10 cm por encima del plano de suelo y 15 cm por delante de
  la intersección con ese plano. Se cuentan los puntos con profundidad
  válida y rayos entre 0,2 y 8 m. La cobertura y el tamaño de la muestra
  acompañan los porcentajes. La medida es de oclusión potencial en imagen.
- **Modos visuales.** `approximate_visual` usa focal estimada.
  `calibrated_visual` tiene intrínsecos, con referencias insuficientes
  para medir sobre un suelo mundial. Las métricas temporales se calculan
  en ambos. `metric_reference` requiere calibración, pose y plano. Un
  resultado vacío indica que no hubo muestras elegibles.

El plano de referencia supone suelo localmente plano. La resolución,
sincronización RGB–D, calibración y calidad de las poses condicionan
las cifras. El anclaje compara cada línea consigo misma a lo largo del
tiempo. Para medir el acierto de la ubicación de una guía harían falta
trayectorias y líneas deseadas anotadas.

# Laboratorio VIO de ANDA

Compara Basalt y OpenVINS con estéreo e IMU sobre un mismo dataset en formato ASL, con Podman rootless y sin un entorno ROS. El alcance cubre replay offline y coste total del proceso, incluidos lectura y decodificación. La [bitácora de fase 0](FASE-0.md) registra resultados y decisiones para la revisión de Claude.

## Reproducir en Fedora x86-64

Desde la raíz del worktree. Cambia `cache` si quieres guardar datos y resultados en otro disco. Se necesita Podman, Python 3.11–3.14 con `venv`, `curl`, `tar` y `unzip`.

```bash
lab="$PWD/research/vio_lab"
cache="$HOME/Documentos/ANDA ROS AR/Cache/vio"

podman build --layers -t localhost/anda-basalt:fase0 -f "$lab/Containerfile.basalt" "$lab"
podman build --layers -t localhost/anda-openvins:fase0 -f "$lab/Containerfile.openvins" "$lab"

"$lab/fetch.sh" tumvi "$cache"
# Cuando toque repetir en EuRoC:
"$lab/fetch.sh" euroc "$cache"

python3 -m venv "$cache/metrics-env"
"$cache/metrics-env/bin/pip" install -r "$lab/requirements.txt"
"$cache/metrics-env/bin/python" "$lab/metrics.py" --self-check

seq="$cache/datasets/dataset-room1_512_16"
run=$(mktemp -d "$cache/tumvi.XXXXXX")
VIO_CPUS=2 "$lab/run.sh" basalt tumvi "$seq" "$run/basalt"
VIO_CPUS=2 "$lab/run.sh" openvins tumvi "$seq" "$run/openvins"
"$cache/metrics-env/bin/python" "$lab/metrics.py" "$seq" "$run/basalt" "$run/openvins" | tee "$run/metrics.json"
```

En EuRoC, usa el perfil `euroc` y `$cache/datasets/MH_01_easy`. La descarga de EuRoC usa el rango ZIP64 del miembro ASL publicado por ETH y verifica su CRC y longitud. El tar de TUM-VI se comprueba contra el MD5 publicado por TUM antes de extraer. Conserva los SHA-256 que emite `fetch.sh`. Reserva unos 10 GB para archivos y extracciones, y varios GB adicionales para las imágenes. [TUM-VI](https://cvg.cit.tum.de/data/datasets/visual-inertial-dataset) · [EuRoC en ETH Research Collection](https://www.research-collection.ethz.ch/entities/researchdata/bcaf173e-5dac-484b-bc37-faf97a594f1f)

Las recetas fijan la base OCI, la versión y el SHA-256 de Basalt, y el commit de OpenVINS. APT resuelve los paquetes de Jammy en el momento de construir. Conserva el ID de la imagen de cada corrida para reproducir con los mismos binarios. El argumento `BUILD_JOBS` controla la concurrencia de compilación de OpenVINS. [Basalt 0.1.7](https://gitlab.com/VladyslavUsenko/basalt/-/releases/0.1.7) · [OpenVINS sin ROS](https://docs.openvins.com/gs-installing-free.html)

## Protocolo de medición

- Ejecuta en serie. Para comparar rendimiento, alterna el orden, usa el mismo presupuesto de CPU y repite con la caché caliente y el equipo sin otra carga intensa. El límite CFS admite migraciones entre núcleos. `VIO_CPUS` también limita TBB en Basalt y ajusta los hilos de OpenCV en OpenVINS. La inicialización de OpenVINS se ejecuta de forma síncrona. Los dos estimadores conservan el resto de su configuración oficial.
- TUM-VI `room1` tiene referencia MoCap durante el recorrido. OpenVINS convierte el PNG mono16 a mono8 con un factor fijo de 1/256 y usa sus máscaras oficiales. Basalt usa su ruta nativa de imagen. La comparación mide cada pipeline completo con sus configuraciones de cámara, detector y seguimiento propias.
- Cada corrida escribe `trajectory.csv`, `time.txt`, `run.txt` y `log.txt`. Evalúa la posición de la IMU. La métrica principal es ATE RMSE tras un ajuste rígido SE(3) sin cambio de escala. Se usa la intersección de frames con pose de ambos y referencia interpolable, y se publica cuántos se evaluaron. El error de desplazamiento a 1 s mide el cambio del error de posición en el marco mundial alineado.
- Cobertura, primera pose, cola sin pose y huecos mayores de 100 ms se calculan sobre la secuencia completa. Son señales offline de continuidad. CPU total y RSS corresponden al proceso de replay. El cociente de duración de secuencia a tiempo de pared mide throughput y depende también del acceso a los PNG.

## Grabaciones ANDA

La rama de calibración incluye `scripts/anda_recorder.py`. Trabaja con una copia de `session.sqlite3` en el cache. Para una sesión activa o interrumpida, conserva sus archivos SQLite asociados y sigue el procedimiento del grabador. En `TEST_01` se verificó que el backup solo contiene el SQLite cerrado.

```bash
python3 scripts/anda_recorder.py inspect --deep --json "$cache/anda/TEST_01"
python3 scripts/anda_recorder.py replay "$cache/anda/TEST_01" \
    --stream stereo --stream imu --stream pose_vio --export "$cache/anda/TEST_01-export-nuevo"
```

El export entrega PGM mono8 de L0/R0 y eventos JSONL con reloj SDK y host. Conserva los dos relojes, las muestras IMU originales y los huecos durante la conversión. Verifica ejes, unidades y sincronía con las fuentes del grabador y una captura controlada. La futura salida ASL requiere calibración por unidad, resolución y modo, incluida la transformación cámara–IMU y su desfase. Las poses de Carina sirven como referencia comparativa del SDK. [Laboratorio ChArUco](../stereo_calibration_lab/README.md) · [Guía de calibración](../../docs/CALIBRACION_CAMARAS.md)

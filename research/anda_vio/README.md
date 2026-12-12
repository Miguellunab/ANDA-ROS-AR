# ANDA VIO experimental

OpenVINS (`6948812`, **GPL-3.0**) con visión estéreo decimada y pose causal a ritmo de IMU (200 Hz). Solo replay offline; no está integrado en ANDA ni validado con las VITURE.

## Usar

Requiere las imágenes y datasets de [vio_lab](../vio_lab/README.md).

```bash
cd research/anda_vio
podman build -t localhost/anda-vio:exp .
V="$HOME/Documentos/ANDA ROS AR/Cache/vio"
./run.py tumvi "$V/datasets/dataset-room1_512_16" "$V/anda-vio/demo"            # perfil eco
"$V/metrics-env/bin/python" evaluate.py "$V/datasets/dataset-room1_512_16" "$V/anda-vio/demo"
```

Perfiles: `original` (config upstream, todas las imágenes), `eco` (10 Hz), `min` (6,7 Hz). Parámetros `clave=valor`: `stride`, `latency_ms` (30), `smooth_ms`, `smooth_rot_ms`, `min_support`, `blackout_s`, `blackout_len`, o claves del YAML de OpenVINS.

`eco` = 150 puntos, 25 SLAM, 20 MSCKF, 8 clones, inicialización dinámica, una imagen de cada dos. La corrección visual de posición se reparte con constante de 100 ms; la de rotación se aplica directa (suavizarla aumentaba la inclinación). La columna `valid` se apaga sin soporte visual o sin visión en 0,5 s; con `valid=0` las gafas deben mostrar negro.

## Resultados (12 dic 2026, Ryzen 7 5700, `--cpus 1`)

CPU del estimador = visión + IMU/predicción, sin decodificar PNG; % de un núcleo en tiempo real, media de 3 corridas. Precisión de `original`/`eco`/`min` en el tramo válido común (EuRoC: desde ~45 s).

| | Perfil | CPU % | Visión (Hz) | 1.ª pose válida (s) | ATE (m) | Orientación (°) | Inclinación (°) | Deriva 1 s p95 (m) | Salto máx. (mm) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| TUM-VI room1 | original | 22,2 | 19,1 | 7,5 | 0,046 | 1,42 | 0,27 | 0,036 | 8,7 |
| | eco | 10,8 | 9,5 | 6,7 | 0,044 | 1,55 | 0,37 | 0,047 | 11,5 |
| | min | 9,9 | 6,4 | 6,8 | 0,058 | 1,57 | 0,36 | 0,051 | 10,1 |
| EuRoC MH_01 | original | 17,7 | 15,1 | 45,1 | 0,090 | 1,97 | 0,40 | 0,051 | 42,1 |
| | eco | 7,6 | 9,9 | 2,5 | 0,082 | 1,44 | 0,21 | 0,065 | 9,1 |
| | min | 5,6 | 6,6 | 2,6 | 0,087 | 1,41 | 0,21 | 0,064 | 9,2 |

En EuRoC completo (desde la primera pose) `eco` da ATE 0,110–0,119 m: el arranque dinámico usa Ceres multihilo con límite de tiempo y no es determinista.

CPU total del proceso con decodificación (s), comparable con Basalt a 1 CPU: TUM-VI Basalt 53 / original 48 / eco 23; EuRoC Basalt 89 / original 46 / eco 20. Basalt procesa todas las imágenes.

Apagón (imágenes negras desde t=80 s, `eco`): `valid` cae a los 0,44–0,63 s y vuelve 0,5–1,1 s después de recuperar imagen. Error respecto al marco previo (mediana): tras 2 s, 4,5–4,7 cm; tras 5 s, 9 cm (TUM) y 19 cm (EuRoC), frente a 3–6 cm sin apagón. **Tras una pérdida larga hay que volver a confirmar el suelo.**

## Límites

- Las cifras son de x86; no extrapolan al UNO Q. `update` p95 llega a 22 ms aquí, y la latencia simulada es 30 ms: con 100 ms el ATE de EuRoC sube a 0,15 m.
- `smooth_ms` reduce el salto máximo (30→12 mm TUM, 64→9 mm EuRoC) a cambio de saltos típicos algo mayores en TUM (p99 3,7→6,4 mm).
- El umbral `min_support=4` se ajustó sobre estas dos secuencias; el apagón es la única pérdida probada.
- Falta: calibración VITURE por unidad, entrada en vivo, plano del suelo y medición en el hardware.

# Pruebas físicas del 14 de diciembre: ANDA VIO Lite en el UNO Q con VITURE

Objetivo del día: medir ANDA VIO Lite en el Cortex-A53 del Arduino UNO Q, conectar las VITURE por el puente RAW, calibrar la unidad y decidir si Lite puede sustituir al VIO interno de Carina. OpenVINS queda como alternativa intercambiable con el mismo motor.

Rama: `agent/claude/vio-final`. Código: `research/anda_vio/`. Estado técnico y resultados: [research/anda_vio/README.md](../research/anda_vio/README.md).

**Ejecutada en parte el 14 de diciembre**: ver [resultados](../research/anda_vio/results/2026-12-14/LEEME.md). El texto que sigue es el plan original; cuando se escribió, las cifras de referencia eran de un Ryzen 7 5700 (x86) o de qemu. Sirven para comparar variantes. No sirven como rendimiento de la placa.

## 0. Material

| Qué | Dónde | Tamaño |
|---|---|---|
| Paquete ARM64 (motor Lite y OpenVINS, puente, herramientas) | `research/anda_vio/dist/anda-vio-unoq.tar.gz` (Git LFS) o `Paquetes/anda-vio-unoq/` en el PC | ~16 MB |
| Flujo de banco TUM-VI room3, 30 s, y su configuración | `research/anda_vio/dist/bench-room3-30s.tar.gz` (Git LFS) o `Paquetes/anda-vio-unoq/` | ver `dist/LEEME.md` |
| SDK VITURE para Linux ARM64 (`libglasses.so`) y el PID de las gafas | El mismo que usa `anda_ar_linux` (rama `agent/claude/unoq-v036`) | — |
| Mac con la app de calibración ChArUco y el tablero impreso | [CALIBRACION_CAMARAS.md](CALIBRACION_CAMARAS.md) | — |
| Cinta adhesiva para marcar un punto de salida en el suelo, metro | Para el recorrido cerrado | — |

Descarga en un equipo con Git LFS:

```bash
git clone --branch agent/claude/vio-final https://github.com/Miguellunab/ANDA-ROS-AR.git
cd ANDA-ROS-AR && git lfs pull --include "research/anda_vio/dist/*"
```

Copiar a la placa (sustituir `unoq` por su dirección):

```bash
scp research/anda_vio/dist/anda-vio-unoq.tar.gz research/anda_vio/dist/bench-room3-30s.tar.gz unoq:~/
```

En la placa:

```bash
tar xzf anda-vio-unoq.tar.gz && tar xzf bench-room3-30s.tar.gz && cd anda-vio-unoq
```

Si `./anda_engine` no arranca, ver la tabla de fallos (§7).

## 1. Coste en la placa con un flujo grabado (20 min, sin gafas)

Cerrar ANDA y Carina. Primero Lite y luego OpenVINS, sobre el mismo flujo:

```bash
./unoq_bench.py --config ~/bench-room3/config/estimator_config.yaml --stream ~/bench-room3/stream.bin --out ~/res-lite
```

```bash
./unoq_bench.py --profile openvins --config ~/bench-room3/config/estimator_config.yaml --stream ~/bench-room3/stream.bin --out ~/res-ov
```

Cada uno hace dos pasadas: `coste` (sin perder cuadros; `cpu_pct_core` = CPU por segundo de datos) y `vivo` (al ritmo del sensor: latencia, cuadros perdidos, validez, CPU por hilo, MHz y temperatura). Anotar `coste.cpu_pct_core`, `coste.update_ms_p95`, `vivo.frames_dropped`, `vivo.latency_ms_p99` y `vivo.temp_c_max`.

Qué esperar: en x86, Lite gasta un tercio de la CPU de OpenVINS (4,2 % frente a 12,9 % de un núcleo) y su p95 de actualización es unas 5 veces menor. En el A53 las cifras absolutas serán varias veces mayores; lo que se compara es la proporción entre perfiles y el valor frente a Carina (`MsckfVio`, 81,8–86,9 % de un núcleo en las medidas anteriores de la placa). Criterio: Lite se mantiene si `vivo.frames_dropped` es bajo (≲ 2 %) y la CPU es claramente menor que la de Carina.

Precisión: copiar `~/res-lite/engine.jsonl` al PC y puntuarlo contra la referencia de TUM-VI:

```bash
V="$HOME/Documentos/ANDA ROS AR/Cache/vio"
"$V/metrics-env/bin/python" -c 'import sys; sys.path.insert(0, "research/anda_vio"); from anchor_metrics import analyze; import json; print(json.dumps(analyze(sys.argv[1], sys.argv[2]), indent=1))' "$V/datasets/dataset-room3_512_16" res-lite/engine.jsonl
```

## 2. ¿Se puede apagar el VIO de Carina sin perder los sensores? (10 min)

`set_dof_type_carina` admite 1 (6DoF, con VIO) y 0 (3DoF). El script prueba los dos modos con el puente RAW, sin pedir poses, y mide la CPU por hilo:

```bash
./carina_check.sh /ruta/libglasses.so 0xPID 20
```

| Resultado | Lectura | Decisión |
|---|---|---|
| A. `dof=0`: estéreo ~20 Hz, IMU presente, `MsckfVio` ~0 % | El VIO interno se apaga y los sensores siguen | Usar `DOF=0` + Lite. Es el caso que buscamos |
| B. `dof=0`: 0 pares estéreo | El estéreo RAW exige 6DoF | Ver alternativas (§6) |
| C. `MsckfVio` alto en los dos modos | La API pública no apaga el VIO | Ver alternativas (§6) |

Anotar también la CPU total del proceso del puente en cada modo: es lo que costaría el SDK como simple fuente de datos.

## 3. Puente RAW: ritmos, unidades y reloj (15 min)

Grabar 30 s con las gafas quietas sobre la mesa y 30 s moviéndolas (usar el `DOF` elegido en §2):

```bash
./bin/anda_viture --sdk /ruta/libglasses.so --pid 0xPID --dof 0 --seconds 30 > ~/quieto.stream
./anda_calib info ~/quieto.stream
```

Comprobar:

- `imu_hz` estable (TEST_01 daba 985 Hz) y `imu_backwards` = 0; `frame_hz` ≈ 20 con `frame_max_gap_ms` < 150.
- `acc_norm_still` ≈ 9,8 y `acc_units` = `m/s2`. Si sale ≈ 1 (en g), grabar con `--acc-scale 9.81`.
- `gyro_units`: si el pico en reposo o el giro supera 20, el giróscopo llega en °/s: `--gyro-scale 0.0174533`.
- `overlap_s` ≈ duración y `cam_minus_imu_start_s` pequeño: IMU y estéreo comparten reloj.
- `size` = `[640,480]` y `dark_frames` = 0 con buena luz.

Si el orden de la IMU fuera giróscopo-acelerómetro (`acc_norm_still` absurdo pero aparece ≈ 9,8 en otro tramo), añadir `--gyro-first 1`. Estas opciones del puente no requieren recompilar.

## 4. Calibración de la unidad (45–60 min)

No hay calibración real de las VITURE en el proyecto: la del backup es una sesión sin resultado y el `rig.json` de `recorder-runtime` es sintético. Hay que medirla mañana.

1. **Intrínsecos y L0→R0** en el Mac con la app ChArUco, modo **Grayscale L0 / R0** ([guía](CALIBRACION_CAMARAS.md)). Límites: < 2 px de reproyección, < 3 px de transferencia, < 1 px vertical tras rectificar. Copiar `intentos/<fecha>/rig.json` a la placa o al PC.
2. **Primera configuración** (sin IMU todavía):
   ```bash
   ./rig_to_kalibr.py rig.json ~/cfg
   ```
3. **Giro IMU→cámara y desfase.** Frente a una escena con textura y buena luz, girar las gafas a mano en los tres ejes durante 60 s, con poca traslación:
   ```bash
   ./bin/anda_viture --sdk /ruta/libglasses.so --pid 0xPID --dof 0 --seconds 60 > ~/giros.stream
   ./anda_calib imucam ~/giros.stream ~/cfg/kalibr_imucam_chain.yaml > ~/imucam.json
   ```
   Aceptar si `residual_rad_s` < 0,2, `gyro_scale_visual_over_imu` entre 0,9 y 1,1, `edge_of_search` = false y `pairs` > 200. Con TUM-VI la herramienta recupera la rotación de fábrica con ~0,5° de diferencia y desfase 0.
4. **Traslación IMU→cámara**: no se observa con giros. Medirla del diseño o con regla (posición de la IMU en el marco de L0: +X derecha, +Y abajo, +Z delante, en metros). Unos centímetros de error son tolerables.
5. **Ruido de la IMU** con la grabación quieta: `./anda_calib info ~/quieto.stream > ~/quieto.json`.
6. **Configuración final:**
   ```bash
   ./rig_to_kalibr.py rig.json ~/cfg --imucam ~/imucam.json --p-imu-in-cam0 0.00,0.00,0.00 --imu-noise ~/quieto.json
   ```
   (sustituir la traslación medida). El YAML deja escrito qué es medido y qué es supuesto.

## 5. VIO con las gafas (30–60 min)

Primero sobre grabaciones (reproducibles y fáciles de comparar), luego en vivo.

1. **Recorrido cerrado grabado.** Marcar un punto en el suelo. Arrancar quieto 3 s sobre la marca, caminar 1–2 minutos por la oficina girando la cabeza con normalidad y volver a la marca con la misma orientación:
   ```bash
   ./bin/anda_viture --sdk /ruta/libglasses.so --pid 0xPID --dof 0 --seconds 120 > ~/vuelta.stream
   ./bin/anda_viture --replay ~/vuelta.stream | ./anda_engine ~/cfg/estimator_config.yaml backend=1 reloc=1 reloc_v3=1 keep_map=1 mask=1 reloc_rinf=30 > ~/vuelta-lite.jsonl
   ./loop_check.py ~/vuelta-lite.jsonl
   ```
   Repetir con OpenVINS quitando `backend=1`. `loop_check.py` da validez, reinicios, arranques, error de cierre (absoluto y en % del recorrido), giro de guiñada al volver y CPU.
2. **Reinicio en movimiento.** Grabar caminando y tapar las dos cámaras con la mano 10 s a mitad del recorrido; o desconectar el cable 3 s. Esperado: `inits` con modo 2 (alineación en movimiento) y velocidad parecida a la real; el mundo vuelve (`same_world_at_end`).
3. **En vivo** con el `DOF` elegido, guardando también el RAW para repetirlo luego:
   ```bash
   DOF=0 RECORD=~/vivo.stream ./run_live.sh ~/cfg /ruta/libglasses.so 0xPID > ~/vivo.jsonl
   ```
   En otra terminal: `./mide_cpu.py anda_engine --seconds 60` y `./mide_cpu.py anda_viture --seconds 60`.

Qué esperar (de las pruebas en x86 con datasets): primera pose válida en < 1 s, validez > 97 % sin fallos, 2 reinicios con desconexión y pérdida de IMU, el mundo vuelve en ~70 % de las pérdidas en salas. El cierre real dependerá de la calibración.

## 6. Si el VIO de Carina no se puede apagar

En orden de preferencia, sin investigar más el SDK:

1. **Carina como fuente de datos y Lite aparte, midiendo el coste total.** Si `MsckfVio` sigue activo, fijarlo a un núcleo y bajar su prioridad, y dejar los otros a Lite (`CORES` en `run_live.sh`). El hilo se identifica con `mide_cpu.py` (nombre `MsckfVio:TID`): `taskset -p -c 0 TID` y `renice +10 -p TID`. Decide la CPU total y la temperatura.
2. **Carina para la pose y la capa de mapa de ANDA encima** (relocalización, mundo persistente y enmascaramiento perceptivo de v3 sobre las poses de Carina). Evita duplicar odometría. Requiere un adaptador de poses al motor: trabajo de un día, no para mañana.
3. **Seguir con Carina sola** (la línea actual de ANDA en el UNO Q) y usar Lite solo si un dato demuestra que lo mejora.
4. Preguntar a VITURE por un modo solo-sensores (el SDK ya distingue modos de IMU `raw` y `pose` en su consulta de frecuencias).

## 7. Fallos frecuentes

| Síntoma | Causa probable | Qué hacer |
|---|---|---|
| `anda_engine` no arranca o falta una biblioteca | Paquete incompleto o ejecutado sin el envoltorio | Ejecutar `./anda_engine` (no `bin/anda_engine`); revisar `MANIFEST.txt` |
| El motor imprime `NO_CALIB` | YAML con `REEMPLAZAR` o resolución distinta | Generar con `rig_to_kalibr.py`; comprobar `size` en `anda_calib info` |
| `anda_viture`: `falta xr_device_provider_*` o `rc=1` | SDK distinto o gafas ocupadas | Cerrar `anda_ar_linux`; comprobar ruta del SDK y PID |
| 0 pares estéreo | Modo DOF o callback distinto | Probar `--dof 1`; ver §2 |
| `INIT` permanente | Poca textura o luz, calibración mal | Más luz y textura; revisar `imucam` |
| Muchos reinicios o `broken_events` | Calibración IMU-cámara o unidades | Repetir §3–§4; probar `PROFILE=openvins` |
| CPU demasiado alta o cuadros perdidos | A53 al límite | `vision_hz=8`, luego `lite_feats=90`; comprobar MHz y temperatura |
| La pose se mueve con la cabeza quieta | Desfase o rotación IMU-cámara | Repetir `imucam` con giros más amplios |

El motor apaga la salida (`valid=0`) sin seguimiento: las gafas deben mostrar negro (invariante de seguridad de AGENTS.md).

## 8. Qué registrar

Por prueba: fecha y hora, unidad VITURE, versión del SDK, `MANIFEST.txt` del paquete, comando exacto, `result.json`/`loop_check.py`, MHz y temperatura. Guardar los `.stream` en `Cache/vio/grabaciones/2026-12-14/` del PC (fuera de Git) y anotar los resultados en `research/anda_vio/README.md`.

# Paquete ANDA VIO para el Arduino UNO Q (ARM64, Cortex-A53)

Guía completa: `docs/PRUEBAS_UNOQ_VITURE.md` en la rama `agent/claude/vio-final` del repositorio. Aquí, lo mínimo.

El paquete es autónomo: trae sus bibliotecas y su cargador, así que no depende de las de la placa. `MANIFEST.txt` lista la fuente y los hashes.

| Archivo | Para qué |
|---|---|
| `anda_engine` | Motor VIO. `backend=1` = **Lite** (por defecto en los scripts); sin `backend` = OpenVINS (alternativa) |
| `bin/anda_viture` | Puente RAW del SDK VITURE → protocolo del motor. Graba (`> x.stream`) o reproduce (`--replay`) |
| `anda_calib` | `info`: ritmos, unidades y ruido de un flujo. `imucam`: giro IMU→cámara y desfase a partir de giros |
| `rig_to_kalibr.py` | `rig.json` de la app ChArUco → configuración Kalibr del motor |
| `carina_check.sh` | Comprueba si el VIO interno de Carina se apaga con `dof=0` sin perder IMU ni estéreo |
| `run_live.sh` | Gafas → motor en vivo (`PROFILE=lite|openvins`, `DOF`, `RECORD`) |
| `unoq_bench.py`, `mide_cpu.py` | Coste en la placa con un flujo grabado; CPU por hilo de cualquier proceso |
| `config_viture/` | Plantillas; `rig_to_kalibr.py` genera la configuración real |

Orden corto:

```sh
tar xzf anda-vio-unoq.tar.gz && cd anda-vio-unoq
./unoq_bench.py --config ~/bench-room3/config/estimator_config.yaml --stream ~/bench-room3/stream.bin --out ~/res-lite
./unoq_bench.py --profile openvins --config ~/bench-room3/config/estimator_config.yaml --stream ~/bench-room3/stream.bin --out ~/res-ov
./carina_check.sh /ruta/libglasses.so 0xPID 20
./bin/anda_viture --sdk /ruta/libglasses.so --pid 0xPID --dof 1 --seconds 60 > ~/giros.stream
./anda_calib info ~/giros.stream
```

Las cifras de x86 o de qemu no valen como medidas del UNO Q. Sin calibración de la unidad el motor no debe usarse con las gafas.

# Calibración de cámaras

- `patterns.yaml` contiene las dimensiones de los patrones usados en el proyecto.
- `webcam.yaml` conserva la calibración de referencia del portátil a 640 × 480. Los lanzamientos históricos la pueden leer.
- `local/<nombre>/camera.yaml` contiene los parámetros de un dispositivo y modo de captura. Git ignora `local/`. Usa un nombre distinto por webcam y modo, por ejemplo `pi4-logitech-yuyv-640x480`.

Exporta `ANDA_VIDEO_DEVICE` con la ruta de captura y `ANDA_CALIBRATION` con el nombre elegido. `./scripts/anda camera --gui` habilita la escritura en ese directorio para **COMMIT**. `./scripts/anda v0.2` lo monta en solo lectura. Si cambias el ajuste de lente, el formato o la resolución, genera y verifica la calibración correspondiente. [Guía de calibración paso a paso](../docs/RASPBERRY_PI.md#4-calibrar-esa-webcam)

Para compartir la calibración entre checkouts, exporta `ANDA_CALIBRATION_ROOT` con el directorio externo que contiene las carpetas por modo. Cada carpeta conserva su `camera.yaml`. La ruta monocular usa la calibración en solo lectura. El banco USB/CSI también genera intrínsecos JSON y una calibración estéreo independiente. [Banco Raspberry Pi 4](../docs/PI4_HARDWARE.md)

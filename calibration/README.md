# Calibración persistente de la webcam

Este directorio almacena de forma persistente los parámetros de calibración de la cámara física:

- `patterns.yaml`: dimensiones medidas de los patrones impresos (tablero de ajedrez `9x6` de `0.025 m` y marcador ArUco `DICT_4X4_50` ID `0` de `0.150 m`).
- `webcam.yaml`: archivo YAML de ROS (`CameraInfo`) generado al pulsar **COMMIT** en `camera_calibration`. `camera.launch.py` lo carga automáticamente mediante `file:///workspace/calibration/webcam.yaml`.

La calibración es válida para la resolución y el modo de captura usados al generarla (por defecto `640x480`). Si cambias la resolución, vuelve a calibrar la cámara.

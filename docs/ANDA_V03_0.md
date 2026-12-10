# ANDA V0.3.0 — VITURE Luma Ultra (macOS Apple M2 + ROS 2 Jazzy)

Implementación funcional de ANDA sobre hardware real **VITURE Luma Ultra** (Carina 6DoF + IMU + cámara frontal RGB `1920x1080`) preservando intacta la estación base de `/Volumes/HumanDev/ANDA ROS 2/anda_mac`.

## 1. Decisión de base técnica

- Se toma como base `origin/development/viture-camera-renderer` (`41b291f`, que contiene los avances de **V0.2.7** `44465a5` sobre **V0.2.6** `febf370` — no existe rama remota separada `v0.2.7`), combinada con las conversiones de marcos y rumbo de marcha de `origin/development/viture-hardware-bridge`.
- Se simplifica el pipeline eliminando la estimación monocular de homografía por flujo óptico (`FloorTracker`), reemplazándola por homografía analítica exacta derivada de Carina 6DoF + `T_glasses_rgb_optical` interpolada al instante `capture_mono_ns` del fotograma RGB.
- Se conservan `FloorMemoryGrid` (V0.2.7) y `AdaptiveLinePlanner` (V0.2.7, filas independientes sin corredor obligatorio ni líneas longitudinales) y se elimina todo patrón de demostración inventado: si se pierde el seguimiento (`status != 0`) o no hay suelo seguro confirmado, las gafas muestran negro puro `#000000`.

## 2. Comando de inicio y flujo rápido

```bash
# Iniciar ANDA V0.3.0 en las gafas + Dev Viewer en el Mac
/Volumes/HumanDev/ANDA-ROS-AR/scripts/anda-v030

# Grabar una sesión corta real (pose 6DoF + IMU + RGB) al disco externo
/Volumes/HumanDev/ANDA-ROS-AR/scripts/anda-v030 record --duration 15

# Reproducir y evaluar una sesión sin gafas (con visor o headless + MP4)
/Volumes/HumanDev/ANDA-ROS-AR/scripts/anda-v030 replay /Volumes/HumanDev/ANDA-V030-Recordings/<sesion> --show
/Volumes/HumanDev/ANDA-ROS-AR/scripts/anda-v030 replay /Volumes/HumanDev/ANDA-V030-Recordings/<sesion> --headless --save-video /Volumes/HumanDev/ANDA-V030-Recordings/replay.mp4

# Calibrar intrínsecos K/D de la cámara frontal RGB con tablero de ajedrez
/Volumes/HumanDev/ANDA-ROS-AR/scripts/anda-v030 calibrate-rgb --session /Volumes/HumanDev/ANDA-V030-Recordings/<sesion>
```

Atajos en el Dev Viewer: `R` recentra origen y rumbo, `S` alterna máscara semántica, `H` alterna HUD en gafas, `V` inicia/detiene grabación, `+`/`-` ajusta altura ocular, `Q`/`ESC` cierra.

## 3. Frecuencias (Perfil ECO, 8 GB RAM)

- `AndaAR_v030.app` (nativo macOS): renderizado y sondeo Carina 6DoF a **60 Hz** (`predict_ms = 12 ms`).
- `v03_node` planificación y envío UDP: **25 Hz**.
- `OnnxSemanticSegmenter`: **7 Hz** en hilo dedicado sobre `640x360` (`input 256x192`, `intra_op_threads=2`, 1 solo modelo cargado en RAM).

## 4. Calibración y modelos pendientes de Fedora

- [`config/v030/viture_calibration.yaml`](../config/v030/viture_calibration.yaml) marca explícitamente `calibrated: false` para parámetros aún no medidos físicamente: intrínsecos `rgb_camera`, extrínseca `rgb_extrinsic`, óptica subjetiva `display_optics` y altura ocular `eye_height_m`.
- Modelos descargados en `/Volumes/HumanDev/anda_env/models/`: `segformer-b0-ade20k-fp32.onnx` (activo por defecto en M2, ~30 ms/frame en `256x192`) y `segformer-b0-ade20k-int8.onnx`.
- Pesos presentes originalmente en Fedora que **no** están en el Mac: `segnext_tiny_256x192_fp32.onnx` y `segnext_tiny_320x256_fp32.onnx`. Si se copian a `/Volumes/HumanDev/anda_env/models/`, el perfil `model_id: auto` los seleccionará automáticamente.

## Captura de sensores para investigación

Para preservar los flujos completos de IMU, RGB y estéreo Carina, además de las poses y tiempos originales, usa [el grabador multisensorial](MULTISENSOR_RECORDER.md).

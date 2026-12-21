# Investigación realizada

Cada línea de investigación vive en un área (rama) y deja sus resultados en `docs/` e `research/` de esa rama. Los hallazgos están resumidos aquí; para el detalle, abre el documento en la rama indicada (`git show <rama>:<ruta>`). Las ramas originales se recuperan según [ARCHIVE.md](ARCHIVE.md).

> Las cifras son las publicadas en cada informe, en las condiciones allí descritas. Ninguna es validación clínica.

## Área `lab/perception` (era v0.2, IA sobre Linux)

Historia: base v0.2.2 + 8 integraciones.

| Línea | Documento (en `lab/perception`) | Resultado principal |
|---|---|---|
| Replay Lab | `docs/REPLAY_LAB.md` | Reproduce cámara grabada con rosbag2 sobre el launch y mide cada perfil en proceso nuevo; fija el contrato de flujo VITURE |
| Dataset Lab | `docs/DATASET_LAB.md`, `research/dataset_lab/RESULTS.md` | Matriz de vídeo real (1-dic-2026, Ryzen 5 3500U) con SHA-256 de bags y modelo; catálogo y licencias de datasets |
| Optimization Lab | `docs/OPTIMIZATION_LAB.md` | Campaña de optimización de V0.2.2 con biblioteca ajuste/reservado y hallazgos de seguridad |
| AI Lab | `research/ai_lab/REPORT.md` | SegFormer-B0 INT8 se conserva como solución provisional por su seguridad con obstáculos/escaleras (80 imágenes, 78 ejecuciones); **TopFormer-Small INT8** gana en eficiencia ARM64/licencia (≈6.7× más rápido a 320×256); SegNeXt-Tiny/EfficientViT-B1 lideran en calidad FP32 |
| Percepción multimodelo | `docs/MULTI_MODEL_PERCEPTION.md` | Registro intercambiable de modelos ONNX con taxonomía unificada de 5 clases y presets ajustados |
| Seguimiento sin marcadores | `research/markerless/README.md` | Opciones de anclaje al suelo con Carina 6DoF + RGB, webcam en Pi 4 o estéreo lateral; base de la decisión de v0.2 |
| Fast pose | `docs/FAST_POSE_PROVIDER.md` | Salida rápida opcional que reproyecta líneas con orientación giroscópica (vigencia ≤ 100 ms), validada con replay sintético sin hardware |

## Área `lab/sensing-calibration` (hardware VITURE, v0.3.0–v0.3.1)

| Línea | Documento | Resultado principal |
|---|---|---|
| Grabador multisensorial | `docs/MULTISENSOR_RECORDER.md` | Grabador independiente (IMU ~1 kHz, pose, RGB 1920×1080, estéreo gris 640×480) a SQLite |
| Benchmark multisensorial offline | `docs/MULTISENSOR_BENCHMARK_REPORT.md` | 4 capturas reales. `pose_vio` del SDK 2.4.3 entrega una matriz 4×4 (no 7 floats como documenta el header); `pose_predicted` solo predice rotación (error p95 14×–22× menor a t+12 ms); girar la cabeza sin caminar genera 2.5 m de recorrido falso (radio de cuello ≈ 16 cm); el ajuste manual de gafas se distingue por jerk IMU; las cámaras estéreo carecen de calibración pública (desalineación epipolar ≈ 14–15 px) |
| ANDA VIO (sin ROS) | `research/anda_vio/README.md`, `docs/PRUEBAS_UNOQ_VITURE.md` | Estimador propio Lite (≤ 33 estados) con capa de mapa persistente; en x86 un tercio de la CPU de OpenVINS con precisión equivalente en TUM-VI/EuRoC; arranque en movimiento por alineación visual-inercial; paquete ARM64 para el UNO Q y herramientas de calibración VITURE. Sin medir aún en la placa ni con las gafas |
| Calibración estéreo | `research/stereo_calibration_lab/` | Geometría estéreo en escala de grises y calibración guiada visualmente (estéreo + RGB) con reutilización de priors |
| ChArUco | `docs/CALIBRACION_CAMARAS.md` | App de calibración automática para Luma Ultra (RGB y cada cámara gris por separado) |
| SQLite WAL del grabador | commit `b65f6b7` (`wip`) | Reescritura del almacenamiento del grabador. **Rescatada sin validar el 2026-12-10**; verificar en hardware antes de promover |

## Área `lab/guidance` (líneas, rumbo, marcha; resultados ya integrados en `develop`)

Los resultados están en `main`/`develop` porque entraron en la línea principal:

| Línea | Documento | Resultado principal |
|---|---|---|
| Transición progresiva y modo híbrido (v0.3.2) | `docs/ANDA_V032_PROGRESSIVE_HEADING_LAB.md` | Renovación progresiva de la pista en giros con anclaje al suelo de 0.00000 mm de deriva |
| Regla de proximidad (v0.3.2) | `docs/ANDA_V032_NEAR_PROXIMITY_LAB.md` | Distribución espacial fija y regla de cercanía para la óptica OLED |
| Rumbo robusto | `docs/ANDA_ROBUST_HEADING.md`, `docs/results_robust_*` | La oscilación lateral de la cabeza (≈ 30 mm rms a 0.5 Hz) producía ≈ 26° de error a 0.28 m/s; estimador sobre ≈ 1 zancada con incertidumbre σ |
| Salud del tracker (v0.3.6) | `docs/ANDA_TRACKER_HEALTH.md`, `docs/results_tracker_health/` | 0 falsas alarmas en sesiones limpias; detección de deriva vertical en ≈ 1 s; error de rumbo tras reinicio de marco 1.4°–8.3° con guarda frente a 6.3°–62° sin ella |
| Integración v0.3.6 | `docs/results_v036_integration/` | 81 pruebas pasan, 1 sensible a la carga (`test_live_mp4_audio_mux_*`, falla igual en v0.3.5, pasa aislada) |

## Área `platform/hardware`

| Línea | Documento | Resultado |
|---|---|---|
| Raspberry Pi 4 | `docs/RASPBERRY_PI.md` | Modos de hardware, calibración y flujo de actualización |
| VITURE ECO / USB | `docs/ANDA_ECO_Y_DIAGNOSTICO_USB.md` | Herramienta 6DoF-only, mapeo de los dos controladores xHCI y guía de aislamiento de fallos |
| Arduino UNO Q | `docs/ANDA_UNO_Q_GUIDE.md` | Portado v0.3.3 a Linux ARM64 con render GLES2, bucle directo, visor web y app GTK; diagnóstico de deriva VIO |

## Prototipo UNO Q (14 al 18-dic-2026, integrado en `develop`)

| Línea | Documento | Resultado |
|---|---|---|
| Geometría del suelo | `docs/ANDA_LAB_GEOMETRIA.md` | Las líneas avanzan con la persona 4 cm por metro en vez de 18 (reproducción de sesiones) |
| Pasillo con P02 | `docs/ANDA_LAB_INFORME_PASILLO.md` | Causa de que las líneas se movieran al girar la cabeza; la diagonal sigue abierta |
| Vibración del metrónomo | `docs/ANDA_LAB_VIBRACION.md` | Filtro de 40 Hz; caminando 69–72 %, igual con y sin metrónomo, una persona |
| Metrónomo adaptativo | `docs/ANDA_METRONOMO_ADAPTATIVO_LAB.md` | Laboratorio |
| Resumen de marcha | `docs/ANDA_GO.md` | Pasos, distancia, cadencia y pausas |
| Audio por DisplayPort | `tools/audio_dp/README.md`, `docs/ANDA_SERVICIO.md` | Modo de vídeo que evita los cortes de imagen; causa y arreglo de los cortes de IMU |
| Giro, recuperación y centrado | `docs/ANDA_GIRO_Y_SUELO.md` | Experimental, apagado |
| 3D por ojo | `docs/ANDA_PRESENTAR.md`, `tools/anda_sbs/` | Full SBS desde el UNO Q; 34 fps en 3D frente a 60 en 2D, en la mesa |
| Consumo en 3D | `docs/ANDA_3D_CONSUMO.md` | Medición de CPU por modo |
| Carina en proceso aparte | `docs/ANDA_UNOQ_CARINA_LIFECYCLE.md` | Solo en `platform/hardware` |

## Cómo añadir investigación nueva

1. Trabaja en `lab/<área>` (rama temporal `agent/<agente>/<tema>` si es largo).
2. Documenta en `docs/` o `research/<tema>/` con comandos de reproducción y datos de entorno.
3. Añade una fila aquí (en `main`/`develop`). Las investigaciones no llevan tag.

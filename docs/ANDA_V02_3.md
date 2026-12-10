# ANDA V0.2.3 · Anclaje geométrico, trayecto conectado y líneas estables

Rama `development/v0.2.3` — integra las capacidades de **Multi-Model Perception** (`research/multi-model-perception`) y **Optimization Lab / Replay Lab** (`research/optimization-lab`) sobre ANDA V0.2.2, y rediseña el núcleo matemático y visual de las líneas de asistencia inspirándose en la arquitectura `Trayecto` + corredor conectado de `anda_sim` (`/home/miguel/Documentos/ROS 2/src/anda_sim/`).

## Cambios principales de arquitectura y algoritmo

### 1. Geometría planar y seguimiento visual (`ground_geometry.py`, `floor_tracker.py`)
- **Proyección y ángulos coherentes en `SE(3)`**: `project_homography_to_se3`, `refine_planar_pose_se3`, `extract_camera_angles_deg`, `estimate_initial_pitch_deg` y mejora de `estimate_camera_ground_pose` e interpolación `SE(3)` en `HomographyHistory.lookup`.
- **Seguimiento LK + recuperación ORB robusta**: ventana piramidal `(21, 21)`, `maxLevel=3`, umbral bidireccional adaptativo, muestreo uniforme en rejilla `4x3` (`_detect_ground_features`), rescate ORB inmediato previo a pasar a `LOST`, `reinit_timeout_s=0.25`, filtro conectado mínimo (`>= 1.5 %`) en la máscara semilla y validación suave de ortogonalidad/altura/alabeo en homografía sin depender de `solvePnPRefineLM` sobre intrínsecos aproximados.
- **Estimación automática de inclinación (`auto_pitch_estimation=true`)**: habilitada por defecto en `anda_v02_node.launch.py` y `anda_v02.launch.py`.

### 2. Percepción multimodelo y vetos semánticos (`taxonomy.py`, `segmenter.py`, `config/perception/`)
- **Vetos de seguridad en `probs_to_mask`**: exclusión explícita de agua (`ADE20K_WATER_IDS`, umbral `0.24`), arena/barro cuando coexiste probabilidad de agua (`>= 0.020`), superficies elevadas como mesas/encimeras/camas (`ADE20K_ELEVATED_SURFACE_IDS`, umbral `0.22`) y oscuridad extrema (`min_floor_luma=16`).
- **Configuración segura por defecto**: `segformer_b0_int8_safety.yaml` (`SegFormer-B0 INT8` `256x192`, `confidence_threshold=0.50`, `floor_confidence_threshold=0.58`), seleccionada tras comparar empíricamente con `seaformer_tiny_fp32_384x288.yaml` y `topformer_small_fp32_320x256.yaml`.

### 3. Memoria métrica del corredor (`floor_memory.py`)
- Rejilla egocéntrica/mundial ampliada (`200x200` celdas, origen `(-5.0, -2.5)` m, alcance `6.0 m`, ángulo rasante mínimo `4.5°`).
- **Frustum seguro automático**: `compute_frustum_tangents` calculado automáticamente cuando `frustum_bounds` es `None`, evitando envolventes erróneas por distorsión radial.
- Dominancia estricta de obstáculos y consulta transversal precisa (`scan_corridor_grid`, `scan_lateral_band`).

### 4. Planificador por `GroundTrajectory` y renderizado limpio (`adaptive_planner.py`, `v02_renderer.py`, `v02_node.py`)
- **Marco virtual `GroundTrajectory`**: mantiene fase longitudinal fija (`s_k = row_index * spacing_m`) anclada al origen sobre el suelo; las líneas nacen ordenadamente al frente y desaparecen atrás con suavizado *smoothstep*.
- **Corredor conectado por programación dinámica (`_extract_connected_corridor`)**: adapta centro lateral y anchura útil al espacio libre conectado, tolerando breves parpadeos de `CELL_UNKNOWN` cerca de los pies (`row_grace_s=0.25`) mientras corta de inmediato ante `CELL_BLOCKED`.
- **Histéresis de giro (`heading_deadzone_deg=11.0`, `heading_confirm_ms=150.0`, `fast_turn_deg=30.0`, `fast_turn_confirm_ms=75.0`)**: evita oscilaciones menores y responde con rapidez a giros intencionados conservando continuidad espacial.
- **Anti-astillas en renderizado (`v02_renderer.py`)**: filtrado conectado de islas pequeñas de suelo en `build_perception_masks` y conservación del mayor componente conectado tras el recorte por máscara (`clipped_px >= 20` y ratio mínimo `0.30`) junto con telemetría de descartes en `/anda/v02_metrics`.

## Comandos de ejecución

```bash
# 1. Compilar y verificar instalación
./scripts/anda build
./scripts/anda verify

# 2. Ejecución estándar en PC (SegFormer INT8 seguridad + auto-pitch)
ANDA_PROFILE=pc ./scripts/anda v0.2.2

# 3. Cambiar a perfil de calidad o preset multimodelo (por ejemplo SeaFormer 384x288 o TopFormer FP32)
ANDA_PROFILE=pc ./scripts/anda v0.2.2 perception_config_file:=/workspace/config/perception/seaformer_tiny_fp32_384x288.yaml
ANDA_PROFILE=pc ./scripts/anda v0.2.2 perception_config_file:=/workspace/config/perception/topformer_small_fp32_320x256.yaml

# 4. Telemetría en vivo o reinicio desde otra terminal
./scripts/anda v0.2.2-monitor
./scripts/anda v0.2.2-reset

# 5. Laboratorio de optimización y suite comparativa V0.2.2 vs V0.2.3
./scripts/optimization-lab build
./scripts/optimization-lab test
python3 research/v023/evaluate_v023.py --campaign final --configs segformer_safety
```

## Limitaciones conocidas

1. **Pérdidas visuales con desenfoque extremo o cambios bruscos de exposición** (`metro-light` `62.6 % LOST`, `citec-lobby` `44.3 % LOST`): sin IMU ni SLAM completo, el flujo óptico y ORB pierden correspondencias sobre pavimentos homogéneos o reflejantes.
2. **Falsos positivos semánticos sobre mesas muy iluminadas en primer plano** (`eth-light` `15.69 %` Vis): cuando una mesa ocupa la parte inferior del encuadre bajo luz intensa cálida, SegFormer-B0 ocasionalmente supera el veto de superficie elevada y asigna clase `floor`.
3. **Oclusión puntual y deriva en pasillos muy estrechos con múltiples obstáculos dinámicos** (`tum-people` `0.47 % Occl`, `0.62 %` solape y `0.73 m` deriva P95 al centrar la banda libre bajo escritorios).
4. **Sin sensor de profundidad**: la estimación métrica sigue asumiendo suelo localmente plano desde los ángulos/altura de cámara inicial y el contacto 2D proyectado de objetos.

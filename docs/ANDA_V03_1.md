# ANDA V0.3.1 — Núcleo Espacial Independiente de la IA (VITURE Luma Ultra)

> [!WARNING]
> **Modo de desarrollo controlado únicamente**: `ANDA V0.3.1` (`engine_mode: spatial_dev`) asume un **suelo plano, despejado y conocido** y desactiva toda clasificación semántica por IA. **No debe utilizarse como asistencia real en entornos desconocidos o con obstáculos.**

## 1. Filosofía y cambios principales respecto a V0.3.0

En `V0.3.0`, las referencias visuales dependían de la segmentación semántica en cada actualización; una clasificación errónea sobre baldosas brillantes o los propios pies marcaba suelo ocupado y destruía las líneas ancladas. `ANDA V0.3.1` separa completamente el posicionamiento espacial de la IA:

- **Núcleo espacial puro (`src/anda_ar_v03/anda_ar_v03/spatial_core.py`)**:
  - Trabaja directamente sobre la pose Carina 6DoF (sin importar `onnxruntime` ni modelos ONNX en modo `spatial_dev`).
  - Cada línea transversal nace con **identidad propia (`line_id`)** y coordenadas mundiales (`center_xy`, `tangent_xy`, `normal_xy`, `z_floor_m`) **inmutables** mientras permanece activa.
  - Si giras la cabeza, miras al frente/arriba o te desplazas, las referencias **no se destruyen ni cambian de lugar**: permanecen ancladas en el mundo y reaparecen al volver a mirar hacia el suelo.
  - Al caminar hacia adelante, solo se retiran las filas que ya salieron por detrás de los pies (`behind_retire_m = -0.35 m`, evitando huecos incluso mirando verticalmente a `85–89°`) y nacen nuevas filas hacia adelante con IDs monótonos.
  - Si `status != 0` (pérdida de seguimiento Carina), las líneas se ocultan de inmediato (`TRACKING_LOST`) para evitar alucinaciones.
- **Separación sin lag de cabeza vs movimiento (`SpatialHeadingTracker`)**:
  - Calcula el rumbo instantáneo de cabeza de forma inmune a singularidad gimbal al mirar hacia abajo (`head_forward_xy_from_quat`).
  - Calcula la dirección real de desplazamiento desde la ventana inmediata de Carina 6DoF (`move_window_s = 0.45 s`), reportando el ángulo `Cabeza - Movimiento` sin triple filtrado ni EMA pesado.
  - En modo `move_aligned`, la pista solo realinea su dirección ante giros sostenidos en marcha real (nunca por girar la cabeza quieto). Con `--lock-heading` o `[L]` queda bloqueada fija.
- **Renderizado y grabación sin sesgo (`native/anda_mac_ar/src/anda_ar_v030.mm` + `session_io.py`)**:
  - Consulta la pose **sin predicción (`predict_s = 0.0`)** en el instante `sample_mono_ns` para grabar `poses.jsonl` y sincronizar con los fotogramas RGB, y consulta separadamente la pose predicha (`predict_ms = 12 ms`) para el renderizado OLED en las gafas.
  - Corrige el cálculo de `yaw` al recentrar cuando se mira hacia abajo.
  - Añade registro de eventos (`events.jsonl`) y resumen automático en `meta.json` (`recording_summary`).
- **Visor Mac permanente (`compose_spatial_dashboard`)**:
  - Proyecta las barras y la rejilla opcional de baldosas sobre la cámara RGB usando la pose **interpolada al `capture_mono_ns` exacto del fotograma**, dibuja el rectángulo del FOV OLED de las gafas, un mapa superior BEV (`0.5 m`/cuadro) con flechas separadas (**Cian = Cabeza**, **Amarillo = Movimiento**, **Blanco = Pista**) y el motivo exacto de visibilidad/desaparición.

## 2. Uso rápido (Perfil ECO)

```bash
# 1. Compilar binario nativo macOS + workspace ROS 2 Jazzy
/Volumes/HumanDev/ANDA-ROS-AR/scripts/anda-v031 build

# 2. Iniciar ANDA V0.3.1 (gafas VITURE + visor Mac permanente, sin IA)
/Volumes/HumanDev/ANDA-ROS-AR/scripts/anda-v031 run

# Opciones útiles en desarrollo controlado:
/Volumes/HumanDev/ANDA-ROS-AR/scripts/anda-v031 run --grid            # Rejilla de 0.60 m para alinear baldosas
/Volumes/HumanDev/ANDA-ROS-AR/scripts/anda-v031 run --wait-calib      # Esperar calibración manual [C] o [T]
/Volumes/HumanDev/ANDA-ROS-AR/scripts/anda-v031 run --lock-heading    # Bloquear rumbo fijo de la pista
/Volumes/HumanDev/ANDA-ROS-AR/scripts/anda-v031 record --grid         # Grabar sesión real en /Volumes/HumanDev/ANDA-V031-Recordings

# 3. Reproducir y evaluar sesiones reales sin las gafas
/Volumes/HumanDev/ANDA-ROS-AR/scripts/anda-v031 replay /Volumes/HumanDev/ANDA-V030-Recordings/B03_Caminata_Abajo --show
/Volumes/HumanDev/ANDA-ROS-AR/scripts/anda-v031 benchmark /Volumes/HumanDev/ANDA-V030-Recordings

# 4. Ejecutar pruebas unitarias (V0.3.1 + V0.3.0 + V0.2)
/Volumes/HumanDev/ANDA-ROS-AR/scripts/anda-v031 test
```

> Nota: `scripts/anda-v030` y `GaitEngine` (con IA) se conservan intactos para comparar o ejecutar V0.3.0 en cualquier momento.

### Atajos en el Visor Mac (`ANDA V0.3.1 Spatial Dev Viewer`)

| Tecla | Acción |
| --- | --- |
| `C` | Calibrar plano del suelo de pie (`z_floor = z_cam - eye_height_m`) y alinear pista |
| `T` | Calibrar plano del suelo apoyando las gafas sobre el pavimento (`touch_offset_m = 0.03 m`) |
| `G` | Activar / desactivar rejilla métrica en el suelo (`0.60 m`) para validar alineación con baldosas |
| `L` | Alternar rumbo de pista entre `move_aligned` (sigue marcha real) y `locked` (fijo) |
| `+` / `-` | Ajustar altura ocular `±5 cm` (sube/baja `z_floor` en vivo) |
| `]` / `[` | Ajuste fino de altura ocular `±1 cm` |
| `W` | Guardar altura ocular y parámetros en `config/v030/viture_calibration.yaml` |
| `R` | Recentrar origen Carina 6DoF |
| `H` | Mostrar / ocultar HUD en las gafas |
| `V` | Iniciar / detener grabación en disco externo |
| `Q` / `ESC` | Salir limpiamente |

## 3. Benchmark sobre sesiones reales VITURE (`ANDA-V030-Recordings`)

Evaluación offline mediante `scripts/anda-v031 benchmark /Volumes/HumanDev/ANDA-V030-Recordings`:

| Sesión | Duración | Poses estables | Sync med | Recorrido | IDs únicos | Deriva mundial máx | Visibilidad gafas mirando abajo (≥15°) | Drops inesperados |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `B01_Cabeza_Estatica` | 24.98 s | 100.0% | 4.5 ms | 3.33 m | 27 | **0.000 mm** | 42.9% (giros cabeza ±179.8° y mirada arriba) | **0** |
| `B02_Caminata_Recta` | 24.98 s | 96.7% | 5.2 ms | 9.36 m | 100 | **0.000 mm** | 75.8% (89.8% en RGB; giros hasta 105.9°) | **0** |
| `B03_Caminata_Abajo` | 25.00 s | 94.4% | 3.4 ms | 8.03 m | 98 | **0.000 mm** | **100.0%** (100.0% en RGB, pitch +63.9°..+88.9°) | **0** |
| `live_hw_session_01` | 7.98 s | 91.9% | 5.4 ms | 0.00 m | 8 | **0.000 mm** | N/A (pitch -0.6°, mirando al frente) | **0** |

Todas las ausencias de líneas en gafas quedaron clasificadas determinísticamente como `TRACKING_LOST` (arranque inicial de Carina), `LOOKING_UP` (mirando al frente/arriba) o `LOOKING_AWAY` (exploración lateral de cabeza fuera del FOV OLED de `44.5°`).

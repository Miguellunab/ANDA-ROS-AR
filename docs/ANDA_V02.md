# ANDA V0.2 — Anclaje visual natural sobre el suelo (sin ArUco)

ANDA V0.2 es una versión experimental independiente que elimina la dependencia del marcador físico ArUco. Combina segmentación semántica en CPU (`SegFormer-B0 INT8` vía `anda_ar_perception`) a baja frecuencia (`~6 Hz`) con seguimiento visual geométrico sobre el plano del suelo (flujo óptico piramidal + homografía directa + keyframes ORB) y memoria espacial 2D a la frecuencia completa de la cámara (`30 FPS`).

## Arquitectura y pipeline matemático

```text
/camera/image_raw + /camera/camera_info  (v4l2_camera, 640x480 @ 30 FPS)
   ├──▶ anda_ar_perception   ──▶ /anda/semantic_mask (~6 Hz, SegFormer-B0 INT8)
   │                                    │
   └──▶ anda_v02 (AndaV02Node) ◀────────┘
         ├── FloorTracker (30 Hz): CLAHE + GFTT sobre suelo + Lucas-Kanade F/B
         │     + homografía directa suelo->cámara (RANSAC) + keyframes ORB
         ├── HomographyHistory: empareja cada máscara tardía con H(t_seg) exacta
         ├── FloorMemoryGrid (8.8 x 8.8 m, 4 cm/celda, ventana móvil):
         │     acumula suelo seguro, obstáculos/paredes/personas y zonas desconocidas
         ├── AdaptiveLinePlanner: líneas ancladas en suelo (solo recalcula en IA/movimiento)
         │     con longitud (0.25–0.80 m), grosor (3–5 cm) y cantidad adaptativos
         └── Render AR + recorte semántico sincronizado (warpeo de máscara a t_now)
               ├──▶ /anda/image_augmented (líneas + HUD + modo espejo opcional)
               ├──▶ /anda/debug_view      (mosaico 2x2 de depuración)
               ├──▶ /anda/v02_memory_map  (mapa superior de memoria espacial)
               ├──▶ /anda/v02_tracking_debug
               └──▶ /anda/v02_metrics     (JSON)
```

### Principios de diseño

1. **Calibración inicial sin marcador físico (`InitialCalibration`)**:
   - Estima la homografía inicial `H_g2n_0` entre el plano del suelo `Z = 0` y la cámara a partir de la altura aproximada (`camera_height_m`, por defecto `1.20 m`) y la inclinación hacia abajo (`camera_pitch_deg`, por defecto `30.0°`), ambas ajustables al inicio o en caliente.
2. **Seguimiento directo sin drift acumulado en reposo (`FloorTracker`)**:
   - Extrae esquinas GFTT exclusivamente dentro de la región de suelo confirmada y erosionada (`CLASS_FLOOR`), asignándoles coordenadas fijas `(X_g, Y_g)` en el plano del suelo.
   - En cada fotograma de cámara (`30 Hz`), sigue esos puntos con flujo óptico Lucas-Kanade forward-backward (`fb_err <= 1.5 px`), filtra puntos sobre paredes/muebles/personas usando la máscara semántica proyectada al frame actual y estima directamente `H_g2n: suelo -> cámara` con `RANSAC` y validación geométrica estricta (dispersión espacial, error de reproyección, continuidad temporal y rango de altura).
   - Al perder el seguimiento (`LOST`), oculta las líneas de inmediato y busca relocalizarse contra los **keyframes ORB** guardados para recuperar las mismas líneas y memoria espacial (`RELOCALIZED`). Si transcurre `reinit_timeout_s` (`1.2 s`) observando suelo estable sin relocalizar, reinicializa limpiamente una nueva sesión.
3. **Memoria espacial y sincronización máscara-homografía**:
   - `HomographyHistory` conserva las homografías recientes por sello temporal para alinear cada máscara tardía de SegFormer (`~120–200 ms` de latencia) con la pose geométrica exacta del fotograma que segmentó, evitando proyectar obstáculos o suelo desfasados.
   - `FloorMemoryGrid` mantiene puntajes temporales de suelo seguro (`CELL_SAFE_FLOOR`), bloqueado (`CELL_BLOCKED`) y desconocido (`CELL_UNKNOWN`), con desplazamiento automático de ventana al caminar.
4. **Doble protección contra obstáculos y dimensiones adaptativas**:
   - `AdaptiveLinePlanner` conserva las líneas ancladas existentes sin recalcular toda la geometría en cada fotograma, adaptando longitud (`0.25–0.80 m`), grosor (`3.0–5.0 cm`) y cantidad al espacio libre real del pasillo.
   - En el render final, la última máscara semántica se reproyecta al fotograma actual (`warp_mask_between_frames`) y recorta píxel a píxel cada polígono proyectado (`strict_mask_clip=true`), impidiendo dibujar sobre paredes, muebles, personas o zonas desconocidas.

## Comandos de uso

Desde `/home/miguel/Documentos/ANDA-ROS-AR`:

```bash
# 1. Compilar (si aún no está compilado o tras cambios)
./scripts/anda build

# 2. Iniciar ANDA V0.2 (cámara + SegFormer INT8 + anclaje visual + visor AR)
./scripts/anda v0.2

# Activar modo espejo visual:
./scripts/anda v0.2 --mirror

# Activar vista de depuración (abre mosaico 2x2 /anda/debug_view):
./scripts/anda v0.2 --debug

# Combinación espejo + depuración:
./scripts/anda v0.2 --mirror --debug

# Ajustar altura/inclinación estimadas de la cámara al iniciar (ejemplo):
./scripts/anda v0.2 camera_height_m:=1.35 camera_pitch_deg:=35.0
```

Comandos auxiliares en otra terminal mientras `v0.2` está activo:

```bash
# Monitor de telemetría en vivo
./scripts/anda v0.2-monitor

# Reiniciar memoria espacial, tracker y líneas
./scripts/anda v0.2-reset

# Ajustes en caliente sin reiniciar
./scripts/anda exec ros2 param set /anda_v02 mirror true
./scripts/anda exec ros2 param set /anda_v02 camera_height_m 1.35
./scripts/anda exec ros2 param set /anda_v02 camera_pitch_deg 35.0
./scripts/anda exec ros2 param set /anda_v02 longitud_m 0.80
./scripts/anda exec ros2 param set /anda_v02 grosor_cm 4.0
./scripts/anda exec ros2 param set /anda_v02 separacion_m 0.60
```

### Detención completa y liberación de la webcam

```bash
./scripts/anda stop
fuser -v /dev/video0
podman ps -a
```

`./scripts/anda stop` detiene y elimina el contenedor `anda-ros-ar` y verifica con `fuser` que `/dev/video0` haya quedado libre.

## Limitaciones experimentales conocidas

1. **Escala métrica aproximada (monocular sin marcador ni profundidad)**: sin ArUco ni sensor de profundidad/IMU, las dimensiones métricas (`80 cm`, `3–5 cm`, `55–64 cm`) dependen de `camera_height_m` y `camera_pitch_deg` iniciales. Si el usuario es significativamente más alto/bajo o inclina mucho más la cámara al inicializar, el tamaño aparente de las líneas variará proporcionalmente.
2. **Suposición de suelo plano (`Z = 0`)**: la homografía proyectiva asume un único plano de suelo horizontal. Escaleras, rampas o alfombras gruesas vistas en rasante pueden distorsionar el anclaje o la proyección.
3. **Dependencia de textura visual en el suelo**: en suelos completamente lisos, brillantes o con poca iluminación donde no puedan detectarse al menos `12–16` esquinas estables, el seguimiento pasará a estado `LOST` y ocultará las líneas hasta recuperar textura.
4. **Deriva progresiva en desplazamientos largos sin re-observación**: aunque el anclaje directo elimina la deriva cuando la cámara permanece sobre zonas ya observadas, al avanzar varios metros y reponer características sucesivas se acumula deriva gradual en la escala/pose métrica al no existir optimización global (bundle adjustment / SLAM completo).
5. **Latencia de SegFormer en CPU (`~6 Hz`) y paralaje de objetos altos**: entre inferencias de IA (`~150 ms`), el warpeo por homografía plana compensa exactamente el movimiento del suelo, pero los bordes superiores de objetos verticales cercanos (muebles, personas) presentan paralaje respecto al plano del suelo; `obstacle_dilate_px` mitiga este efecto a costa de un margen conservador alrededor de obstáculos.
6. **Validación en movimiento real pendiente en campo**: las pruebas unitarias sintéticas (secuencia calibrada en movimiento con error `< 3 px` y relocalización ORB), la integración ROS 2 headless (`48` frames procesados, `0.57 px` de error medio, cambio en caliente de espejo y reinicio por servicio) y el arranque con webcam física verificaron el pipeline completo; queda pendiente la calibración empírica de parámetros en caminatas reales en interiores/exteriores.

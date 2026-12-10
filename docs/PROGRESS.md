# Progreso de las fases 1A y 1B

Pruebas del 30 de noviembre de 2026 en Fedora Linux 44 KDE, x86_64.

## Fase 1A · Inspección y preparación

**Objetivo.** Crear un workspace Jazzy independiente y comprobar que el hardware y las dependencias son utilizables.

- Fedora tiene Python 3.14.8 y Podman rootless 5.8.9 con crun. El comando host `ros2` es un lanzador local y el contenedor `ros-jazzy` usa `osrf/ros:jazzy-desktop`. El experimento usa su propia imagen Noble con Python 3.12 y una base oficial de ROS Jazzy.
- La webcam Azurewave USB 2.0 HD UVC usa `uvcvideo`. `/dev/video0` captura imagen y `/dev/video1` expone metadatos. La sesión de Fedora ya contaba con ACL de lectura y escritura. La inspección inicial no detectó otra aplicación ocupando la cámara.
- Fedora capturó 90 imágenes MJPEG en aproximadamente 3 segundos con `ffmpeg`. YUYV también se probó directamente. En ambos formatos V4L2 negoció 30 FPS al solicitar 15 FPS a 640 × 480.
- `./scripts/anda inspect` confirmó 30 FPS a 640 × 480 en YUYV y MJPEG. En 1280 × 720 informó 10 FPS para YUYV y 30 FPS para MJPEG. También ofreció 160 × 120, 176 × 144, 320 × 240 y 352 × 288 a 30 FPS en ambos formatos.
- El acceso dentro de Podman funcionó con `--device` y `--security-opt label=disable` para ese contenedor. La imagen contiene `v4l2_camera` 0.7.3, `rqt_image_view` 1.3.0, `cv_bridge` 4.1.0, `v4l-utils` 1.26.1, OpenCV 4.6.0 y NumPy 1.26.4. Se verificaron las importaciones de `cv_bridge` y `cv2.aruco`, junto con la disponibilidad de `getPredefinedDictionary`.

**Archivos de preparación.** `Containerfile`, `.containerignore`, `.gitignore`, `scripts/anda` y documentación. Se inicializó Git en el nuevo directorio.

**Comandos de inspección.**

```bash
cat /etc/os-release
python3 --version
podman ps -a
ls -l /dev/v4l/by-id/
getfacl -p /dev/video0 /dev/video1
fuser -v /dev/video0 /dev/video1
ffmpeg -nostdin -f v4l2 -input_format mjpeg -video_size 640x480 -framerate 15 -i /dev/video0 -t 3 -f null -
./scripts/anda image
./scripts/anda inspect
```

## Fase 1B · Cámara física en ROS

**Objetivo.** Publicar vídeo y metadatos, visualizar la imagen en KDE y medir la entrega y el consumo.

- Se compiló `src/anda_ar_camera` con `colcon build --symlink-install --packages-select anda_ar_camera` dentro de Jazzy. El paquete contiene el launch y el diagnóstico `check_stream`. `bash -n scripts/anda` y la compilación de sintaxis Python también pasaron.
- La sesión ROS usó el dominio 43. `ros2 topic info -v` confirmó la publicación de ambos tópicos. `ros2 param get` confirmó profundidad 1 para imagen. El controlador emite avisos por controles UVC auxiliares y por el YAML de calibración que todavía falta.
- El visor rqt se abrió por XWayland, se suscribió a `/camera/image_raw` y mostró vídeo. Se comprobaron cambios entre muestras de la región de imagen de la ventana. Las pruebas de rendimiento no conservaron imágenes de la cámara.

| Medición en Fedora | Resultado |
| --- | --- |
| Captura nominal | 640 × 480, YUYV, 30 FPS |
| Sesión de 60 s con visor activo | 1.652 imágenes `rgb8` recibidas, 29,00 FPS entre la primera y la última |
| Correspondencia en esa sesión | 1.652/1.652 imágenes con `CameraInfo` de mismo sello, frame y resolución |
| Estabilidad | Sellos no nulos y estrictamente crecientes. Mayor intervalo de recepción 101,42 ms |
| Edad del sello al recibir la imagen | Mediana 5,24 ms, máximo 15,16 ms |
| Sesión de 20 s sin visor | 587 imágenes, 29,42 FPS, 587/587 pares, edad mediana 4,70 ms |
| CPU/RAM sin visor | Controlador 15,80 % y 71,54 MiB RSS |
| CPU/RAM con visor abierto | Controlador 18,60 % y 72,99 MiB RSS. Visor 3,70 % y 191,81 MiB RSS |

El FPS de recepción es el número de intervalos entre imágenes dividido por el tiempo transcurrido entre la primera y la última recepción, medido con `time.monotonic()`. Las 1.652 imágenes forman 1.651 intervalos. El resultado redondeado de 29,00 FPS implica un intervalo total de aproximadamente 56,93 s. La ventana de escucha de 60 s incluye el descubrimiento DDS y el tiempo anterior a la primera imagen y posterior a la última.

La edad del sello es la diferencia entre el reloj del suscriptor y el sello del controlador. No mide la latencia óptica completa. CPU por proceso calculada con la diferencia de tiempo de ejecución en `/proc/<pid>/stat` durante 10 s, como porcentaje de un núcleo. RSS al final de la ventana en `/proc/<pid>/status`. Las cifras son específicas de este PC.

```bash
./scripts/anda build
./scripts/anda camera --gui fps:=30
# Segunda terminal
./scripts/anda viewer
# Tercera terminal
./scripts/anda exec ros2 run anda_ar_camera check_stream --seconds 60
./scripts/anda exec ros2 param get /camera/v4l2_camera qos_overrides./camera/image_raw.publisher.depth
podman top anda-ros-ar pid pcpu rss args
podman stats --no-stream anda-ros-ar
```

**Siguiente paso.** Fase 1C con patrón impreso y dimensiones medidas en esta webcam. Se requiere calibrar el modo de captura que se usará en las pruebas métricas. El seguimiento y el anclaje quedan para las siguientes fases, con revisión de las recomendaciones de Antigravity antes de implementar la solución definitiva.

## Fase 1C · Preparación de calibración de webcam

**Objetivo.** Dejar instalado y verificado el flujo de calibración ROS 2 (`camera_calibration`) y la persistencia de `CameraInfo` en `calibration/webcam.yaml`.

- Se añadió `ros-jazzy-camera-calibration` (`5.0.13`) a `Containerfile` y `package.xml`, y se reconstruyó la imagen `localhost/anda-ros-ar:jazzy` y el paquete `anda_ar_camera`.
- Se registraron las dimensiones físicas medidas en `calibration/patterns.yaml` (ajedrez `9x6` esquinas internas de `0.025 m`, ArUco `DICT_4X4_50` ID `0` de `0.150 m`).
- `camera.launch.py` carga por defecto `file:///workspace/calibration/webcam.yaml`, y `scripts/anda` monta `calibration/` en modo lectura-escritura (`/workspace/calibration:rw`) e incorpora `./scripts/anda calibrate` con remapeo a `/camera/image_raw` y `/camera/v4l2_camera/set_camera_info`.
- Se verificó con la cámara física que `cameracalibrator` conecta con `/camera/v4l2_camera/set_camera_info` (`OK`) y se suscribe a `/camera/image_raw` con QoS `BEST_EFFORT` compatible con `v4l2_camera`.
- Se verificó el ciclo completo de persistencia usando un archivo temporal de prueba (`_verify_test.yaml`, eliminado tras la comprobación): llamada a `/camera/v4l2_camera/set_camera_info` (`success=True`), escritura en host (`miguel:miguel`), publicación inmediata con `calibrated_camera_info` > 0 y recarga automática tras reiniciar el contenedor.

**Siguiente paso.** Ejecutar `./scripts/anda camera --gui fps:=30` y `./scripts/anda calibrate` con el tablero físico impreso para generar `calibration/webcam.yaml` antes de pasar a la Fase 2.

- **Calibración completada:** se generó [calibration/webcam.yaml](../calibration/webcam.yaml) (`640 × 480`, `fx=649.48`, `fy=650.74`, `cx=319.67`, `cy=246.77`, `plumb_bob`) y se verificó su publicación continua a ~30 FPS.

## Fase 1D · Posicionamiento espacial mediante ArUco

**Objetivo.** Detectar en tiempo real el marcador `DICT_4X4_50` ID `0` (`0,150 m`), dibujar ejes 3D sobre la imagen y publicar posición, orientación y estado de validez en ROS 2.

- Se creó el paquete `src/anda_ar_pose` (`aruco_math.py`, `aruco_pose_node.py`, `pose_monitor.py`, `launch/aruco_pose.launch.py`) sin necesidad de reconstruir la imagen del contenedor.
- Se actualizaron `scripts/anda` (`build`, `viewer [topico]`, `pose`, `monitor`) y la documentación.
- Se ejecutaron 4 pruebas unitarias en `localhost/anda-ros-ar:jazzy` (`test_aruco_pose.py`: precisión sintética con distorsión real de `webcam.yaml`, pérdida de referencia/sin calibración, desambiguación IPPE y suavizado/reinicio 1-Euro SE(3)) — todas pasaron en `0.104 s`.
- Se realizó una prueba en vivo con la webcam física calibrada (`640 × 480`, ~30 FPS): `/anda/tracking_valid`, `/anda/tracking_metrics` (`~3.7 ms` de proceso por frame), `/anda/image_debug` (`640 × 480 rgb8`) y `./scripts/anda monitor` (~10 Hz) operaron correctamente sin alterar `calibration/webcam.yaml`.

**Siguiente paso.** Pruebas físicas con el marcador `DICT_4X4_50` ID `0` impreso (`150 × 150 mm`) para validar estabilidad de ejes y lectura métrica antes de pasar a la Fase 2 (anclaje de líneas).

### Resultados de pruebas físicas de Fase 1D

- `0,50 m` reales → `0,494 m` estimados.
- `1,00 m` real → `0,980 m` estimados.
- `1,50 m` reales → `1,500 m` estimados.
- `2,40 m` reales → `2,460 m` estimados.
- Pérdida y recuperación del marcador verificadas correctamente. A `2,40 m` se observó inestabilidad angular pese a mantener buena detección de contorno y esquinas (aceptable para esta etapa dado que VITURE incorporará seguimiento 6DoF multisensor).

## Fase 1E · Anclaje de líneas virtuales sobre imágenes reales

**Objetivo.** Proyectar y anclar las líneas verdes de ANDA sobre vídeo real usando el marcador ArUco como referencia espacial, manteniendo dimensiones y posición física, ocultándolas ante pérdida de seguimiento y ofreciendo modo espejo visual configurable.

- Se creó el paquete independiente `src/anda_ar_lines` (`corredor_plano.py`, `proyeccion_ar.py`, `ar_lines_node.py`, `launch/ar_lines.launch.py`, `launch/ar_pipeline.launch.py`) sin acoplamiento con `anda_ar_pose` para facilitar el reemplazo futuro por VITURE.
- Se conservaron por defecto los parámetros geométricos del simulador (`8` líneas, `3,20 m` de ancho, `0,64 m` de separación, `6,7 cm` de grosor, inicio a `0,56 m`, caducidad `350 ms`) y se habilitaron cambios en caliente vía `ros2 param set`.
- Se implementó recorte 3D por frustum de 5 planos (`Z >= z_near` y límites laterales dentro de la zona monótona de distorsión) + subdivisión de bordes, desaparición inmediata al perder seguimiento (`/anda/image_augmented` y `Marker.DELETE` en `/anda/lineas`) y modo espejo estrictamente visual (`mirror`).
- Se actualizó `scripts/anda` con `build` completo y los subcomandos `lines` y `ar`.

## Fase 2A · Percepción visual del entorno (segmentación semántica)

**Objetivo.** Implementar segmentación semántica local en tiempo real con la webcam en 5 clases (`Suelo` verde, `Pared` azul, `Mueble/Obstáculo` rojo, `Persona` amarillo, `Desconocido/baja confianza` gris) como módulo independiente y medir su consumo real.

- Se añadió `onnxruntime==1.32.0` y `python3-psutil` a `Containerfile` conservando `numpy 1.26.4` y `cv_bridge`.
- Se creó el descargador reproducible `scripts/download_model.py` + `models/manifest.json` (con verificación SHA-256) y se excluyeron los `.onnx` de Git y del contexto del contenedor.
- Se implementó `src/anda_ar_perception` (`taxonomy.py`, `segmenter.py`, `perception_node.py`, `perception_monitor.py`, `launch/perception.launch.py`) y los subcomandos `download-model`, `perception`, `perception-monitor` y `stop` en `scripts/anda`.
- Se ejecutaron 15 pruebas unitarias en el contenedor sin red (`4` en `anda_ar_perception`, `4` en `anda_ar_pose`, `7` en `anda_ar_lines`); todas pasaron.

| Prueba en Fedora (Ryzen 5 3500U, CPU) | Resultado observado |
| --- | --- |
| Offline `INT8` `320 × 256` (`intra_op=4`) | Mediana `102,7 ms` (`9,7 FPS` máx.), RSS aislada `127,1 MiB` |
| Offline `FP32` `320 × 256` (`intra_op=4`) | Mediana `71,2 ms` (`14,0 FPS` máx.), RSS aislada `169,4 MiB` |
| Offline `INT8` `256 × 256` (`intra_op=4`) | Mediana `68,9 ms` (`14,5 FPS` máx.) |
| Offline `INT8` `512 × 512` (`intra_op=4`) | Mediana `338,0 ms` (`3,0 FPS` máx.) |
| En vivo con webcam (`640 × 480`, `INT8` `320 × 256`, `target_fps=8.0`) | `6,48 FPS` promedio (`57` muestras en `10 s`), inferencia media `111,53 ms`, ciclo total `145,70 ms`, CPU nodo `376,4 %` (multihilo, ~`3,8` núcleos), RSS máx. nodo `335,04 MiB` (`podman stats`: `340 MB` totales con `v4l2_camera`) |
| Contratos verificados en vivo | `/anda/image_segmentation` (`640 × 480 rgb8`), `/anda/semantic_mask` (`640 × 480 mono8`, IDs `0..4`), `calibrated=true`, cambio en caliente `mirror=true/false`, `./scripts/anda stop` libera `/dev/video0` |

## Fase 2C · Reconstrucción métrica del suelo

**Objetivo.** Convertir las regiones clasificadas como suelo por SegFormer-B0 (INT8) en coordenadas físicas 3D sobre el plano del suelo usando la calibración de cámara y la pose 6DoF sincronizada temporalmente, publicando un mapa métrico local en vista superior y un `OccupancyGrid` que preserve su referencia espacial.

- Se creó el paquete independiente `src/anda_ar_floor` (`pose_sync.py`, `floor_geometry.py`, `floor_grid.py`, `map_renderer.py`, `floor_map_node.py`, `floor_monitor.py`, `launch/floor_map.launch.py`, `launch/floor_pipeline.launch.py`) sin dependencias de `anda_ar_pose` ni reconstrucción del `Containerfile`.
- Se actualizaron `scripts/anda` (`build`, `floor`, `floor-pipeline`, `floor-monitor`, `floor-reset`) y la documentación (`README.md`, `ARCHITECTURE.md`, `DECISIONS.md`).
- Se ejecutaron 21 pruebas unitarias en `localhost/anda-ros-ar:jazzy` (`6` nuevas en `test_floor_map.py`, más las `15` existentes de `anda_ar_pose`, `anda_ar_lines` y `anda_ar_perception`); todas pasaron en `1,76 s`.
  - Precisión rayo-plano con `calibration/webcam.yaml`: error `< 0,015 m` en puntos conocidos del suelo.
  - Invarianza espacial multivista: un rectángulo de suelo observado desde 3 poses móviles distintas coincidió en el mapa mundial con `IoU > 0,85` y error de centroide `< 0,05 m`.
  - Sincronización temporal: emparejamiento exacto con retraso de `133 ms`, rechazo de fotograma ArUco perdido y de máscaras obsoletas, e interpolación `SE(3)` para flujos asíncronos de alta frecuencia (tipo VITURE).
- Se ejecutó una prueba ROS 2 sintética de extremo a extremo con cámara en movimiento (30 Hz pose, 7 Hz máscara retrasada 4 frames, pérdida simulada de seguimiento y reinicio por servicio `/anda/reset_floor_map`):
  - Rejilla `120 × 120` (`0,05 m/celda`, `6,0 × 6,0 m`), `400` celdas de suelo (`1,00 m²` exactos para el parche `1,0 × 1,0 m`), `14.000` celdas desconocidas (`-1`), nube `/anda/floor_points` de `18.137` puntos, imagen `/anda/floor_map_image` (`600 × 728 rgb8`), rechazo correcto de máscaras sin pose sincronizada y reinicio a `0` celdas confirmadas tras llamar a `/anda/reset_floor_map`.
- Se ejecutó la prueba en vivo del pipeline completo (`camera` + `floor-pipeline`: `v4l2_camera` + `aruco_pose_node` + `perception_node` INT8 + `floor_map_node`) con la webcam física durante `14 s` (sin marcador ArUco físico en escena):
  - `perception_node`: `6,19 FPS`, inferencia `121,62 ms`, ciclo total `158,58 ms`, CPU `378,4 %`, RSS `332,7 MiB`.
  - `floor_map_node`: `~15 Hz` de render (`/anda/floor_map_image` `600 × 728 rgb8`, `/anda/floor_map` `120 × 120` en `marker_0`), CPU `42,1 %`, RSS `179,04 MiB`, `63/63` máscaras recibidas y rechazadas de forma segura (`no_pose_history`) manteniendo `unknown_ratio=1,0`.
  - Contenedor completo (`podman stats`): `382,31 %` CPU total y `458,6 MB` RAM (`7,48 %`), con detención limpia mediante `./scripts/anda stop` y liberación verificada de `/dev/video0`.

### Limitaciones conocidas de la Fase 2C

1. **Suposición de suelo plano (`Z = ground_plane_z`)**: cualquier superficie horizontal elevada (por ejemplo, una mesa o asiento) que SegFormer clasifique erróneamente como `floor` se proyectaría al plano `Z = 0` si no se filtra por contexto o profundidad 3D futura.
2. **Sin profundidad ni borrado dinámico de obstáculos**: los obstáculos, paredes y personas no se proyectan sobre el suelo ni limpian dinámicamente suelo previamente confirmado si un objeto entra posteriormente en escena; solo las zonas observadas como suelo pasan a `0` y el resto queda en `-1` (desconocido).
3. **Incertidumbre cerca del horizonte**: a ángulos rasantes (`< 6°`) un error pequeño de inclinación o segmentación amplifica mucho el error de distancia; por ello se aplica corte angular y `max_range_m = 3,5 m`.
4. **Dependencia temporal de ArUco**: mientras no se integre el 6DoF de VITURE, mover la cámara fuera del campo visual del marcador detiene nuevas actualizaciones del mapa (conservando las ya confirmadas en `marker_0`) y a `> 2 m` la varianza angular de ArUco introduce ruido métrico en bordes lejanos.
5. **Pendiente de prueba visual moviendo la webcam con el marcador ArUco físico impreso**: la invarianza multivista quedó verificada en pruebas unitarias y en el nodo ROS 2 sintético; falta validar visualmente con desplazamiento manual en entorno real usando `./scripts/anda viewer /anda/floor_map_image`.

## Fase 2D · Mapa dinámico de ocupación y obstáculos

**Objetivo.** Aprovechar la segmentación semántica, la pose 6DoF y la reconstrucción métrica del suelo para mantener un mapa dinámico de ocupación con suelo libre, contactos de obstáculos/paredes/personas, oclusiones y regiones desconocidas, sin asumir profundidad inexistente.

- Se creó el paquete independiente `src/anda_ar_occupancy` en la rama `phase-2d-occupancy` (`observations.py`, `occupancy_geometry.py`, `occupancy_grid.py`, `occupancy_renderer.py`, `occupancy_node.py`, `occupancy_monitor.py`, `launch/occupancy_map.launch.py`, `launch/occupancy_pipeline.launch.py`, `test/test_occupancy_map.py`) sin modificar `anda_ar_lines`, `anda_ar_floor`, `anda_ar_pose`, `anda_ar_perception`, `calibration/webcam.yaml` ni `Containerfile`.
- Se añadieron a `scripts/anda` la compilación de `anda_ar_occupancy` y los subcomandos `occupancy`, `occupancy-pipeline`, `occupancy-monitor` y `occupancy-reset`.
- Se ejecutaron **28 pruebas unitarias** en `localhost/anda-ros-ar:jazzy` sin red (`7` nuevas en `test_occupancy_map.py` + `21` existentes de `anda_ar_pose`, `anda_ar_lines`, `anda_ar_perception` y `anda_ar_floor`); todas pasaron en `6,18 s`:
  - Precisión métrica de contactos en suelo (`wall`, `obstacle`, `person`) `< 0,06 m` frente a la geometría real con banda `unknown` de borde, sin proyectar objetos colgados en pared ni objetos cortados por el borde inferior de imagen y con bloqueo ante alabeo excesivo de cámara.
  - Invalidación y recuperación dinámica al entrar/salir una persona: transición `0` → `100`/`50` al entrar, preservación de suelo lateral (`0`) y zona nunca vista (`-1`), y retorno a `0` al despejarse.
  - Desambiguación multivista: celdas ocluidas detrás de una silla desde una vista vuelven a `0` al observarse desde una vista lateral manteniendo el contacto `90`.
  - Inmunidad frente a ruido aislado de 1 fotograma, degradación controlada por `unknown` persistente hacia `50` y caducidad TTL de personas hacia `50`/`-1` (nunca `0` automático).
  - Contrato de valores `OccupancyGrid` (`{-1, 0, 50, 90, 95, 100}`), gancho futuro de profundidad (`depth_occupied_xyz` / `depth_free_xyz`) y renderizado `rgb8`.
- Se ejecutó una prueba de integración sintética ROS 2 de extremo a extremo con `OccupancyMapNode` y cámara calibrada en movimiento (pose a 30 Hz, máscara retrasada ~100 ms a ~7 Hz):
  - Etapa suelo despejado: `1.410` celdas libres (`3,525 m²`) y `12.990` desconocidas (`-1`).
  - Etapa con persona, silla y pared: `859` libres (`0`), `506` ocluidas (`50`), `15` obstáculo (`90`), `20` pared (`95`), `11` persona (`100`), `floor_invalidated_total = 552`, `/anda/obstacle_points` con hasta `216` puntos y `/anda/occupancy_map_image` `600 × 766 rgb8`.
  - Etapa retirada de persona: recuperación dinámica (`floor_recovered_total = 207`, `0` celdas de persona).
  - Etapa pérdida de seguimiento: `masks_rejected_sync = 3` preservando el mapa acumulado (`1.039` celdas libres).
  - Reinicio por `/anda/reset_occupancy_map`: `unknown_ratio = 1,0` (`100 %` en `-1`).
- Se ejecutó una prueba en vivo del pipeline completo (`camera` + `occupancy-pipeline`: `v4l2_camera` + `aruco_pose` + `perception_node` INT8 + `occupancy_map_node`) con la webcam física (sin marcador ArUco impreso en escena):
  - Publicación verificada de `/anda/occupancy_map_image` (`600 × 766 rgb8`), `/anda/occupancy_map` (`120 × 120` en `marker_0`) y `/anda/occupancy_metrics` (~15 Hz, `91` muestras en `6 s`).
  - Rechazo seguro de `27/27` máscaras sin pose (`no_pose_history`, `unknown_ratio = 1,0`), `occupancy_map_node` RSS `180,98 MiB`, contenedor completo (`podman stats`) `396,24 %` CPU y `572,8 MB` RAM (`9,35 %`).
  - Detención completa verificada con `./scripts/anda stop` y liberación comprobada de `/dev/video0`.

### Limitaciones conocidas de la Fase 2D

1. **Sin profundidad detrás del punto de contacto**: sin sensor RGB-D o estéreo no puede determinarse el espesor métrico de una silla, mesa o persona; solo se registra su frontera visible de contacto con el suelo (`90/95/100`) y las celdas previamente conocidas que quedan ocultas pasan a `50` (ocluido/incierto).
2. **Objetos elevados o voladizos sobre suelo**: una mesa alta, brazo extendido o saliente cuyo borde en imagen proyecta sobre `floor` puede producir puntos de contacto desplazados hacia detrás al intersectar `Z = 0`.
3. **Incertidumbre cuadrática cerca del horizonte**: por encima de ~`2,5–3,0 m` o ángulos rasantes (`< 8°`), pequeños errores de inclinación o de contorno de SegFormer amplifican el error de posición del contacto; por ello se limita `contact_max_range_m = 3,0 m`.
4. **Dependencia temporal de ArUco**: mientras no se sustituya por el seguimiento 6DoF de VITURE Luma Ultra, perder el marcador congela nuevas proyecciones (conservando el mapa acumulado y su caducidad temporal) y la varianza angular a `> 2 m` añade ruido en los bordes lejanos.
5. **Validación física pendiente con escena dinámica real**: el comportamiento dinámico de invalidación y recuperación quedó verificado en pruebas unitarias y en el nodo ROS 2 sintético calibrado; queda pendiente probarlo visualmente con marcador ArUco físico impreso, silla y persona real desplazándose frente a la webcam.

## ANDA V0.1 · Integración completa (Fases 2D + 2E)

**Objetivo.** Integrar el mapa dinámico de ocupación (`phase-2d-occupancy`) con el planificador de líneas ancladas (`phase-2e-algorithm`) para generar líneas verdes transversales sobre el suelo real evitando paredes, muebles, personas, zonas ocluidas y desconocidas, con comando único de inicio, modo espejo y vistas de depuración.

- Se fusionó `phase-2e-algorithm` (`f62fc40`) sobre `phase-2d-occupancy` (`1e0a011`) en la rama `anda-v0.1` y se creó el paquete `src/anda_ar_system` (`environment_adapter.py`, `v01_renderer.py`, `v01_node.py`, `v01_monitor.py`, `launch/anda_v01.launch.py`, `launch/anda_v01_node.launch.py`, `test/test_v01_integration.py`), conservando intactos todos los paquetes previos.
- Se actualizó `scripts/anda` con `build` de los 8 paquetes y los subcomandos `v0.1 [--mirror] [--debug] [--no-gui]`, `v0.1-node`, `v0.1-monitor` y `v0.1-reset`.
- **Compilación y pruebas unitarias (`localhost/anda-ros-ar:jazzy`, sin red):** `colcon build` completó los 8 paquetes en `9,28 s`; **45/45** pruebas `pytest` de los 7 paquetes (`anda_ar_pose`, `anda_ar_lines`, `anda_ar_perception`, `anda_ar_floor`, `anda_ar_occupancy`, `anda_ar_algorithm`, `anda_ar_system`) pasaron en `2,56 s`.
- **Prueba sintética ROS 2 de extremo a extremo (`OccupancyMapNode` + `AndaV01Node` con calibración real):**
  - Suelo despejado con pared lateral y obstáculo: `status=active`, `3` líneas planificadas/visibles (`15.150` píxeles verdes), todas estrictamente sobre celdas `0`.
  - Entrada dinámica de persona en el corredor: `16` celdas de persona (`100`) y `332` ocluidas (`50`), manteniendo todas las líneas fuera de celdas no libres.
  - Pérdida de seguimiento (`tracking_valid=false`): paso inmediato a `no_tracking`, `0` líneas visibles y `0` marcadores en `/anda/lineas`.
  - Reinicio por `/anda/reset_occupancy_map` y `/anda/reset_v01`: retorno a `0` líneas planificadas.
- **Prueba en vivo del sistema completo con webcam física (`./scripts/anda v0.1 --no-gui`):**
  - Arranque verificado de los 5 nodos (`v4l2_camera_node`, `aruco_pose`, `perception_node` INT8 `320×256` `3` hilos, `occupancy_map_node`, `anda_v01_node`) y publicación de los 18 tópicos esperados (`/anda/image_augmented`, `/anda/v01_metrics`, `/anda/occupancy_map`, `/anda/lineas`, `/anda/debug_view`, etc.).
  - Consumo total del contenedor (`podman stats --no-stream`): `425,04 %` CPU y `596,2 MB` RAM (`9,73 %`).
  - Detención limpia con `./scripts/anda stop` y liberación confirmada de `/dev/video0` (`fuser -v /dev/video0`).

Consulta [ANDA_V01.md](ANDA_V01.md) para los comandos de ejecución y las limitaciones conocidas de esta versión experimental.

## ANDA V0.2.3 · Anclaje geométrico, trayecto conectado y estabilidad visual

**Objetivo.** Sustituir las franjas inestables de V0.2.2 por un trayecto virtual conectado (`GroundTrajectory`), reforzar el seguimiento visual LK/ORB en `SE(3)`, añadir vetos semánticos frente a agua/superficies elevadas y validar cuantitativa y visualmente con vídeo real V0.2.2 vs V0.2.3.

- **Mejora matemática y geométrica (`anda_ar_v02`):** estimación automática de `pitch`, seguimiento LK `4x3` con rescate ORB inmediato, cálculo seguro de frustum ante distorsión, memoria de corredor ampliada (`200x200`, `6.0 m`), planificación por programación dinámica con fase longitudinal fija, histéresis de giro y recorte anti-astillas.
- **Percepción segura y multimodelo (`anda_ar_perception`):** vetos de agua/barro/superficies elevadas/oscuridad en `probs_to_mask` y selección experimental de `segformer_b0_int8_safety.yaml` (`floor_confidence_threshold=0.58`) frente a `seaformer_384` y `topformer_fp32`.
- **Validación en 10 escenas reales:** mejora de visibilidad útil en `riverside-path` (`81.08 % -> 90.27 %`), `citec-lobby` (`27.33 % -> 49.37 %`), `zurich-alley` (`39.85 % -> 60.98 %`), `metro-light` (`14.96 % -> 33.33 %`) y `tum-people` (`51.85 % -> 66.92 %`), con `0.0 %` de líneas falsas en `water-only` y `rock-face` y `0.054 m` de deriva P95 en `tum-moving-floor`.

Consulta [ANDA_V02_3.md](ANDA_V02_3.md) y [research/v023/REPORT.md](../research/v023/REPORT.md) para tablas completas, comandos y limitaciones conocidas.

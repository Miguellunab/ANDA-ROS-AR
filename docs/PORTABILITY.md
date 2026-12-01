# Versiones y decisiones de portabilidad

| Referencia | Commit de partida | Contenido |
| --- | --- | --- |
| `main` | `9cabe77` | Base histórica de reconstrucción del suelo |
| `phase-2d-occupancy` | `1e0a011` | Mapa de ocupación |
| `phase-2e-algorithm` | `f62fc40` | Portabilidad matemática del planificador de líneas |
| `research-markerless-tracking` | `54676f5` | Investigación de seguimiento natural |
| `anda-v0.1`, etiqueta `v0.1` | `89a7a5f` | Sistema integrado con ArUco |
| `anda-v0.2`, etiqueta `v0.2` | `a7f8fdf` | Referencia funcional sin marcador |
| `raspberry-pi-portability` | `b450ee2` | Instalación, cámaras, perfiles y telemetría para V0.2 |
| `development/v0.2.1` | `f044782` | Optimización de percepción, seguimiento y render |
| `development/v0.2.2` | `260d776` | Integración de ambas ramas |

Las etiquetas anotadas identifican las referencias históricas. La rama de portabilidad se publica en paralelo al trabajo de V0.2.1 en `development/v0.2.1` y se desarrolla en su propio worktree. [Guía de instalación y primera prueba](RASPBERRY_PI.md)

## Decisiones técnicas

- Ambos sistemas usan el mismo `Containerfile`, con resolución de arquitectura nativa por Podman. Debian 13 aporta el kernel, UVC y Podman. Ubuntu Noble dentro del contenedor aporta las versiones binarias de ROS 2 Jazzy. Se fijan el digest de la imagen base, las ruedas de Python y la revisión y los hashes de los modelos. Las revisiones de los paquetes APT siguen los repositorios de Jazzy y Noble.
- OpenCV 4.6 y NumPy 1.26.4 proceden de Noble para que coincidan con la ABI de `cv_bridge`. ONNX Runtime 1.32.0 usa las ruedas de CPython 3.12 para Linux x86-64 y AArch64 y el proveedor de CPU que usa V0.2.
- Los parámetros adicionales de V0.2 se declaran en el launch y se reenvían a los launch existentes. En V0.2.2, `pc` usa los parámetros de inferencia de V0.2.1, `pi4` ajusta captura, inferencia y depuración, y `quality` aumenta la resolución de entrada a la red. [Parámetros de arranque](RASPBERRY_PI.md#5-ejecutar-y-medir-anda)
- Los comandos con cámara montan `/workspace` en solo lectura. Para calibrar se monta con escritura solo el directorio local seleccionado. El contenedor de V0.2 lee el mismo directorio en solo lectura. La cámara histórica sigue disponible con el flujo original y su archivo queda protegido por el montaje.
- La telemetría usa las marcas temporales existentes de ROS, estadísticas del contenedor y sensores térmicos del host. La medición de imágenes añade un suscriptor y puede afectar a la carga observada.

## Comportamiento de V0.2.2

- El visor de diagnóstico solicita la imagen de segmentación coloreada bajo demanda. La máscara semántica se sigue recibiendo para el seguimiento y el recorte.
- Las líneas requieren una máscara sincronizada válida para el tamaño del fotograma. Su vigencia se comprueba por edad desde la recepción y desde la captura cuando hay marcas comparables. La telemetría recoge la edad de la máscara sincronizada evaluada para el render.
- El reinicio invalida el trabajo de percepción que empezó antes de borrar la memoria. Se conserva la calibración de cámara.

## Verificación de V0.2.2

En Fedora x86-64 con Podman y ROS 2 Jazzy se compilaron los nueve paquetes, pasaron 55 pruebas y `verify` ejecutó la inferencia INT8 de los tres perfiles. Con la webcam UVC del portátil se comprobaron la carga de una calibración local, los flujos de cámara y vídeo aumentado, el servicio de reinicio y la liberación del dispositivo con `stop`. La segmentación coloreada pasó de cero suscripciones sin diagnóstico a una con el visor de depuración de `quality`.

El perfil `pi4` solicitó 15 FPS de captura, pero la webcam y el controlador V4L2 instalados mantuvieron 30 FPS. La inferencia arrancó con el objetivo de 3 Hz. Quedan pendientes la validación de V0.2.2 en la Raspberry Pi 4 física (incluidas la cadencia efectiva de captura, la temperatura y la calibración con su webcam) y la comparación visual entre `pc` y `quality` con recorridos reales.

## Verificación de la rama de portabilidad (`b450ee2`)

### Fedora AMD64

- Podman 5.8.9 y crun 1.28. Construcción de la imagen oficial fijada y de los nueve paquetes del workspace con Colcon. Las 49 pruebas de `src/` pasaron y `./scripts/anda verify` ejecutó el INT8 con ambos tamaños.
- Con la webcam USB integrada se comprobó la selección por ruta `by-id`, la persistencia mediante `SetCameraInfo` sobre una copia de su calibración, la recarga al iniciar V0.2 y el arranque del visor XWayland. La calibración versionada del portátil mantuvo su SHA-256.
- En una ejecución con el perfil `pi4` sobre el portátil se recibieron imágenes de cámara y aumentadas, y se midieron latencias, CPU, RAM y zonas térmicas. `stop` liberó la webcam. Durante una detención, el hilo de percepción registró un intento de publicar al cerrarse el contexto ROS y el nodo terminó con éxito.
- Descarga desde cero y verificación SHA-256 para INT8 y FP32.

### ARM64 y Debian 13

- En una imagen Debian 13 ARM64 emulada APT resolvió los paquetes del sistema indicados en la guía. Versiones candidatas comprobadas: Podman 5.4.2, crun 1.21 y v4l-utils 1.30.1.
- Con QEMU en modo Cortex-A72 se construyó el `Containerfile` para `linux/arm64` y se compilaron los nueve paquetes con Colcon. La imagen ejecutó Python 3.12.3, OpenCV 4.6.0, NumPy 1.26.4, `cv_bridge` e inferencia INT8 con ONNX Runtime 1.32.0 para ambos perfiles. Las 49 pruebas de `src/` también pasaron bajo emulación.

### Validación en la Raspberry Pi física

Queda por comprobar con la webcam elegida el acceso V4L2 bajo Podman rootless en Debian 13, la adquisición del tablero, la carga de calibración tras reiniciar y la respuesta visual del seguimiento. Las métricas de FPS, latencia, uso de recursos y temperatura de la Pi se obtienen en ese equipo siguiendo la guía.

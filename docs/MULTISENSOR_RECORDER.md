# Grabador multisensorial de ANDA

Desde el worktree de investigación, con HumanDev montado y la VITURE Luma Ultra libre:

```bash
cd /Volumes/HumanDev/anda-sensor-recorder
./scripts/anda-recorder record --duration 25 --name B01_Cabeza_Estatica
./scripts/anda-recorder inspect B01_Cabeza_Estatica
```

Añade `--viewer` para ver RGB e izquierda/derecha del primer par en la pantalla del Mac durante la captura. Cerrar el visor deja correr la sesión. En la primera ejecución, concede el permiso de cámara si macOS lo solicita. Ctrl-C cierra la sesión y vacía la cola de escritura. Usa un nombre nuevo por captura.

El comando compila al primer uso o tras cambiar el código o la ruta del SDK. `./scripts/anda-recorder build` permite preparar la aplicación sin abrir las gafas. Utiliza el SDK existente de `/Volumes/HumanDev/ANDA ROS 2` o indica `VITURE_SDK_DIR`. El grabador necesita macOS arm64, las herramientas de línea de comando de Xcode y Python 3.9 o superior. Graba directamente desde VITURE, sin iniciar ROS 2 ni ANDA, cargar modelos o generar líneas. El perfil ECO aplica brillo 1, duty cycle bajo, volumen 0 y film 0, con exposición automática y sin cambiar el modo de pantalla. El visor está desactivado por defecto y se actualiza hasta 8 veces por segundo.

La [aplicación ChArUco](CALIBRACION_CAMARAS.md) utiliza el mismo grabador con un modo de lectura simultánea de SQLite. Ese modo confirma lotes cada 40 ms y conserva el formato original de los registros. La aplicación puede abrir RGB o el par L0/R0 por separado. Comparte el bloqueo de acceso a las gafas y compila en un directorio propio dentro de `recorder-runtime/`.

## Comprobación y reproducción

```bash
./scripts/anda-recorder inspect B01_Cabeza_Estatica --json
./scripts/anda-recorder inspect B01_Cabeza_Estatica --deep --strict
./scripts/anda-recorder replay B01_Cabeza_Estatica --stream imu --limit 10
./scripts/anda-recorder replay B01_Cabeza_Estatica --export /Volumes/HumanDev/ANDA/EXPORT-B01
./scripts/anda-recorder inspect /Volumes/HumanDev/ANDA-V030-Recordings/B02_Caminata_Recta
```

`inspect` comprueba el cierre de la sesión, la presencia de flujos principales, el tamaño de los registros y la coherencia de los contadores. `--deep` añade la verificación de integridad de SQLite. El comando devuelve 1 ante un error estructural o si faltan sensores principales. Una sesión válida puede tener avisos por descartes, interrupción, huecos, ajustes rechazados o estados de seguimiento. `--strict` también devuelve 1 con avisos.

Para cada flujo se informa cuántos eventos se recibieron, guardaron, rechazaron por datos inválidos o descartaron por la cola. En estéreo también se cuentan pares completos y planos individuales. En los dos flujos de pose consultada se distinguen SDK OK, estables y errores. RGB detecta saltos y reinicios de su secuencia de origen entre callbacks, incluso cuando el grabador descarta el JPEG. Los demás callbacks carecen de un contador de hardware expuesto. Sus tasas y máximos intervalos temporales ayudan a detectar interrupciones, pero un hueco no permite deducir con certeza cuántas muestras perdió el dispositivo. Un intervalo de llegada superior a 250 ms en un flujo principal se señala como aviso.

`replay` emite JSONL ordenado por tiempo de llegada al host y `--realtime` respeta esos intervalos. `--stream` se puede repetir para elegir flujos. `--export` crea una carpeta con `events.jsonl`, los JPEG originales y cada plano grayscale como PGM binario con sus bytes originales. La exportación añade un encabezado PGM, sin rectificar, filtrar ni recodificar píxeles. `inspect` y `replay` también leen las sesiones V0.3.0. En ellas `imu_in_pose` cuenta adjuntos de IMU y puede incluir muestras repetidas. El comando `anda-v030` conserva su formato y comportamiento.

## Formato de sesión

Cada captura queda en `/Volumes/HumanDev/ANDA-Dataset/<nombre>/session.sqlite3`. SQLite tiene el esquema `anda-multisensor`, versión 1 en `PRAGMA user_version`. `metadata` identifica el SDK, el commit, el perfil, los resultados de configuración y el horizonte de predicción. `counts` contiene los contadores finales. El escritor asíncrono usa transacciones de hasta aproximadamente un segundo y límites separados por tipo de evento. Cada flujo de cámara puede tener en vuelo hasta 32 MiB y 64 eventos. La telemetría tiene su propio límite de 1 MiB y 8192 eventos. Si la cola alcanza un límite se cuenta el descarte sin esperar a que el disco se libere. Una terminación abrupta deja la sesión marcada como abierta, con las transacciones que hayan llegado a confirmar.

| ID | Flujo | Contenido |
| --- | --- | --- |
| 1 | `rgb` | JPEG/MJPEG original del SDK, dimensiones, secuencia de origen y marca de tiempo entera en ns |
| 2 | `stereo` | Un registro por callback. Planos GRAY8 contiguos de `width × height` bytes en orden L0, R0, L1, R1. Los bits 0–3 de `mask` indican presencia y se omiten los planos ausentes |
| 3 | `imu` | Un registro por callback con seis float32 little-endian `[ax,ay,az,gx,gy,gz]` en las unidades y ejes entregados por el SDK |
| 4 | `pose_vio` | Siete float32 little-endian del callback Carina `[px,py,pz,qw,qx,qy,qz]` y su tiempo SDK. El callback no informa estado ni un horizonte explícito |
| 5 | `pose_current` | Consulta OpenGL con horizonte 0, resultado, estado SDK y siete float32 si la consulta fue exitosa |
| 6 | `pose_predicted` | Consulta OpenGL con el horizonte registrado en `prediction_ms`. Por defecto usa los 12 ms de render de V0.3.0 |
| 7 | `vsync` | Notificaciones VSync del SDK con su tiempo original, cuando llegan |
| 8 | `device_state` | Pares `state_id` y `state_value` del callback de cambios del dispositivo, cuando llegan |

Ambas consultas OpenGL preservan `[px,py,pz,qw,qx,qy,qz]` en el sistema del SDK, con X a la derecha, Y arriba y Z hacia atrás. Se consultan por separado, a un objetivo de 60 Hz por flujo. `status=0` significa estable y `status=1` inestable según el SDK. En una fila de consulta fallida se guarda el retorno en `result`, sin fabricar una pose. El estado de una consulta no se copia al callback VIO.

`events.host_ns` usa el reloj monotónico `CLOCK_UPTIME_RAW` del Mac al entrar al callback o antes de llamar al SDK. `query_end_ns` acota cuándo regresó una consulta de pose. El SDK no devuelve un timestamp de origen para las consultas, y el horizonte no prueba la hora física del estado predictivo. `sdk_time` guarda el double original de Carina, documentado en segundos para IMU, pose de callback y VSync. La unidad del timestamp estéreo no está especificada en el encabezado público. El único tiempo estéreo pertenece al callback completo, sin relación documentada con las exposiciones de los dos pares. El SDK tampoco documenta una relación de reloj entre el proveedor RGB y Carina. El tiempo de llegada al host permite compararlos con latencia de transferencia y despacho desconocida. Los anclajes UTC de inicio y fin incluyen lecturas monotónicas a ambos lados y sirven para ubicar la sesión, no para sincronizar exposiciones.

`--calibration /ruta/medida.yaml` adjunta un archivo medido tal cual como `calibration.source`, con su nombre de origen en el manifiesto. El SDK 2.4.3 no ofrece una exportación pública de intrínsecos, distorsión, extrínsecos o calibración IMU de Carina. Si escribe datos propios durante la inicialización quedan en el `sdk-cache/` privado de esa sesión. Son opacos y pueden estar ligados al dispositivo. Las calibraciones desconocidas quedan ausentes. Las estimaciones nominales del archivo de configuración de V0.3.0 no se aplican a las capturas.

## Prueba offline

```bash
python3 -B native/anda_sensor_recorder/tests/test_recording.py
```

La prueba usa el escritor y el lector reales en archivos temporales de HumanDev. Comprueba bytes de salida, detección de una sesión sin cierre, descartes, pares parciales y una carga sintética de cámaras e IMU. Para la validación física, ejecuta una captura de 25 segundos cuando Antigravity termine de usar las gafas y verifica los conteos en el informe antes de la primera serie de benchmarks.

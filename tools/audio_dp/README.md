# ANDA Lite con audio DisplayPort en UNO Q

El modo C conserva 1920 × 1080, 60 Hz, 148,5 MHz y los totales de línea y cuadro. Sustituye los intervalos horizontales 232/16/32 del EDID de estas Luma Ultra por 88/44/148 píxeles y usa las banderas del modo personalizado de modetest (0). El intervalo vertical sigue en 4/5/36. Cambiar únicamente la resolución no selecciona esta temporización.

## Uso en la placa

Desde esta carpeta ejecuta una vez `bash compilar.sh`. Requiere el Debian de la prueba con gcc, cabeceras UAPI DRM, libdrm.so.2, Python 3, amixer, aplay y modetest. La prueba visual usa Pillow. La reproducción de archivos requiere ffmpeg.

- `./lite.sh 60 100` ejecuta la versión de ~/ANDA-LAB con su configuración de Lite y un metrónomo de 100 pulsos/min durante 60 segundos. No sube ni graba sensores. Los registros de ejecución quedan en una carpeta temporal anunciada al inicio.
- `python3 barras.py C 90 88,44` dibuja barras y reloj con tono de 660 Hz. Añade `--mute` para una prueba de imagen.
- `python3 anda_audio.py metro --bpm 95 --seconds 60 --level 0.035` genera pulsos directamente en la ruta ALSA. Úsalo con un proceso de imagen que ya tenga activo el modo C.
- `python3 anda_audio.py archivo --file "$HOME/ANDA/Canciones/jazz/4/4 JAZZ 100.mp3" --seconds 60 --level 0.10` repite una pista local. El nivel es ganancia digital lineal.

El reproductor abre exclusivamente hw:ArduinoImolaHPH,0 con dos canales S16_LE a 48 kHz. Si la ruta de MultiMedia1 no es exclusivamente SEC_MI2S_RX o falta el EDID VITURE, cancela la reproducción. No cambia el mezclador. Controla el volumen físico en las gafas.

## Aislamiento

El lanzador utiliza el binario instalado, sin editarlo. Solo el proceso nativo carga cta.so. Antes de lanzar el motor se restaura el entorno de carga. La biblioteca filtra DRM_IOCTL_MODE_SETCRTC y solo adapta el modo original conocido si detecta VITURE en card0-DP-1. El lanzador comprueba la temporización efectiva antes de iniciar el audio. Esta técnica depende de libdrm y del backend KMS actual. En una versión que use la API atómica se debe añadir el modo a la lista de KMS o definirlo en el EDID de ANDA OS y repetir las pruebas.

Para salir usa Ctrl+C. Al liberarse KMS vuelve la consola. Comprueba `modetest -M msm -p | head -5`. El arranque habitual de ANDA no carga la biblioteca. Para retirar el prototipo basta con apartar esta carpeta independiente después de cerrar la sesión.

## Preparación desde el Mac

Ejecuta `tools/audio_dp/enviar.sh ram` para una copia efímera o `tools/audio_dp/enviar.sh guardar` para crear ~/anda-audio-dp en la placa. La segunda opción se detiene si ya existe la carpeta. El script imprime la ruta, compila localmente en ARM64 y comprueba el generador. Para una sesión en batería desde el Mac usa `ssh -t anda-unoq '~/anda-audio-dp/iniciar.sh 300 100'` y mantén la conexión abierta.

El arranque del DSP y la estabilidad del enlace son dos fallos independientes. Antes de iniciar comprueba `cat /proc/asound/cards`. Si falta ArduinoImolaHPH y la placa está libre, ejecuta `ssh -t anda-unoq 'sudo systemctl restart unoq-adsp-audio.service'` e introduce la contraseña en Terminal. Comprueba que `ls /sys/bus/aprbus/devices` muestra cuatro servicios y que el mezclador está enrutado. La unidad existente detiene y vuelve a iniciar el ADSP. No hacerlo durante sesiones activas.

El archivo arranque.conf propone un único reintento para el servicio al fallar al arrancar. Queda fuera del despliegue. No se probó un arranque con este cambio. Para ANDA OS conviene validar primero que la tarjeta no haya aparecido tarde y probar arranques en frío, con y sin gafas.

## Alcance de la medida

El proceso de Lite se lanza con --no-record. Conserva su telemetría de funcionamiento en tmpfs, incluidos los registros del motor y las líneas de la aplicación. No lanza lab_record ni usa el flujo de subida. El reloj de audio se calcula en muestras, sin sincronizarlo con pasos detectados. Al salir, la consola recupera la temporización del EDID y ya no se garantiza estabilidad de audio fuera de la sesión.

Los diagnósticos del sistema por sí solos no detectan un apagón interno de las gafas. Registrar siempre lo que observa quien las lleva junto a los tiempos de ALSA y la temporización DRM efectiva.

El acceso iniciar.sh usa 300 segundos y 100 pulsos/min por defecto. Si falta la tarjeta y el servicio de audio está en estado failed, pide sudo para repetir el arranque de ese servicio. La reactivación manual funcionó después del cambio a batería. Esta rama automática del lanzador queda pendiente de un arranque fallido futuro. Si la tarjeta ya existe, no solicita privilegios.

## Validación del 15 de diciembre

En el UNO Q con 7.2.11-arduino1+ y ANDA LAB d2ee535 se confirmaron 90 segundos de barras y tono y, por separado, 300 segundos de Lite en batería sin grabador a 100 pulsos/min. El usuario confirmó imagen estable y sonido continuo durante los cinco minutos. La mediana del render fue de 59,84 fps. Hubo cuatro pérdidas de seguimiento en la aplicación. No se han verificado 15 minutos continuos. La variante modifica conjuntamente los intervalos horizontales y las banderas de sincronización. Queda por aislar su contribución individual y comprobar el comportamiento con otros modelos de gafas.

Para ANDA OS, registrar el modo como alternativa limitada al EDID comprobado y verificar la temporización efectiva tras cada apertura de KMS. Mantener separada la recuperación de APR al arrancar. No hace falta escribir registros I2C, instalar un kernel ni cambiar el firmware para usar el prototipo.

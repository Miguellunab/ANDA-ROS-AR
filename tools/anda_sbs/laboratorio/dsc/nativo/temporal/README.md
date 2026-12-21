# Prueba temporal con el controlador original

El módulo auxiliar se compila en el UNO Q con el mismo árbol de cabeceras y la misma revisión de msm que compilar.sh. MSM es el directorio que contiene msm_drv.h y generated/dsi.xml.h después de ejecutar Kbuild. Desde nativo/ se usa `make -C "$KDIR" M="$PWD/temporal" MSM="$MSM" modules`. Es específico de Imola y Linux 7.2.11-arduino1+ f56a3e0c99c6. Depende de la estructura privada de msm. No distribuir ni instalar en el arranque.

El auxiliar aplica el registro en caliente con la pantalla activa. El parche completo lo haría al encender DSI. Son experimentos distintos. Al mantener msm y anx7625 vinculados evitamos desmontar el dispositivo de pantalla y el controlador USB-C. La inserción de un módulo externo marca el kernel con la bandera O hasta reiniciar.

La petición 0 lee el estado inicial. Las peticiones de prueba comprueban el dispositivo, modo DRM y registros de transporte. Sólo se escribe en VIDEO_COMPRESSION_MODE_CTRL con desplazamiento 0x29c desde la base de control DSI 6G, que ya incorpora el ajuste de cuatro bytes. La descarga y un temporizador de cinco segundos intentan recuperar 0x00000b00. El temporizador no recupera el puente ni cambia Carina. El acceso en caliente comparte el dispositivo con msm. Los bloqueos DRM no excluyen todas las carreras con errores, desconexiones o cambios de energía. Mantener alimentación y cable estables. No usar las gafas puestas.

## Evidencia del UNO Q

| Compresión | Paquetes/línea | Valor leído | Variación de interrupciones DSI en el segundo barrido silenciado |
|---|---:|---|---:|
| 3:1 | 1 | 0x0f000b01 | 0 |
| 3:1 | 2 | 0x07800b41 | 43 |
| 2:1 | 1 | 0x16800b01 | 0 |
| 2:1 | 2 | 0x0b400b41 | 41 |

Los dos barridos conservaron el EDID 2D con AV silenciado y DSC del ANX desactivado. Cada ventana duró aproximadamente 0,7 s, incluyendo carga y descarga. Con dos paquetes se registró status=5, combinación de timeout y FIFO en dsi_host.c. El kernel limita estos mensajes. La comparación cuenta también las interrupciones de dsi_isr. El banco óptico temporal ahora rechaza dos paquetes y comprueba el contador antes de habilitar vídeo.

En la primera prueba óptica de un paquete a 8 bpp, el EDID pasó a 3840 × 1080, se verificaron 4 147 200 bytes en memoria, DSC_EN y el registro 0x0f000b01. El contador permaneció en 350. La cámara no capturó el patrón. Se restauraron los registros y 1080p60. Carina requirió reintentos pasando por 90 Hz. Los registros no demuestran el tipo de paquete sobre el cable ni la reconstrucción correcta.

La guía 2D guia.py presenta cruz y círculo con un marcador naranja central durante 135 s como máximo. El archivo fin-cruz indica que debe cerrarse. No activa DSC. El primer vídeo IMG_1387.MOV corresponde a la guía previa sin marcador naranja. A 5,5 s se ven dos arcos verdes y parte del trazo blanco. Para revisar la letra, centrar la cámara en una sola lente y mantenerla inmóvil durante la renegociación. La guía debe desaparecer antes de iniciar banco.py.

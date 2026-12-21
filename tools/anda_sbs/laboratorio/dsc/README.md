# DSC precomprimido en UNO Q · ensayo del 17 de diciembre de 2026

> **Actualización.** El problema está resuelto a nivel de señal, ver [RESULTADO.md](RESULTADO.md). Lo que sigue es el registro del primer ensayo.

**Resultado óptico negativo.** La señal produjo ruido de colores. La activación de Full SBS observada por USB no certifica que la descompresión funcione. No usar como calibrador. El programa de banco quedó deshabilitado por defecto y la duración de nuevas pruebas se limitó a cinco segundos. El calibrador del Mac sigue separado.

## Prueba sin emitir vídeo

En ~/anda-dsc del UNO Q, generar.py usa el modelo C de referencia DSC 1.67, compilado en ref/source con make. El código de terceros no se incluye en Git. Se usó DSC_model_20211213.zip, SHA-256 f2339edb1d5603d2f3ca5fbb6ca089b18ff73c43088352fa7c3b59df03e3ee2c, del [archivo del modelo](https://github.com/bbmy33/VESA-DSC). Se requieren source/ y pre_scr_cfg_files_for_reference/ con los perfiles de 8 y 12 bpp. Ejecutar python3 generar.py o python3 generar.py 12 por separado. La salida .dsc contiene DSCF, 128 bytes de PPS y los bloques de datos intercalados por línea, primero izquierda y luego derecha.

| Medición | 8 bpp | 12 bpp |
|---|---:|---:|
| Codificación | DSC 1.1 RGB 8 bpc | DSC 1.1 RGB 8 bpc |
| Tamaño por segmento | 1920 × 8 | 1920 × 8 |
| Bytes por segmento por línea | 1920 | 2880 |
| Bytes de imagen | 4 147 200 | 6 220 800 |
| Error máximo por canal al decodificar, escala 0–255 | 5 | 2 |
| Emitida físicamente | Sí | No |

## Ensayo físico

Se probó el patrón I/D sin cambiar el firmware ni instalar módulos. Se guardaron EDID, modetest, módulo ANX7625, ID de arranque y registros de vídeo bajo backup/. El programa utilizó temporalmente I²C mientras el controlador estaba cargado. Existe riesgo de concurrencia si se renegocia el enlace. El bloque finally restaura los valores y compara la lectura de vuelta. No garantiza recuperación frente a SIGKILL o pérdida de energía. Para volver a 2D tras el cierre, recuperar.py usa 0x33 y después 0x31 y comprueba EDID y CRTC. Puede requerir reintentos.

- Entrada DRM RGB888 sobre framebuffer XRGB8888, 1280 × 1080, reloj 90,445 MHz y totales 1334 × 1130. Se recuperaron del framebuffer los 4 147 200 bytes exactos. No se capturó el bus físico.
- Se adaptó la [configuración de Analogix](https://android.googlesource.com/kernel/msm/+/1f626a61841c7474c4baa02e5e6f4260c0622bdd/drivers/gpu/drm/bridge/analogix-anx7625.c). Lectura de los 128 bytes PPS correcta. DSC_EN pasó a 1. TX configurado a 3840 activos y total 4002, con corrección de salida a total 4000 según EDID. Reloj programado 271,2 MHz. Registros DP 0x14 y 0x02. El SDK devolvió 0x32. No se midió el reloj de salida con instrumental.
- El registro DSI VIDEO_COMPRESSION_MODE_CTRL del volcado del kernel contenía 0x00000b00. Según el [mapa Qualcomm](https://github.com/torvalds/linux/blob/master/drivers/gpu/drm/msm/registers/display/dsi.xml), DT=0x0b pero EN=0 y WC=0. La ruta de [paquetización DSC del host](https://github.com/torvalds/linux/blob/master/drivers/gpu/drm/msm/dsi/dsi_host.c) estaba inactiva. La configuración del [puente Linux](https://github.com/torvalds/linux/blob/master/drivers/gpu/drm/bridge/analogix/anx7625.c) normalmente usa RGB888 y desactiva DSC.
- La explicación del ruido sigue abierta. Hay que distinguir tipo de paquete, orden de bytes, número de paquetes por línea, integridad de los datos después del mezclador y sincronismo. Una captura DSI o un ensayo con el transmisor configurado para paquetes comprimidos permitiría separar estas hipótesis. No se programó el host a bajo nivel. No hay evidencia de una orden de Carina que repare un flujo DSC inválido.

El siguiente experimento con paquetes nativos se documenta en [nativo](nativo/README.md). El banco actual exige uno de los módulos experimentales y ya no ofrece el envío RGB anterior.

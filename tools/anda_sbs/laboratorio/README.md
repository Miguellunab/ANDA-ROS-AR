# Pruebas de salida autónoma · 17 de diciembre de 2026

Se usó el UNO Q de ANDA con Linux 7.2.11-arduino1+, Carina, Luma Ultra USB 35ca:1104 y un único conector card0-DP-1. En la placa el laboratorio reside en ~/anda-sbs-lab. No toca el calibrador original. No se encontró separación binocular directa. No usar para calibrar personas.

## Resultados

El cambio a 0x32 y la llamada switch_dimension(1) se aceptaron. La pantalla anunció 3840 × 1080 a 271,2 MHz por EDID. El kernel solo ofrecía 640 × 480 en esa lista. Las señales manuales se enviaron directamente con drmModeSetCrtc y se leyó el CRTC de vuelta. Las banderas se leen con DRM_CLIENT_CAP_STEREO_3D. El EDID anuncia capacidades, no convierte el contenido. No se sobrescribió.

| Clave | Señal activa | Bandera DRM | Resultado |
|---|---|---|---|
| A | 1920 × 1080 a 60 Hz | SBS Half | Ambas letras en cada ojo |
| B | 1920 × 540 a 60 Hz | Ninguna | Errores DSI, retirada |
| C | 2048 × 576 a 60 Hz | Ninguna | Ambas letras en cada ojo |
| D | 2048 × 1080 a 60 Hz | SBS Half | Ambas letras en cada ojo |
| F | 1920 × 1080 a 60 Hz | SBS Full | Ambas letras en cada ojo |
| G | 1920 × 1080 a 90 Hz | SBS Half | CRTC confirmado. SDK después informó 0x33, sin comprobación visual |
| H | 1920 × 540 a 60 Hz | SBS Full | Errores DSI, retirada |
| J | 1920 × 540 a 120 Hz | SBS Half | Errores DSI, retirada |
| K | 1280 × 1080 a 60 Hz | Ninguna | RGB 90,445 MHz, solo prueba de dimensiones, sin DSC |

A 148,5 MHz y con los mismos totales de línea y cuadro, DRM TEST_ONLY aceptó 1920, 2000 y 2048 de ancho. Devolvió EINVAL en 2049, 2056 y 2112. A 2048 × 1080 aceptó 74,25, 148,5, 222,75 y 247,5 MHz, rechazó 272,25 y 297 MHz. Estas últimas son validaciones atómicas, no pruebas visuales.

Al salir, 0x31 por sí solo llegó a dejar el escritorio en 640 × 480. Tras cerrar la sesión USB y usar 0x33 (2D90) seguido de 0x31 (2D60) en sesiones nuevas, el CRTC volvió a 1920 × 1080 a 60 Hz. El EDID renegociado dio 135,6 MHz frente a los 148,5 iniciales. Revalidar audio DP si se usa otra temporización. Si falla la vuelta, reconectar físicamente las gafas.

## Repetir en banco

Para desplegar desde esta carpeta, con el calibrador ya instalado, ejecutar en el Mac.

```sh
ssh anda-unoq 'mkdir -p anda-sbs-lab'
scp *.py *.sh carina.cpp anda-unoq:anda-sbs-lab/
ssh anda-unoq 'cd anda-sbs-lab && bash preparar.sh'
```

Solo en reposo y sin sesiones de ANDA. En una terminal SSH entrar en ~/anda-sbs-lab. Ejecutar `python3 limite.py` para validar los modos sin activarlos. `python3 recuperar.py` comprueba y recupera 2D 1080p60. `python3 prueba.py` abre la prueba con las gafas conectadas y en 2D60. Esperar el mensaje de modo inicial 0x31. Introducir 50 para solicitar SBS o 1 para switch_dimension. Esperar a que se estabilice el enlace y comprobar con 9. Seleccionar una letra de la tabla. B, H y J están bloqueadas. Z aplica la temporización original como prueba. Usar fin para salir. Solo si alguna vez una variante separa los ojos, cal abre la consola del calibrador en ese modo. Los perfiles del laboratorio se guardan aparte. No ejecutar durante la marcha.

## Vías restantes

El [catálogo QCM2290](https://github.com/torvalds/linux/blob/master/drivers/gpu/drm/msm/disp/dpu1/catalog/dpu_6_5_qcm2290.h) declara un mezclador y no declara un codificador DSC. La [validación del CRTC](https://github.com/torvalds/linux/blob/master/drivers/gpu/drm/msm/disp/dpu1/dpu_crtc.c) limita el ancho sin 3D merge. No se demostró un límite de silicio independiente del controlador.

El [ANX7625](https://www.analogix.com/en/products/convertersbridges/anx7625) admite DSC. El [driver de referencia de Android](https://android.googlesource.com/kernel/msm/+/1f626a61841c7474c4baa02e5e6f4260c0622bdd/drivers/gpu/drm/bridge/analogix-anx7625.c) incluye un ejemplo DSI 1280 × 2160 comprimido a 3:1 para salida 3840 × 2160. El [driver Linux](https://github.com/torvalds/linux/blob/master/drivers/gpu/drm/bridge/analogix/anx7625.c) desactiva DSC. La prueba K no valida la generación de datos DSC, el tipo de paquete DSI, PPS, temporización de salida ni la decodificación. Harían falta un codificador compatible y cambios de driver. No se tocaron registros del puente ni se modificó el kernel.

Salida por USB 3. El árbol de dispositivos habilita super-speed y el controlador expone un bus de 5000 Mb/s. Se compiló [EVDI 1.15.1](https://github.com/DisplayLink/evdi/releases/tag/v1.15.1) en la placa usando las cabeceras de Arduino extraídas localmente. El archivo evdi-test/evdi-1.15.1/module/evdi.ko coincide con el vermagic de la placa. Se puede reproducir con bash compilar-evdi.sh. No se instaló ni cargó el módulo ni DisplayLinkManager. El [repositorio ARM64](https://www.synaptics.com/sites/default/files/Ubuntu/dists/stable/non-free/binary-arm64/Packages) ofrece DisplayLink 6.4.0-22 para Ubuntu. Falta comprobar Debian, la salida DRM de EVDI, las resoluciones del EDID SBS y la coexistencia con Carina.

La [Plugable UD-7400PD](https://kb.plugable.com/en_US/usb-c-docks/how-many-external-displays-can-be-connected-to-the-ud-7400pd) documenta salidas USB-C generadas por DisplayLink, con datos. Es un candidato de banco, sin validación de ANDA. En una placa compacta se necesitarían gráficos USB, salida DP Alt Mode, datos USB para sensores y alimentación para gafas y UNO Q. Antes de compra o integración exigir prueba a 3840 × 1080 a 60 Hz reales, USB 35ca:1104 simultáneo, patrón I/D separado y retorno a 2D. Un hub pasivo que recibe el DP del UNO Q mantiene el límite.

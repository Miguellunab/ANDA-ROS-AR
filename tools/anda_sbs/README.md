# Calibración binocular de ANDA

## Prueba sentada

Conectar las Luma Ultra al Mac en 2D extendido y mantener el UNO Q encendido, disponible por SSH. Usar el cable USB-C de vídeo. Cerrar otras sesiones de Carina. En Terminal del Mac ejecutar una de estas líneas desde esta carpeta.

```bash
./mac.sh 1080
./mac.sh 1200
```

La consola que se abre ejecuta `~/anda-sbs/calibrar.py mac` en el UNO Q. El Arduino compone dos imágenes de 1920 px de ancho, recorta cada ojo, concatena y envía un PNG por cambio mediante la misma conexión SSH. El Mac usa Carina para el modo y Cocoa para mostrar el cuadro completo sin escalar. No se abre ningún puerto de red adicional. El visor requiere dos pantallas sin duplicación. Si macOS las duplica al entrar en SBS, el lanzador intenta extenderlas durante la sesión.

1. Con `patron id`, comprobar por separado I a la izquierda y D a la derecha. Si hay dos letras en un ojo o se ve el escritorio, salir.
2. Usar `patron fusion`. El círculo y los puntos son comunes. La barra horizontal es del ojo izquierdo y la vertical del derecho. Preguntar si ambas forman una cruz centrada. Con `patron cruz` los dos ojos reciben la cruz completa.
3. Cambiar un parámetro a la vez. Repetir con pared, suelo y monitor, manteniendo la persona sentada. Registrar el entorno y la distancia en el nombre del perfil. Interrumpir si resulta incómodo. No usar en marcha.
4. Comparar con `patron espera` (pantalla generada por el módulo instalado de ANDA) y `patron menu` (ejemplo estático). El motor de navegación y la app siguen independientes. No se aplican los perfiles a la operación normal.

| Comando | Resultado |
|---|---|
| `ver`, `ayuda` | Estado y comandos |
| `ojo i`, `ojo d`, `ojo ambos` | El ojo excluido queda negro |
| `patron negro` | Apaga el contenido de ambos ojos |
| `set i x -2 y 1 escala 0.99 giro 0.25` | Valores absolutos del izquierdo |
| `sumar d x 1`, `sumar i y -0.5` | Incrementos en píxeles |
| `reset i`, `reset d`, `reset` | Restablece un ojo o toda la sesión |
| `guardar P01_pared_2m`, `lista`, `cargar P01_pared_2m` | Perfiles en ~/anda-sbs/perfiles del Arduino |
| `salir` | Cierra el visor e intenta recuperar el modo 2D original |

X crece a la derecha, Y hacia abajo. Escala 1 conserva tamaño. Giro positivo horario en grados alrededor del centro. Límites de software para experimentar, X ±400, Y ±250, escala 0.5–1.5, giro ±20. Los valores de ejemplo son de prueba. Guardar reemplaza el perfil del mismo nombre e incluye patrón, ojo activo y altura. La carga exige la misma resolución. Usar identificadores sin espacios, con letras ASCII, números, guion o guion bajo.

## Recuperación y diagnóstico

En el Mac, si se corta el proceso durante un cambio de señal, ejecutar desde esta carpeta `./modo-mac 49` para 1080p60 o `./modo-mac 65` para 1200p60 y después `./visor extend`. Si no responde, desconectar y reconectar las gafas. No se modifica el modo predeterminado del firmware.

En la placa, `cd ~/anda-sbs` y `./calibrar.py estado` consultan EDID y CRTC. `./calibrar.py preview 1080` permite probar la consola sin pantalla y deja preview.png. `./calibrar.py 2d` solicita 1080p60. Si el EDID o el CRTC se quedan en otro modo, reconectar físicamente. Evitar la prueba directa con personas. Solo para repetir el diagnóstico de KMS existe `./calibrar.py full 1080 --diagnostico`.

El 17 de diciembre de 2026 en 7.2.11-arduino1+ Carina aceptó 0x32 y 0x42. El EDID cambió a 3840×1080 (271200 kHz) y 3840×1200 (300000 kHz). DRM descartó ambos con CLOCK_RANGE y eligió 640×480. A 30 y 40 Hz la temporización manual de 3840×1080 también falló con EINVAL. A 30 Hz se observó el fallo de mode_valid del CRTC. Un modo de 1920×1080 a 135600 kHz conservando el EDID SBS dio ambas letras en cada ojo. El SDK llegó a reportar 0x31 con el EDID todavía en SBS. Se retiró la opción de media anchura.

El controlador Linux de referencia [QCM2290](https://github.com/torvalds/linux/blob/master/drivers/gpu/drm/msm/disp/dpu1/catalog/dpu_6_5_qcm2290.h) tiene un mezclador de [2048 píxeles](https://github.com/torvalds/linux/blob/master/drivers/gpu/drm/msm/disp/dpu1/dpu_hw_catalog.c). [La validación del CRTC](https://github.com/torvalds/linux/blob/master/drivers/gpu/drm/msm/disp/dpu1/dpu_crtc.c) restringe la anchura sin 3D merge. Es consistente con las pruebas. No se parcheó el kernel.

## Reinstalación

Desde esta carpeta en el Mac con los SDK del proyecto y la placa actual.

```bash
bash compilar-mac.sh
ssh anda-unoq 'mkdir -p anda-sbs'
scp calibrar.py kms.py modo.cpp compilar.sh test_calibrar.py anda-unoq:anda-sbs/
ssh anda-unoq 'cd anda-sbs && chmod +x calibrar.py && bash compilar.sh && python3 -m unittest test_calibrar'
```

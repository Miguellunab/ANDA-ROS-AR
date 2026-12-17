# Full SBS autónomo desde el UNO Q · 17 de diciembre de 2026

El Arduino entrega a las VITURE una imagen fija de 3840 × 1080 a 60 Hz sin Mac, módulos de kernel ni hardware adicional. La imagen que reciben las gafas coincide bit a bit con la salida del decodificador de referencia. **Confirmación óptica.** Miguel miró cada lente por separado y vio sólo la I con el ojo izquierdo y sólo la D con el derecho.

## Cómo se verifica

El receptor DisplayPort de las gafas calcula un CRC por canal de cada fotograma (DPCD 0x246 = 0x20). El algoritmo se dedujo con píxeles sueltos en 2D: CRC-16, polinomio 0x8005, inicio 0, 16 bits por píxel con el valor en el byte alto. `crcimg.c` lo calcula y `sink.py` lo lee. Comprobado con el patrón I en 2D, `58201 21902 34890` en ambos lados.

## Por qué antes salía ruido

Todos los ensayos a 3840 × 1080, DSC 3:1 a 8 bpp, CRC esperado `35205 48271 17129`.

| Borrado horizontal de salida | Reloj de salida | K (0x84:0x1b) | Paquete DSI | CRC en las gafas |
|---|---:|---|---|---|
| 177/90/297 | 298,59 MHz | 0x3d | DSC nativo | correcto y estable |
| 177/90/297 | 298,59 MHz | 0x3d | RGB888 | correcto y estable |
| 177/90/297 | 298,59 MHz | 0x37 | RGB888 | inestable (2 de 2 ensayos) |
| 64/10/86 | 271,2 MHz | 0x3d | DSC nativo | estable pero incorrecto (1 ensayo) |

Los ensayos de Astra usaban 64/10/86 y 0x37. Los valores buenos salen del [parche de Analogix](https://lists.freedesktop.org/archives/dri-devel/2025-April/500907.html) (borrado) y del controlador Linux actual (K).

Otros resultados. Los 4 147 200 bytes DSC llegan intactos a las gafas como RGB sin descomprimir, así que el Qualcomm no los altera. El orden de reinicio del receptor MIPI no influye.

## Uso

En `~/anda-dsc-native/run.claude` de la placa, con las gafas en la mesa:

```sh
python3 -B codificar.py imagen.ppm nombre        # 3840x1080, deja nombre.dsc y nombre.json
python3 -B autonomo.py nombre --segundos 60 --banco-sin-usuario   # `touch fin` para cerrar antes
python3 -B medir.py volver --banco-sin-usuario   # recuperar 2D 1080p60
```

`autonomo.py` arranca en negro, muestra la imagen cuando el CRC es estable y la silencia si deja de coincidir. Al salir restaura los registros del ANX7625 y vuelve a 1080p60.

## Pendiente

- Los registros se escriben por I²C con el controlador anx7625 cargado. Una reconexión durante el uso no está cubierta.
- El codificador es el modelo C de referencia, lento. Para ANDA en vivo hace falta un codificador propio rápido. Al ser el contenido casi todo negro, conviene recodificar sólo los segmentos de 1920 × 8 que cambien.
- El reloj de salida queda cerca del máximo de 300 MHz del puente.

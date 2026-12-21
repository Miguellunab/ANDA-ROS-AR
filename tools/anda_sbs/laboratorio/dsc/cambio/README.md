# Menú por ojo ↔ líneas 1080p

Medido el 17-dic-2026 con las Luma Ultra en la placa, sin Mac en el vídeo. CRC de las gafas en cada cambio.

- Con las gafas en Full SBS (orden 50) aceptan también 1920×1080@60 corriente (CRC correcto). No hace falta volver al modo 49.
- 21 cambios de señal seguidos, 0 fallos, sin reinicio USB. Menú→líneas 1,65–1,95 s, líneas→menú 2,1–2,4 s. Casi todo es reentrenar DisplayPort.
- La primera entrada al modo SBS tarda unos 6 s (3,2 s son de las gafas).
- Entre imágenes SBS el cambio es por page flip, sin negro.
- El 2D oficial: 49 se ignora desde SBS. Sólo sale por 51 (90 Hz) y luego 49 repetido. Tras un cambio las gafas contestan -3 unos segundos. Al salir, `medir.volver()` lo hace y tarda ~25 s.
- El CRC del negro puro es 0, igual que el de «sin imagen». Por eso el negro de espera lleva una marca casi invisible.
- Falta ver con ojos cómo presentan las gafas el 1080p estando en SBS, y probarlo con el renderizador y Carina de ANDA.

`cambio.py --comprobar` no toca el vídeo. `diag.py` registra el EDID tras cada orden.

Perfiles: `cambio.py --banco-sin-usuario perfil1` usa `~/anda-perfiles` y `calibrar.render`, igual que el calibrador (imagen idéntica comprobada). Sólo se aplican en 3D: en 2D los dos ojos reciben lo mismo. `test_teclas.py` recorre las teclas y el cierre de ventana con gafas simuladas.

## Programa: menú y algoritmo, 2D y 3D (17-dic-2026)

`~/anda-menu-prueba/programa [perfil] [estatura cm]`. Teclas m/n menú 3D/2D, s/l algoritmo 3D/2D, 0-9 perfil, r recolocar, q salir.

- La app instalada (`~/ANDA-LAB/bin/anda_ar_linux`) corre sin cambios con `libpantalla.so` (LD_PRELOAD), que entrega sus polígonos por memoria compartida. `presentador.c` los dibuja en 2D o por ojo con el perfil, y codifica en DSC sólo las franjas que cambian.
- Marcha simulada en la placa, sin vídeo: 3D con 2 hilos 60 fps, 11 ms de dibujo y codificación, 17 ms de retardo, ~120 % de CPU. Bits iguales a la codificación completa.
- Perfiles leídos de `~/anda-perfiles` cada vez; sin argumento usa el último calibrado.
- 18-dic: probado en la mesa con las gafas, el algoritmo real y sonido (voz y metrónomo, sólo en 2D). Comandos y medidas: `docs/ANDA_PRESENTAR.md`.
- `programa.py --comprobar` mide y compara bits; `test_programa.py` recorre las teclas. Ninguno toca el vídeo.

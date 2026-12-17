# Calibrador por ojo (Full SBS desde la UNO Q)

    ssh -t anda-unoq anda-calibrador/calibrar

Ajusta en vivo posición, tamaño y giro de cada ojo, o apaga uno. Perfiles en `~/anda-perfiles/NOMBRE.json`
(mismo formato que `calibrar.py`); `~/anda-perfiles/activo` guarda el nombre del último. ANDA aún no los lee.

- `calibrador.py`: teclas, perfiles y bucle. La salida y la vuelta a 2D se heredan de `../laboratorio/dsc/cambio/cambio.py`.
- `cuadro.c`: sólo recodifica los cortes DSC que cambian. Medido en la placa: 57-92 ms por ajuste (50 son de PIL al convertir a BGRX).
- `instalar.sh` (desde el Mac), `./calibrar --comprobar` y `python3 -B test_calibrador.py` (en la placa, sin vídeo).

En reposo compara cada segundo el CRC de las gafas con el esperado; si deja de coincidir, silencia la imagen y sale.
Estado 2026-12-17: autopruebas correctas; falta probarlo con vídeo real.
Arranca también con las gafas ya en Full SBS (EDID 3840x1080), sin orden USB. `m` alterna cruz y menú.

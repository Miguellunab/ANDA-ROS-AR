# ANDA LAB: filtro de la vibración del metrónomo (16-dic-2026)

**Problema.** El metrónomo suena por las gafas y las hace vibrar (Madera, 392 Hz). La app medía la sacudida del acelerómetro
sobre la señal cruda; cada golpe (uno cada 1,2 s a 50 BPM) pasaba de 850 m/s³ y el núcleo declaraba «manipulando las gafas» en
vez de «caminando». Sin caminar no se realinea la pista, y tras el primer giro las líneas quedaban a un lado.

**Cambio.** `native/anda_linux_ar/src/vibration_filter.hpp`: pasa-bajos de 40 Hz (Butterworth de 2.º orden, ~6 ms de retraso)
antes de medir la sacudida, con el reloj del sensor. La app manda el resultado en un campo nuevo, `jerk_lp`; `imu_agg` sigue
crudo. El motor, la fusión y las grabaciones reciben la IMU sin tocar.

**Umbral.** Filtrar también baja la sacudida de una mano de verdad, así que dejar 850 habría anulado la protección. Con la señal
filtrada el umbral es 300 (`handling_jerk_lp_thresh`):

| Señal filtrada (pico) | m/s³ |
|---|---|
| Caminar sin metrónomo (la toma más brusca, B02) | 262 |
| Caminar con metrónomo | 218 |
| Ajuste fuerte de las gafas (B03) | 510 |
| Sacudidas fuertes en 06-Rotación (sin anotar; parecen toques) | 350–1070 |

Límite: los toques leves, que crudos a veces pasaban de 850, ya no cuentan como manipulación.

**Interruptor.** Mejora `vibracion`, encendida por defecto. `anda-lab mejora vibracion off` vuelve en marcha a lo anterior;
`start --original` también la apaga. Con una app nativa antigua (sin `jerk_lp`) se usa la sacudida cruda.

## Validación en el Mac

Las tomas de `pruebas-oficina/P01` reproducidas en el núcleo; la sacudida filtrada sale de la IMU cruda con el mismo C++ de la app.

| Toma | Señal | Caminando | Manipulando | Realineaciones | Líneas a un lado | Líneas |
|---|---|---|---|---|---|---|
| 09:14 completo | cruda | 17 % | 67 % | 0 | 88 | 166 |
| 09:14 completo | filtrada | 72 % | 0 % | 19 | 0 | 390 |
| 09:18 completo | cruda | 20 % | 62 % | 0 | 50 | 132 |
| 09:18 completo | filtrada | 67 % | 0 % | 19 | 0 | 380 |
| 3 sin audio | cruda | 64–76 % | 0–7 % | 14–23 | 0 | 327–429 |
| 3 sin audio | filtrada | 64–77 % | 0 % | 14–23 | 0 | 327–429 |

Con 200, 250, 300 o 400 de umbral el resultado es casi el mismo. Las 7 sesiones ancladas del 14-dic no empeoran. El giróscopo no necesita
filtro: su media por paquete es igual con y sin audio. La reproducción usa el recorrido ya grabado; la prueba caminando está abajo.

**En la placa (16-dic, `cb26949` instalada):** 98 s con las gafas quietas en la mesa y ~28 s de metrónomo. La medida que decide «manipulando»
superó 850 en 407 paquetes con la señal cruda; con la filtrada su máximo fue 154 (umbral 300). Sin pose del motor (quietas no inicializa).

    research/anda_lab_geom/py.sh research/anda_lab_vibracion/validar.py --umbrales 200,300,400 CARPETA_DE_TOMA...
    c++ -std=c++17 native/anda_linux_ar/test/vibration_filter_test.cpp -o /tmp/v && /tmp/v

## Prueba caminando con las gafas (16-dic, P01, `cb26949`)

Cuatro tomas de 60 s alternadas, metrónomo Madera a 50 BPM. Miguel la da por buena.

| Toma | Caminando | Manipulando | Realineaciones | Líneas a un lado | Visibles en gafas |
|---|---|---|---|---|---|
| 10:07 sin audio | 69 % | 0 % | 21 | 0 | 98 % |
| 10:08 completo | 69 % | 0 % | 17 | 0 | 95 % |
| 10:10 sin audio | 71 % | 0 % | 12 | 0 | 92 % |
| 10:12 completo | 72 % | 0 % | 17 | 0 | 97 % |

La medida filtrada llegó a 165 (umbral 300). Motor: una pérdida de 0,1 s al final de cada toma con audio, ninguna en las otras.
Una sola persona: falta repetirlo con los demás perfiles.

**Base para tomar datos:** `cb26949` (`pruebas-oficina/VERSION-FINAL`). Respaldo en la placa: `~/ANDA-LAB/respaldo-cb26949/RESTAURAR.sh`.

# anda-musica: el teléfono manda la música (16-dic-2026)

Copia de `anda-go` en la que suenan las canciones de `~/ANDA/Canciones` por las gafas según la app ANDA Connect, en lugar del metrónomo.
Líneas, resumen de marcha y `ultima.json` son los de `anda-go`. **Sin probar todavía con sonido ni con las gafas puestas.**

    ./anda-musica P01                Enter o q = terminar;  r = recentrar;  --minutos N;  --revisar
    ./anda-musica P01 --nivel -24    más baja (dB, por defecto -21)
    ./anda-musica lista              canciones de la placa y BPM de lenta/normal/rápida
    ./anda-musica stop | pendientes

La terminal muestra en directo cada orden y lo que suena: `♪ 15:46:50 genero=J-Pop -> SUENA: J-Pop · canción 1 · rapida · 110 BPM`.

## Qué hace cada orden

| App | Bytes | Efecto |
|---|---|---|
| Play / Pausa | `01` / `02` | Suena / calla. Play sin género elegido: Básica |
| Siguiente / Anterior | `03` / `04` | Otra canción del género, en círculo. En pausa la deja elegida |
| Género | `10 id` (y luego `01`) | Primera canción del género |
| Velocidad | `11 id` | La misma canción en otra versión: lenta = menos BPM, rápida = más, normal = la más cercana al centro |

- Las órdenes salen del diario del servicio `anda-ble-gatt`, **que no se modifica**. Si cambia el texto de su registro, hay que cambiar `ORDEN` y `CONEXION`.
- Al empezar se recupera lo que la app ya había pedido en la conexión actual; si estaba en play, suena nada más anclar.
- Si el teléfono se desconecta, la música sigue. Al reconectar, la app reenvía el género: no reinicia la canción.
- Cada canción (8–38 s) se repite en bucle hasta la siguiente orden; se quita el relleno del MP3 para no perder el pulso.

## Sonido

Salida validada el 15-dic (S24_LE, modo de vídeo C). Volumen igualado a -21 dB RMS con pico máximo de 0,60 (la jazz validada a 0,56). Se filtra por debajo
de 100 Hz: las gafas apenas lo reproducen y podría hacerlas vibrar.

## Comprobado

- 13 pruebas del reproductor, 4 del comando con placa simulada y las 15 de `anda-go`.
- En la placa, sin sonido: secuencia completa de órdenes, lectura del diario real con un teléfono conectado, los 278 archivos se abren, 0,7 % de un núcleo y
  91 MB de memoria al reproducir. Cargar una canción nueva tarda alrededor de 1 s; la siguiente va precargada.

## Falta

- **Con las gafas:** que se oiga bien y, sobre todo, que la música no active «manipulando». El filtro de vibración (`docs/ANDA_LAB_VIBRACION.md`) se validó con
  el metrónomo, no con música. Mirar que las líneas sigan tras el primer giro; si no, bajar `--nivel`.
- Canciones que no están: Electrónica solo tiene 5, 6 y 7; Oriental no tiene 6; Básica tiene 3. La app siempre cuenta 7, así que su número no coincide ahí.
- Rock y R&B solo tienen 80 BPM: la velocidad no cambia nada. Lenta y normal son la misma versión en toda Cristiana y en parte de Salsa, J-Pop, Cumbia, Disco y Electrónica.
- `Canciones/palito` no tiene género en la app y no se usa.
- Con varios teléfonos a la vez manda la última orden recibida.

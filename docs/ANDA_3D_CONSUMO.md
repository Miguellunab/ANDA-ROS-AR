# Líneas siempre en 3D: prueba de consumo (18-dic-2026)

Rama experimental `agent/claude/unoq-3d-consumo`. En la placa vive en `~/anda-3d-consumo`; no cambia `~/anda-menu-prueba`, `~/ANDA-LAB` ni `~/anda-servicio`.

Desde la raíz del worktree:

| Comando | Qué hace |
|---|---|
| `scripts/anda-3d-consumo 2d perfil1 160` | Referencia: líneas en 2D |
| `scripts/anda-3d-consumo 3d perfil1 160` | Líneas en 3D, hasta 60 Hz |
| `scripts/anda-3d-consumo 3d30 perfil1 160` | Líneas en 3D, como máximo 30 Hz |
| `scripts/anda-3d-consumo banco` | Los tres modos sin cambiar la imagen de las gafas (algo más de 1 min) |
| `scripts/anda-3d-consumo comparar` | Tabla con todo lo medido |

El menú sale siempre en 3D; Enter empieza y termina de caminar, `q` sale. En 3D, `h` cambia entre 60 y 30 Hz sin volver a anclar. Cada tramo con líneas se mide aparte y su resumen sale al terminarlo.
Los datos van a `Results/unoq-3d-consumo-20261218/` y se borran de la placa al comprobar la copia.

**Metrónomo a 50 BPM en los tres, sin voz**, con el reproductor de la app. Empieza cuando las líneas quedan colocadas. El audio con la señal 3D se comprueba en la mesa con `mesa_audio.py`, que cuenta los cortes de la IMU: el 18-dic, 37 s con el metrónomo abierto en 3D, 0 cortes; uno de 125 ms al cerrar el audio, como en 2D.
La tabla del banco de abajo es anterior y no incluye el reproductor (unos 20 puntos de CPU, columna `audio`).

## Prueba caminando

Un minuto por modo como mínimo, la misma persona y el mismo recorrido, ida y vuelta por el pasillo. Los primeros 5 s no cuentan. Gafas en la mesa al abrir y al cerrar.
Mirar `ANDA` (CPU), `seguim.%` y `pérdidas` (si funciona igual), `retardo` y `tarde %` (si las líneas van a tirones).

## Medido en la placa sin cambiar la imagen

Motor, app y núcleo reales, gafas quietas y líneas simuladas. Dos tandas de 17 s por modo, en orden inverso. 100 = un núcleo, máximo 400.

| Modo | CPU de ANDA | Solo pantalla | Imágenes/s | Retardo |
|---|---|---|---|---|
| 2D | ~183 | 16–17 | 60 | 17 ms |
| 3D | ~265 | 105–110 | 37–40 | 25–28 ms |
| 3D, máx. 30 Hz | ~253 | 92 | 30 | 28–29 ms |

Límites: sin vídeo real ni caminata. En las dos tandas reales en 3D de hoy salieron 23 y 26 imágenes/s, menos que aquí. Las gafas no tenían seguimiento (quietas en la mesa), así que esto no dice si ANDA sigue igual de bien.

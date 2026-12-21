# Giro rápido y suelo por estéreo (experimental, 18-dic-2026)

Rama `agent/claude/giro-suelo`, desde `a941408` (código instalado `cb26949` más documentación). Todo medido en el Mac con
tomas guardadas. **Nada instalado en la placa ni visto con las gafas.**

## 1. `giro`: seguir antes los cambios de dirección

Mejora nueva en `lab_run.MEJORAS`, **apagada por defecto**. Con ella apagada, las líneas son idénticas a las de la versión estable
(`e37_identidad.py`, 10 582 pasos de 5 tomas, misma huella).

- **Cuerpo:** con la cabeza a más de 100° de la pista y frenando, el cuello solo no llega: se reorienta sin esperar la pausa.
- **Avance:** andando, si la cabeza y los últimos 0,5 s de camino van al mismo lado, basta con 0,15 s.
- **Ajuste:** un solo retoque al asentarse la cabeza, porque el disparo llega 15-20° antes de terminar el giro.
- Tras girar se olvida el camino anterior, que devolvía la pista al rumbo viejo.

| 35 tomas, 121 giros de 45° o más, 6 personas | Estable | `giro` |
|---|---|---|
| Retraso mediano / p90 | 1,45 / 2,98 s | 0,70 / 2,11 s |
| Líneas a >30° del camino y visibles tras girar | 144 s | 86 s |
| Reorientaciones falsas de 25° o más | 20 | 16 |
| La cabeza vuelve sin andar (25° o más) | 15 | 15 |
| Parado, sin marcha después | 69 | 83 |

Retraso = desde que la cabeza apunta al rumbo que se va a caminar hasta que llega la pista. Los parámetros se eligieron con estas
mismas tomas: falta una validación con tomas nuevas. 5 giros no se corrigen (6 en la estable).

## 2. Suelo y paredes con el par estéreo

`e40_suelo.py`: rectifica a 320x240, StereoBM, altura sobre el suelo y rejilla de 10 cm con memoria. Sin red neuronal. Solo es un
estudio: el núcleo de líneas no lo usa.

Falso corte = corta donde la persona sí caminó después. No mide las paredes que se le escapan.

| Variante | Tomas de ajuste | Tomas nuevas (16-dic) |
|---|---|---|
| Normal | 2,3 % | 4,3 % (P02 24 %, P04 44 %) |
| `SUELO="VOT=7 NMIN=5"` | 0,9 % | 1,8 % (P02 3 %, P04 26 %) |

Coste: 3 ms por imagen en el Mac; falta medirlo en la placa. Imágenes: `Results/giro-suelo-20261218/l1.png` y `l2.png`.

Límites: no ve paredes ni puertas lisas y a veces tampoco a una persona cerca. Nunca debe servir para afirmar que un sitio es seguro.

## Reproducir

`research/anda_lab_geom/py.sh`: `e33_giros.py`, `e35_barrido.py` (rápido), `e37_identidad.py`, `e40_suelo.py [nuevas]`, `e42_lineas.py`.
El banco pasa ahora `jerk_lp`; sin él, las tomas con metrónomo se reproducían como «manipulando las gafas».

## Primera sesión con gafas (18-dic, P02, 2 min)

- Orden: estable y luego giro. Las gafas se quitaron a los ~83 s: solo quedaron unos 9 s con giro activo. No sirve para comparar lo que vio la persona.
- A los 69,5 s (mitad estable) las líneas se apagaron 1,35 s: el motor perdió el seguimiento 0,15 s en un giro de cabeza de unos 76°/s con cambio de luz. El motor es el mismo en las dos versiones.
- La misma toma reproducida con las dos versiones (8 giros): los de 16, 41 y 57 s bajan de 1,9 / 1,9 / 1,1 s a 0,6 s; el resto queda casi igual. Espacio pequeño y giros cortos, no pasillo.
- `anda-giro` parecía no terminar: la pregunta final esperaba Enter y la `Q` mayúscula se ignoraba. Corregido.

## Segunda sesión (18-dic, P01, 2 min, sin metrónomo) y arreglo de la diagonal

- Orden: estable y luego giro. P01 eligió la 2 (giro). Comentario: al girar 90° las líneas iban primero a 45° y tardaban en llegar a 90°. Sin pérdidas de seguimiento.
- Causa: la pista saltaba con la cabeza aún a 55–70°/s y faltando 35–55°; el ajuste llegaba 1,1–1,8 s después.
- Arreglo: `turn_lead_s=0.5` (apunta a donde va a acabar la cabeza, tope 45°) y ajuste más ágil (`turn_settle_omega_rads=0.6`, `turn_settle_hold_s=0.15`).
- 38 tomas, 142 giros (estable → giro anterior → giro con arreglo): retraso mediano 1,46 → 0,73 → 0,57 s; p90 2,78 → 2,23 → 2,05; líneas visibles mal orientadas 174 → 105 → 92 s. Giros en dos pasos 150 → 99 y tiempo en diagonal 199 → 130 s (giro anterior → con arreglo).
- Peor: correcciones hacia atrás ≥15° 33 → 42; con la persona quieta, cambios ≥25° 74 (estable) → 90 → 89. Ajustado con estas mismas tomas.
- `anda-giro` lleva metrónomo (Madera, 50 BPM, 8/8) en las dos mitades, con la `cta.so` corregida. En la mesa, 60 s sin cortes de IMU salvo el de apagar (124 ms).
- `~/anda-oficina-audio/metronomo` comprueba el modo de vídeo con `modetest | grep -q` y `pipefail`: da un falso «no» (40 de 40 en una prueba). Afecta a `anda-probar` y `anda-demo`; sin tocar.

## Tercera sesión (18-dic, P02, 2 min, con metrónomo) y tiempo sin líneas

- Orden: giro y luego estable; P02 eligió la 2 (estable) pero dijo que la 1 cambia menos de rumbo y la 2 responde más rápido. Reproducida con ambas versiones sobre cada mitad: retraso típico giro 0,52 / 0,49 s frente a estable 1,11 / 0,99 s; saltos de pista 18 / 24 frente a 21 / 28. La medida no coincide con lo que percibió sobre la velocidad. Dos personas, 6 o 7 giros por mitad.
- Metrónomo: un solo corte de IMU (el de apagar). Tres pérdidas del motor (0,9 s en total), con giros de cabeza de ~80°/s, como en las sesiones del 16-dic con metrónomo (1 a 5).
- Cuidado al reproducir una toma de `anda-giro`: la configuración grabada ya trae el giro encendido; para comparar con la estable hay que apagarlo a mano (`e49_mitades_vivo.py`).
- Tiempo sin líneas (38 tomas, `e50_perdidas.py`): 278 s en total; 205 s son sin pose (el motor perdió el seguimiento, líneas negras por seguridad) y 74 s son la espera posterior (1,2 s), 58 episodios.
- Mejora `recuperacion` (apagada por defecto): espera 0,6 s con el mismo marco y 0,9 s con marco nuevo. Ahorra 24 s de 74 s sin más recuperaciones prematuras (4 y 4). Esperas más cortas ahorran más pero se vuelve a degradar más veces (0,5 s global: 6). En la sesión de P02: 6,6 → 6,0 s sin líneas.
- Sigue el negro cuando no hay pose: no se dibuja nada sin seguimiento (regla de seguridad).

## Cuarta sesión (18-dic 11:46, P01, con metrónomo) y espera durante el giro

- Orden: giro y luego estable; P01 eligió la 1 (giro). De la 2 dijo que las líneas salían a mitad del giro y luego había que esperar. Retraso mediano 0,89 s (giro) y 1,77 s (estable).
- Causa: la realineación de marcha usa el rumbo medio de 0,9–1,6 s y saltaba con la cabeza aún girando. `giro` no tocaba esa vía.
- Arreglo, solo dentro de `giro`: `turn_wait_max_s=0.6`. Esa vía espera mientras la cabeza gire hacia ese lado a 25°/s o más; al frenar, si el avance reciente lo respalda, apunta a la cabeza.
- 38 tomas, 142 giros (giro anterior → con espera; `e52_espera.py`): giros en dos pasos 107 → 82, en diagonal 140 → 116 s, retraso mediano 0,57 → 0,56 s, p90 2,05 → 2,16 s, realineaciones falsas 29 → 32. El recuento de dos pasos cuenta desde 15°, no desde 25° como en la segunda sesión.
- Dos tomas del 18-dic con metrónomo, 35 giros (estable → giro anterior → con espera): dos pasos 43 → 29 → 19; retraso mediano 1,37 → 0,97 → 0,81 s.
- Estable idéntica (`e37_identidad.py`, 10 582 pasos). Instalado en `~/ANDA-GIRO` (VERSION `giro-18dic-espera`); arranque probado en la mesa, falta caminando.

## Quinta sesión (18-dic 12:16, P01, `--solo`) y recentrado lateral

- Queja: líneas con buen rumbo pero corridas a un lado, con un pie fuera. Los giros, «no conseguido, pero no está mal».
- Causa: `_update_track_rows` centraba todas las filas (hasta unos 4,6 m) en el instante del giro y no volvía a moverlas; solo retiraba las que quedaban a más de 1,60 m de lado. También ocurre en la estable.
- Mejora `centrado` (apagada por defecto; `anda-giro` la enciende junto con `giro`): zona muerta de 7 cm, posición suavizada 0,5 s para no seguir el balanceo, hasta 0,2 m/s junto a los pies y 0,6 m/s desde 2 m. No cambia rumbo, separación ni fase.
- `e53_centrado.py`, filas entre 0,15 y 1 m (sin → con): 38 tomas, a más de 12 cm 17,0 → 2,2 % del tiempo y p99 37,7 → 14,1 cm; tres tomas del 18-dic con metrónomo, 20,3 → 6,1 % y p99 34,1 → 17,9 cm.
- Coste: las filas cercanas se deslizan un 10 % del tiempo (19 % en las tres del 18-dic). Falta ver si se nota con las gafas.
- Estable idéntica (`e37_identidad.py`). Instalado en `~/ANDA-GIRO` (VERSION `giro-18dic-centrado`).

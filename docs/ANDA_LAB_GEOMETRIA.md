# ANDA LAB: geometría y guiado (15-dic-2026)

Rama `agent/claude/anda-lab-geometria`, desde `79472a3` (la versión de reserva `d2ee535` más documentación). Candidata
para probar con las gafas. **Nada de esto se ha visto todavía en las gafas**: todo está medido reproduciendo las
22 sesiones del 14-dic (Miguel, P02, P03, P04) con el mismo código que corre en la placa.

## Qué cambia y cómo se apaga

| Mejora | Qué hace | Apagar o encender en marcha |
|---|---|---|
| `postura` | Al mirar abajo los ojos bajan 9–13 cm. El suelo ya no se hunde con ellos: se resta `0,08·sen p + 0,19·(1−cos p)` m | `anda-lab mejora postura off` |
| `rejilla` | Al bajar la vista, con las líneas aún ocultas, coloca la primera fila junto al borde inferior real de la imagen (1080 filas, no 1200). Parado espera hasta 0,5 s a que la cabeza se asiente. Nunca mueve líneas visibles | `anda-lab mejora rejilla off` |
| `rumbo` | Andando, si el rumbo nuevo se aleja de hacia donde mira la cabeza, exige 0,8 s de evidencia en vez de 0,25 s. Si marcha y cabeza coinciden, basta un desvío menor. La cabeza nunca fija el rumbo | `anda-lab mejora rumbo off` |
| `mirada` | Parado, mirar a menos de 75° de la pista puede ser solo el cuello: hay que sostenerlo 1,2 s en vez de 0,55 s | `anda-lab mejora mirada off` |
| `escala` | Usa la escala medida del motor (0,967) en la altura del suelo. **Apagada por defecto** | `anda-lab mejora escala on` |
| Separación | 33 cm en vez de 42 cm | `anda-lab separacion 36` |

Al arrancar: `--mejoras postura,rumbo`, `--mejoras ninguna`, `--separacion 36`. Con `start --original` (sin mejoras y a
42 cm) la salida del núcleo es **idéntica** a la de `d2ee535`: misma huella en 66 574 pasos de las 22 sesiones
(`e16_identidad.py`). `anda-lab volver` restaura entera la versión que hubiera en la placa antes de instalar.

## Resultado frente a `d2ee535`

| Medida (sesiones llanas) | Miguel | P02 | P03 | P04 | Todos |
|---|---|---|---|---|---|
| Patinaje mediano de las líneas, cm por metro andado | 20,8 → 3,8 | 21,6 → 7,0 | 8,7 → 0,6 | 8,5 → 0,1 | **18,1 → 4,2** |
| Patinaje, percentil 90 | 25,7 → 7,1 | 29,8 → 13 | 15,3 → 5,8 | 13,4 → 6,5 | **26,9 → 10,4** |
| Hueco hasta la primera fila, mediana (cm) | 12,4 → 11,1 | 16,5 → 11,4 | 29,2 → 9,2 | 22,7 → 22,7 | **22,4 → 11,7** |
| Hueco, percentil 90 (cm) | 40,8 → 30,3 | 29,6 → 15,2 | 33,3 → 22,4 | 27,9 → 25,6 | **38,1 → 26,7** |
| Primera fila, distancia mediana (m) | 0,14 → 0,15 | 0,55 → 0,36 | 1,07 → 0,81 | 0,8 → 0,66 | **0,77 → 0,46** |
| Realineaciones malas | 9 → 1 | 19 → 7 | 10 → 5 | 3 → 2 | **41 → 15** |
| Realineaciones acertadas | 28 → 27 | 41 → 38 | 22 → 19 | 12 → 14 | **103 → 98** |
| Error de rumbo andando, mediana (°) | 3,2 → 3,1 | 15,3 → 14,9 | 8 → 7,5 | 18,1 → 17 | **9,4 → 8,6** |

- **Patinaje:** cuánto avanzan las líneas con la persona en vez de quedarse en el suelo. Se mide contra la textura real del
  suelo en la cámara izquierda, en dos instantes separados ≥22 cm (`e3_temporal.py`). No usa la altura escrita.
- **Hueco:** distancia entre el borde inferior de la imagen y la primera fila, parado, 0,6–1,1 s después de aparecer.
- **Realineaciones malas:** la pista gira y después la persona camina por el rumbo anterior, o devuelve la cabeza.
- Sin cambios en pérdidas de seguimiento ni en la lógica que pone la pantalla en negro. El tiempo sin líneas sube de 14,1 a
  14,3 % por la espera de `rejilla`. Refases con líneas visibles: 0.
- **Coste:** 0,39 → 0,41 ms por paso del núcleo en el Mac (+3 %). Falta medirlo en la placa.

### Lo que aporta cada una (quitándola de la candidata, todos juntos)

| Configuración | Patinaje | Hueco mediano | Malas | Aciertos |
|---|---|---|---|---|
| d2ee535 | 18,1 | 22,4 cm | 41 | 103 |
| candidata | 4,2 | 11,7 cm | 15 | 98 |
| candidata a 42 cm | 4,2 | 11,7 cm | 15 | 98 |
| sin postura | 18,1 | 11,6 cm | 15 | 98 |
| sin rejilla | 4,2 | 18,9 cm | 15 | 98 |
| sin rumbo | 4,2 | 12,4 cm | 39 | 102 |
| sin mirada | 4,2 | 12,2 cm | 19 | 98 |
| con escala | 0,2 | 11,6 cm | 15 | 98 |

## Generalización

- **Postura, dejando fuera a cada persona:** la fuerza de la corrección se ajusta con las otras tres y se prueba en ella.
  Miguel 20,8 → 2,9; P02 21,6 → 5,9; P03 8,7 → 3,2; P04 8,5 → 2,5 cm/m. Los valores genéricos salieron de la caída de la
  cabeza del 14-dic (P02, P03 y P04), no de la medida de patinaje.
- **Altura mal escrita:** cada 5 cm de error en `--ojos` cambia el patinaje unos 3–4 cm/m. Merece la pena medirla bien.
- **Rumbo:** ajustado con Miguel y P02, comprobado con P03 y P04 (malas 13 → 7).
- **Grabaciones de 9–11 dic** (17 sesiones, otro motor de pose, giros casi continuos): **el rumbo no mejora ahí**. En el
  Mac, aciertos 108 → 128 y malas 14 → 19, la misma proporción; el error mediano pasa de 32,7° a 33,3°. En el UNO Q, malas
  20 → 19 y aciertos 36 → 32; el error mediano sube de 36° a 41°. La ventaja de `rumbo` solo está demostrada en las sesiones
  del 14-dic, que son las que usan el motor actual. Si al girar seguido se nota lento, es lo primero que hay que apagar.

## Descartado

| Idea | Por qué |
|---|---|
| Escala 0,967 por defecto | Mejora a Miguel y P02 (−3,8 → 0,2 y −7,0 → −2,9) y empeora a P03 y P04 (0,6 → 4,2 y 0,1 → 3,7) |
| Dejar de seguir la altura lenta de la cabeza | 9,2 cm/m, frente a 2,9 con postura (media de las cuatro personas) |
| Quitar la anticipación por mirada en pausa | Error >30° andando: 23 → 45 % del tiempo (Miguel y P02). Cuando después hubo marcha acertó 33 de 33 |
| Subir su umbral de 30° a 45° | Más tiempo con error >30° (23 → 26 %, Miguel y P02) |
| Mezclar cabeza y marcha en el rumbo | Igual de bueno y más sensible a miradas largas. Se quitó |
| Margen mayor bajo la primera fila, o sin espera | Menos apariciones con hueco ≤12 cm (25–42 % frente a 50 %; solo 12 apariciones) |

## Separación entre líneas

Ayer el suelo se dibujaba demasiado hondo, y por eso 42 cm se veían como **35 cm** (Miguel, P02) o **39 cm** (P03, P04).
Con el suelo corregido, 42 cm se verían a 39–42 cm: más lejos que ayer. Con **33 cm** se ven a 31–33 cm, un poco más
juntas que ayer y por debajo de los 42 que decía la configuración. Esa es la distancia en el suelo si la altura está bien; el motor mide
un 3 % corto, así que en la cinta métrica saldrán 32–34 cm.

Referencia externa: un estudio con 12 personas con párkinson midió un paso medio de 0,50 m y puso las guías al 115 % del paso de
cada una ([Gomez-Jordana y otros, 2018](https://www.frontiersin.org/journals/neurology/articles/10.3389/fneur.2018.00681/full)).
Con esa regla, 33 cm corresponde a un paso de unos 29 cm, es decir, corto. Es un punto de partida y no una recomendación clínica:
lo adecuado es ajustarla a cada persona. Conviene no bajar de ~28 cm sin que lo valore fisioterapia, porque unas guías más
cortas que el paso de la persona pueden acortarlo.

## Posición de los ojos

El punto que sigue el motor es, por construcción, el centro entre las dos cámaras. Los «13 mm a la izquierda» del informe del
14-dic eran un efecto de la base de cámaras reducida (57 mm / 0,82 ≈ 70 mm, la mitad de 141 mm): **no hay que corregir nada de lado**.
Quedan sin medir la distancia hacia atrás y hacia abajo. Con 30 mm atrás y 20 mm abajo, girar la cabeza 45° mueve las líneas
unos 23 mm, y la altura se equivoca unos 4 cm al mirar a 70° (3 cm por metro). Se activa con la medida real:
`anda-lab start --ojos-mm 0 -ABAJO ATRAS` (p. ej. `0 -20 30`); la corrección de postura se ajusta sola.

## Límites conocidos

- Miradas muy largas de lado mientras se anda (60° durante 3 s, simuladas): la pista se desvía >20° el 20 % del tiempo, frente al
  17 % de antes. Con vistazos de 45° y 1,5 s baja de 12,8 a 9,8 %, y las realineaciones de 387 a 171.
- Con 4 personas sanas no se puede afirmar nada sobre párkinson.
- En escaleras no hay mejora ni empeora de forma apreciable; siguen sin estar soportadas.
- P04 no gana nada en el hueco de la primera fila (22,7 → 22,7 cm).

## Prueba física (unos 12 minutos, gafas puestas)

1. Mide los ojos de pie, mirando al frente. Con regla: de la cámara frontal al ojo, hacia atrás y hacia abajo, en mm.
2. `worktrees/agent-claude-anda-lab-geometria/scripts/anda-lab instalar`. Guarda la versión que haya en la placa.
3. `anda-lab start --participante P01 --prueba geometria --ojos 1.62`. Quieto hasta que la terminal diga ANCLADO.
4. **Suelo:** mira una junta del piso junto a una línea y camina 3 m. ¿La línea se queda en la junta? Repite con
   `mejora postura off` y luego vuelve a `on`.
5. **Primera fila:** mira al frente 3 s y baja la vista. ¿Sale cerca? Repítelo 4 veces.
6. **Giros:** párate y mira a un lado un segundo: no debe moverse nada. Gira el cuerpo a un lado: debe seguirte.
7. **Separación:** prueba 33, 36 y 30 con `anda-lab separacion N`. Anota la preferida.
8. `anda-lab stop`. Si algo va mal: `anda-lab mejora NOMBRE off`, `start --original` o `anda-lab volver`.

## Reproducir

`research/anda_lab_geom/py.sh SCRIPT`: `banco.py` (fidelidad), `e3`–`e5` (suelo), `e6`–`e7` (rejilla), `e8`–`e10`, `e13` y `e14` (rumbo),
`e11_candidata.py --ablacion` (tabla final), `e15` (coste), `e16` (identidad) y `e17` (marcas sobre la imagen real). Datos y registros en
`Results/anda-lab-geometria-20261215/`.

## Primera ronda física (P02, 15-dic, 09:09)

Anclaje a ciegas, cuatro idas y vueltas alternando versiones, líneas a 36 cm. Se descarta todo desde el aviso final, cuando P02 se
quita las gafas, y la grabación de «cabeza» entera (cancelada, gafas en la mesa). Contra la textura real del piso:

| Tramos | Patinaje visto | p90 |
|---|---|---|
| `d2ee535` (2 rondas) | 22,6 cm/m | 25,9 |
| candidata (2 rondas) | 8,6 cm/m | 11,5 |

Al reproducir la sesión entera con cada versión sale lo mismo (22,0 y 7,9). Los 8 cm que quedan son de la altura: las cinco sesiones de
P02 piden 1,56–1,60 m y estaba puesta 1,68. Con 1,58, sacada de la primera sesión del 14-dic, queda en 0,5 cm/m al reproducir la del
15-dic, y baja de 6,5–8,1 a menos de 1 en las otras tres. **Altura efectiva** por persona: Miguel 1,57; P02 1,58; P03 1,57; P04 1,75.
Se saca de una sesión caminada con `research/anda_lab_geom/altura.py SESION` y se pasa con `--ojos`. No es la altura medida con cinta:
incluye la escala del motor y la postura al caminar.

Coste en la placa en esa sesión (2,7 min): latencia 17 ms, cálculo p95 27 ms, núcleo 73 % de un hilo, 66 °C como máximo. Igual que el 14-dic.

`mirada` pasa de 75° a 50°: la espera larga ya solo se aplica a vistazos cortos de ángulo. Error andando >30° el 14-dic: 26,4 → 25,1 %
(`d2ee535`: 24,4). Con vistazos simulados de 45° la pista se desvía el 9,2 % del tiempo (antes 9,8; `d2ee535`: 12,8). Con los de 60° y 3 s
sigue peor que `d2ee535` (19,4 frente a 16,6).

## Segunda ronda física (Miguel, 15-dic, 11:10) y movimiento lateral

Sesión `completa`, 36 cm, `--ojos 1.57`, en un pasillo: **no hay sitio para dar pasos a los lados**, así que se descartan los tramos
«giro» con pasos y `guia.py` ahora los pide sin avanzar. Opinión: el anclaje vertical está logrado, prefiere la primera opción de
separación (33 cm) y queda un movimiento de las líneas a izquierda y derecha.

- Patinaje visto: `d2ee535` 12,6 cm/m (una ronda, 8 medidas); candidata 0,0–3,3 cm/m en las tres caminatas finales (44 medidas) y +5,5
  en la primera (4 medidas, solo 0,45 m andados). Altura efectiva 1,54 m (dispersión 4 cm) frente a 1,57 puesta.
- Placa: latencia 17 ms, cálculo p95 25 ms, 66 °C de mediana y 70 °C como máximo en 6 min.

Qué se ha medido sobre el movimiento lateral:

| Causa posible | Medida | Conclusión |
|---|---|---|
| La pose del motor se mueve de lado respecto al piso (`e24`) | resto de 0,2 cm en 0,5 s y 0,5 cm en 1 s; sin relación con guiñada ni ladeo | no es |
| Filas vecinas descentradas entre sí (`e23`) | menos de 2 cm en rectas | no es |
| Predicción distinta del retraso real (`e27`) | 10 ms de desfase: p90 0,8 cm de lado y 1,0 de frente | no basta sola |
| La pista no apunta exactamente por donde se camina (`e25`) | 0,6–7,4°; hasta 15–19 cm de corrimiento respecto a la persona en 2–2,7 m | posible: la línea sigue fija en el piso |
| Giro o guiñada de la pantalla respecto al motor, y posición del ojo | nunca medidos (puestos a 0) | pendiente: `guia.py lateral` |

Se probó centrar en la trayectoria las filas que aún no se han visto y **se descartó**: con extrapolación empeora (P02 4,9 → 8,2 cm de
mediana) y sin ella apenas gana (9,8 → 8,5 cm en todas las sesiones), con escalones de 8 cm entre filas vecinas en el p95.

`guia.py lateral` (unos 2 min, pasillo, una sola versión) separa balanceo del cuerpo, giro de cabeza, ladeo y marcha recta.

## Pruebas de pasillo con P02 (15-dic, 11:44 y 14:26)

Causa del movimiento al girar, mejoras `quieto` y `firme` (apagadas por defecto) y límites: [ANDA_LAB_INFORME_PASILLO.md](ANDA_LAB_INFORME_PASILLO.md).

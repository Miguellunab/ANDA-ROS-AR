# ANDA LAB: pruebas de pasillo con P02 (15-dic-2026)

Para Miguel. Dos pruebas con P02 en el pasillo, las líneas a 33 cm y 1,58 m de altura de ojos.

## En resumen

1. **Las líneas que se mueven al girar:** causa encontrada. El programa las volvía a orientar con solo girar la cabeza. Hay corrección
   («quieto») y funciona al reproducir las grabaciones, pero la segunda prueba no llegó a demostrarla con gafas.
2. **Las líneas que se van en diagonal:** mejorado en parte con «firme». No está resuelto.
3. **En el Arduino las dos correcciones están instaladas y apagadas.** Arranca con el mismo comportamiento que ya validaste.
4. **Falta la opinión de P02** de las dos pruebas.

## 1. Al girar hacia los lados

En la primera prueba (11:44), con el cuerpo quieto, girar o ladear la cabeza reorientó las líneas 6 veces, hasta 78° cada vez. No es que
resbalen: comparado con la textura del piso, el seguimiento falla unos 0,2 cm de lado cada medio segundo (medido en tu ronda de las
11:10). Influye mirar casi a los pies (70–80° hacia abajo): ahí un giro o ladeo pequeño de cabeza se lee como un giro grande.

**Corrección «quieto»:** parado, girar la cabeza menos de 75° no cambia las líneas. Cambian con un giro mayor o con el primer paso hacia
ese lado.

| Reproduciendo las grabaciones | Validada | Con «quieto» |
|---|---|---|
| Reorientaciones al mover solo la cabeza, P02 11:44 | 6 | 0 |
| Igual, tu ronda de las 11:10 | 1 | 0 |
| Igual, P02 14:26 | 0 | 0 |
| Líneas muy desviadas (>30°) al andar, sesiones del 14-dic | 25,0 % | 28,3 % |
| Líneas en diagonal y visibles en las medias vueltas, P02 11:44 | 14,0 s | 18,2 s |

Las dos últimas filas son el coste: a veces tarda más en seguir un giro de verdad.

## 2. La diagonal

Aparece sobre todo en la media vuelta: el programa fija una dirección a mitad del giro (unos 100° en vez de 180°) y la corrige uno o dos
segundos después, con las líneas a la vista. Ocurrió en las dos rondas de la prueba de las 14:26, de distinta forma.

**Corrección «firme»:** pide 0,6 s de evidencia en vez de 0,25 antes de cambiar de dirección al andar.

| Reproduciendo las grabaciones | Validada | Con «firme» |
|---|---|---|
| Cambios de dirección equivocados andando recto (14 y 15-dic) | 5 | 1 |
| Líneas en diagonal y visibles en las medias vueltas, P02 14:26 | 2,5 s | 1,4 s |
| Igual, P02 11:44 | 14,0 s | 13,8 s |
| Líneas muy desviadas (>30°) al andar, 14-dic | 25,0 % | 25,1 % |

**Sin resolver:** en varias pasadas las líneas quedaron torcidas 4–9° respecto al camino. La dirección sale de la cabeza al terminar la
vuelta, y la cabeza no siempre apunta al fondo del pasillo.

## 3. La comparación a ciegas (14:26)

Dos rondas iguales, una con las correcciones y otra sin ellas. **No hubo diferencia clara:** en ambas la desviación mediana andando fue de
4–5° y ninguna reorientó las líneas al mover la cabeza. Los giros de cabeza de P02 fueron más cortos que por la mañana y en una ronda se
perdió el seguimiento justo en ese momento. Por eso «quieto» sigue sin validar. El orden está en
`fisicas/2026-12-15_14-26-31_P02_quieto.clave.json`; no lo mires antes de que P02 diga cuál prefirió.

## 4. Otro problema: las líneas desaparecen

En las tres pruebas completas de pasillo, las líneas estuvieron ocultas cerca del 10 % del tiempo por falta de seguimiento: 35 s de 364,
29 de 266 y 20 de 217. Casi siempre salta la protección que cree que las cámaras están tapadas, a menudo al dar la vuelta en los extremos.
Es un comportamiento seguro (pantalla negra), pero para la demostración puede molestar más que la diagonal. Falta saber por qué salta.

## Qué probé y descarté

- Centrar las filas lejanas en la trayectoria: casi no mejora y crea escalones entre líneas.
- Recordar el eje del pasillo: no reduce la desviación en las pasadas y empeora las peores (de 8,6° a 12,6°).

## Arduino

Segunda prueba: 17 ms de latencia, 27 ms de cálculo (p95) y 69 °C como máximo. Igual que antes.

## Qué recomiendo

1. Encender **«firme»** para la demostración: ayuda y casi no cuesta.
2. Dejar **«quieto»** apagado hasta una prueba en la que se gire la cabeza a propósito más de 45° y se sostenga dos segundos.
3. Después, investigar la protección que oculta las líneas.

Para arrancar con «firme» sin reinstalar:

    ssh anda-unoq '~/ANDA-LAB/anda-lab start --participante Miguel --prueba firme --ojos 1.57 --mejoras postura,rejilla,rumbo,mirada,firme'

Versiones: instalada `33e2265`; la validada `9e8a725` está en `~/ANDA-LAB/validada-9e8a725`; `anda-lab volver` restaura `d2ee535`.
La grabación de las 14:22 quedó cortada y no se usó. Las de P02 están en el Mac, sin subir a Drive.
Guiones: `e28` (diagonal), `e29` y `e31` (cabeza y pasos), `e30` y `e32` (comparación en pasillo), en `research/anda_lab_geom/`.

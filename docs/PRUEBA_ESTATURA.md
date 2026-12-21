# Prueba por estatura: ¿las líneas salen lejos o el área proyectable queda lejos?

    ./anda-estatura P06                      usa el perfil guardado (pregunta la estatura si es nuevo)
    ./anda-estatura P07 --estatura 158       90 s por defecto; --duracion 120 para cambiarlo

Igual que `anda-probar` (misma versión `cb26949`, metrónomo, datos en `pruebas-oficina/` y Drive) con un **marco naranja** en el último
píxel de los cuatro bordes de la imagen. El marco va fijo a la cabeza y se ve aunque no haya líneas ni seguimiento: marco vacío = cabeza
poco inclinada (las líneas salen desde 42°). Es solo para esta prueba; la versión normal sigue en negro sin líneas.

Durante la toma: `c` quita y pone el marco, `+`/`-` separan o juntan las líneas de 3 en 3 cm, `m` incidente, `r` recentrar, `q` terminar.

## Qué hace la persona

1. Quieta, mirando al suelo, hasta «Anclado». Mira el piso **como lo haría al caminar**, sin que nadie le diga cuánto agacharse.
2. Dice dónde ve la primera línea dentro del marco. Camina ida y vuelta.
3. Parada, agacha más la cabeza: ¿se acercan el marco y las líneas?
4. Al final, seis preguntas en la terminal (Enter = saltar) y un comentario.

## Cómo leerlo

| Primera línea | Borde de abajo del marco | Conclusión |
|---|---|---|
| pegada al borde | lejos de los pies | límite de las gafas: solo se acerca agachando más la cabeza |
| separada del borde | cerca | el programa las pone lejos: se corrige en código |
| pegada | cerca, y aun así «lejos» | revisar altura configurada, separación u óptica |

Cada toma guarda `feedback-<sesión>.txt` (respuestas) y `vista.json` (inclinación, distancia de los bordes y de la primera línea). Para tomas
anteriores: `tools/prueba_estatura/vista.py SESION`. Las distancias son desde la cabeza, no desde los pies, y en el suelo que usa ANDA.

## Lo que ya dicen las tomas del 16-dic (una por persona; P01, cuatro)

| | Estatura | Ojos puestos | Ojos efectivos | Cabeza | Borde de abajo | Primera línea |
|---|---|---|---|---|---|---|
| P06 | 157 | 1,50 | 1,45 | 53° | 0,62 m | 0,72 m |
| P01 | 168 | 1,63 | 1,55–1,59 | 68–73° | 0,11–0,21 m | 0,18–0,30 m |
| P02 | 174 | 1,67 | 1,56 | 74° | 0,07 m | 0,12 m |
| P04 | 194 | 1,87 | 1,71 | 71° | 0,16 m | 0,25 m |

La primera línea sale siempre a un 6–11 % del borde de abajo: el programa ya usa lo más cercano que cabe. P06 la tuvo lejos porque inclinó
menos la cabeza. «Estatura − 7 cm» da una altura mayor que la efectiva en todos, y en P04 por 16 cm. Con la altura de más, las líneas
avanzan con la persona al caminar (unos 9 cm por metro en P04): puede sentirse como que nunca se alcanzan. Es una hipótesis, por eso se
pregunta si se quedan quietas. La separación es fija, 33 cm, para todas las estaturas.

## Cómo está hecho

`--frame` y `{"cmd":"frame","on":bool}` en `anda_ar_linux.cpp`. La primera vez se compila en `~/anda-estatura` de la placa; `~/ANDA-LAB`
no se modifica y el lanzador es copia exacta del instalado cambiando solo la app. Si la fuente instalada cambia, se niega a arrancar.

Comprobado: compilado en la placa, imagen capturada (marco en los cuatro bordes), encendido y apagado en marcha, y el comando completo con
una placa simulada. **Sin probar: con las gafas.**

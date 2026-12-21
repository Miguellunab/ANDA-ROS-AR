# Pruebas de oficina: dos comandos

Desde `/Volumes/HumanDev/ANDA`, con la placa encendida (mismo Wi-Fi) y las gafas conectadas.

```bash
./anda-probar      # con toma de datos
```

```bash
./anda-libre       # uso libre / caminata, también con toma de datos, sin duración fija
```

```bash
./anda-demo        # solo usar ANDA, no se guarda nada
```

Los tres preguntan «¿Quién eres?». Se escribe `P03` (o `p3`; Miguel es `P01`). Cada perfil guarda en el Mac
(`pruebas-oficina/P05/perfil.txt`) el nombre (solo para saber luego quién era cada código) y la estatura. Si falta alguno de
los dos, lo pregunta; una vez guardados no se vuelve a pedir. `c` en la confirmación permite corregirlos.
`anda-probar` pide además el nombre de la prueba y la duración (Enter = `marcha-pasillo`, 60 s).

`anda-libre` graba igual que `anda-probar` (sensores, imágenes, pose) pero sin duración fija: termina con Enter o `q`.
Tiene un máximo de 10 min (`--minutos N`, menos si la placa no tiene espacio libre).

Durante la toma: `m` marca un incidente, `r` recentra, `q` termina antes. En la demo: `r` y Enter/`q`.
La voz del Mac avisa «Anclado», «Fin de la prueba. Detente» y «Datos guardados».

Atajos opcionales: `./anda-probar P05 --nombre Ana --estatura 172 --prueba marcha-pasillo --duracion 90`.

## Apoyo

```bash
./anda-probar perfiles    # lista de perfiles
./anda-probar estado      # placa, gafas, espacio, pendientes
./anda-probar subir       # al final del día: copia lo pendiente al Mac y sube a Drive esperando
./anda-probar stop        # si algo quedó en marcha
```

## Qué hace por dentro

`anda-probar`: arranca `anda-lab start --sin-subir`, con temporizador de seguridad en la placa; al terminar copia la sesión
al Mac, verifica los hashes y lanza la subida a Drive en segundo plano. `anda-demo` usa `--sin-grabar` y borra la carpeta
vacía que crea ANDA LAB. Ninguno modifica la instalación de la placa.

Estructura de datos y reglas de versión: `pruebas-oficina/LEEME.md`. Código: `scripts/anda-oficina`.

## Metrónomo

Los tres comandos suenan con un metrónomo **fijo**, timbre **Madera**, **50 BPM**, a partir del momento en que dice ANCLADO.
`--bpm N` lo cambia (30–240) y `--sin-audio` lo apaga. El valor por defecto está en `BPM_FIJO` de `scripts/anda-oficina`.

- Usa el audio validado de `~/anda-audio-dp24` (S24_LE, ganancia 0,68 con rampa; volumen físico de las gafas aparte). Se copia
  con comprobación de huellas a `~/anda-oficina-audio/`, carpeta propia; no se toca `~/ANDA-LAB` ni `~/anda-audio-dp24`.
- Para sonar por DP hay que arrancar la app con el modo de vídeo C (`cta.so`). Por eso con audio se usa `anda-lab-audio`, una copia
  exacta de `~/ANDA-LAB/anda-lab` cambiando solo la app nativa; se regenera sola si `anda-lab` cambia. Con `--sin-audio` se usa el
  `anda-lab` normal.
- Cada sesión guarda `audio.txt` (fijo/50/madera, o `ninguno`/`fallo`) y el índice tiene la columna `metronomo`.
- **Sin validar físicamente:** Codex probó este audio con Lite y sin grabador (5 min). Falta confirmar que con la grabación de
  sensores no hay apagones ni cortes. Si los hay, usar `--sin-audio` y avisar.
- `./anda-probar audio` instala/comprueba lo necesario en la placa sin arrancar nada.

## Metrónomo adaptativo (pendiente)

Ya existe en el repositorio (v0.3.4, Mac): `gait_cadence.py` (pasos y cadencia a 60 Hz desde la pose), `adaptive_metronome.py`
(controlador con tope de +10 % sobre la cadencia base, pasos de 0,8 BPM, modos fijo/auto_fijo/adaptativo),
`eval_adaptive_metronome.py` (evaluación offline con sesiones) y `test_v034_adaptive_metronome.py`. No está conectado a ANDA LAB
ni al audio de la placa: haría falta alimentar la cadencia desde la pose de `lab_run` y cambiar el BPM del reproductor en vivo.

## Auditoría A/B del audio

Desde que se añadió el audio cambian tres cosas a la vez: el ajuste de volumen (usa el SDK de las gafas antes de arrancar), el modo
de vídeo C (`cta.so`) y el sonido del metrónomo. Para saber cuál afecta a las líneas:

```bash
./anda-probar auditoria            # sin-audio, completo, sin-audio, completo (4 tomas de 60 s)
./anda-probar auditoria --completa # añade solo-volumen y volumen+modoC (8 tomas)
./anda-probar comparar P01         # tabla por sesión y por condición
```

Condiciones: `sin-audio` = como antes del metrónomo (`anda-lab` normal, sin tocar volumen); `solo-volumen`; `volumen+modoC`
(modo de vídeo C sin sonido); `completo` = lo actual. Cada toma guarda `audio.txt` con la condición y el índice la incluye.
Misma persona, mismo sitio y mismo recorrido en todas. `comparar` lee `informe.txt`: tiempo de anclaje, segundos sin líneas y su
causa, pérdidas del motor, CPU, temperatura y latencia.

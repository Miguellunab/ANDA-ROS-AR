# ANDA LAB (UNO Q + VITURE, marcha con líneas y grabación)

Primera versión para pruebas de marcha, del 14 de diciembre de 2026. Rama `agent/claude/anda-lab`, sobre `77948cd`
(ancla Lite aprobada). **No está validada caminando ni es un producto clínico.** Probarla con alguien al lado, en suelo
plano y despejado.

## Primera prueba

En el Mac, desde `/Volumes/HumanDev/ANDA`, con la placa encendida (batería) en el mismo Wi-Fi o por Tailscale.

```bash
./anda-lab start --participante P01 --prueba "marcha 10 m" --ojos 1.62
```

`--participante` y `--prueba` dan nombre a la carpeta: `2026-12-17_09-05-07_P01_marcha-10-m` (fecha y hora de
Colombia; acentos y espacios se simplifican). No se recuerdan entre sesiones; si faltan, queda
`sin-participante_marcha`. Usa códigos (P01) en vez de nombres reales: la unidad de Drive es compartida.

`--ojos` es la altura real de tus ojos de pie, en metros. Se recuerda para la siguiente vez. Mídela: de ella depende
que las líneas queden en el suelo y no parezcan moverse contigo.

1. Ponte las gafas **antes** de `start` o justo después. Ponte de pie.
2. De pie, mira al suelo hacia donde vas a caminar y quédate quieto. No hace falta ningún gesto. `start` espera y
   escribe `ANCLADO` (unos 15–20 s desde que arranca), o dice qué falta. El rumbo se toma de hacia dónde miras.
3. Mira al suelo (unos 42° o más) para ver las líneas. Al levantar la vista se ocultan, como en v0.3.6.
   Con `--siempre` se ven sin esa condición.
4. Camina. Pantalla negra significa que no hay seguimiento fiable: para y espera.

```bash
./anda-lab marca        # anota "aquí pasó algo" (repetible)
./anda-lab recentrar    # vuelve a anclar hacia donde miras; sin anclar, fuerza el anclaje (solo exige quietud)
./anda-lab estado
./anda-lab stop         # detiene, muestra el informe y sube a Drive
./anda-lab subir        # reintenta todo lo que siga en la placa
./anda-lab subidas      # qué se subió y qué falta
```

## Si no aparecen las líneas

`start`, `estado`, `lab.log`, `lines.jsonl` (campo `lab`) e `informe` dicen el motivo:

| Motivo | Qué hacer |
|---|---|
| `sin pose válida del motor` | Esperar; comprobar que las cámaras no estén tapadas |
| `espera inicial` / `comprobando...` | Esperar quieto |
| `en movimiento (cm, °)` | Quedarse quieto 2 s |
| `las gafas parecen apoyadas (giro X°)` | Ponérselas; si ya están puestas, `./anda-lab recentrar` |
| `mirada N° abajo` | Mirar más abajo (≥42°) o `--siempre` |
| `ninguna línea en el campo de las gafas` | `./anda-lab recentrar` mirando al frente |
| `líneas en pantalla` y no se ven | El núcleo las envía: el fallo está en la app o la óptica |

«Gafas puestas» se comprueba con el micro-movimiento de la cabeza: la orientación debe variar al menos 0,18° en cada
bloque de 2 s de los últimos 6 s. Medido el 14-dic: en la mesa, mediana 0,09° y máximo 0,16° (giróscopo, 45 s; el
motor además no llegó a inicializar); en la cabeza y quieto, mínimo 0,20° y mediana 0,85°. Antes se exigía girar 20°
o moverse 15 cm, y por eso las dos primeras pruebas no anclaron nunca. Umbral medido con una persona y una mesa.

## Subida a Google Drive

La sesión se graba siempre en la placa. Al terminar (con `stop` o si la app se cierra sola) se sube a
`8.MUESTRAS_Anda_AR/Miguel/<sesión>/` con rclone, usando el remoto `ANDA_VIDEOS:` que ya estaba configurado.

1. Se escribe `SHA256SUMS` y se copia la carpeta.
2. `rclone check` compara tamaño y MD5 de cada archivo local con Drive.
3. Solo si todo coincide se borra de la placa. Queda un recibo en `~/ANDA-LAB/subidas/<sesión>/` (datos, informe,
   `SHA256SUMS`, `subida.json`).

Si falta internet o algo falla, la sesión queda entera en `sesiones/`. No hay temporizador ni reintentos solos:
se reintenta con `./anda-lab subir` o al terminar la siguiente sesión. Si la placa se apagó a media prueba, igual.

**No coincide con las pruebas.** La subida empieza cuando ya no corre ningún proceso de ANDA LAB. Si haces `start`
mientras sube, se detiene y se retoma al final de esa prueba. Para no subir: `start ... --sin-subir`.

**Tarda.** En el Wi-Fi del 14-dic los archivos grandes subieron a 340–410 KiB/s: 6 minutos de grabación (~360 MB)
serían unos 15–20 min (estimado, no medido con una toma real). Se puede cortar el SSH (Ctrl-C) y sigue en la
placa; `./anda-lab estado` muestra el avance. No apagues la placa hasta ver «Verificada en Drive».

Una sesión ya subida no está en la placa: descárgala de Drive (`sha256sum -c SHA256SUMS` la comprueba). `bajar`
solo sirve para las que siguen en la placa (`--sin-subir` o sin internet).

El destino y la zona horaria están en `~/ANDA-LAB/lab.env` (`DRIVE_DEST`, `ZONA`). No se modifica `rclone.conf`,
el montaje `~/GoogleDrive` ni la Grabadora ANDA, que sigue guardando en `Muestras/Sebastian`. Su temporizador
(`anda-grabadora-sync`) corre cada ~20 s y consume ~0,3 s de CPU cada vez (≈1 % de un núcleo), también durante las
pruebas de ANDA LAB; tenlo en cuenta al comparar CPU.

La sesión corre como servicio de usuario en la placa: si se corta el Wi-Fi sigue caminando y grabando. Para
detenerla hay que recuperar la red. No arranca sola al encender.

## Qué hace ante una pérdida

| Situación | Comportamiento |
|---|---|
| Motor sin pose válida, pose atrasada ≥150 ms, cámaras tapadas | negro |
| Vuelve el seguimiento | sigue negro ~1,2 s (estabilidad), re-ancla delante con el mismo suelo y rumbo según v0.3.6 |
| Pérdida ≥0,35 s o mundo nuevo del motor | además cambia el marco de referencia de la app |
| Salto de la pose sin aviso (>0,12–0,14 m entre muestras) | negro y re-anclaje |

## Qué se graba

Una carpeta por sesión en `~/ANDA-LAB/sesiones/`. Todos los `mono_ns` y `sent_ns` son `CLOCK_MONOTONIC`;
`t` / `t_ns` es el reloj del sensor.

| Archivo | Contenido |
|---|---|
| `sensores_N.bin` | IMU a 1 kHz exacta y estéreo 640×480 en JPEG 75 (~12 fps), protocolo de `stream.h` |
| `motor.jsonl` | poses a 200 Hz, validez, confianza (`cf`), época, relocalizaciones, reinicios, estado |
| `lines.jsonl` | líneas, suelo, estado y motivo, cada vez que cambian |
| `core_N/` | `poses.jsonl` (app, 30 Hz), `states.jsonl`, `events.jsonl` |
| `system.jsonl` | cada segundo: CPU por proceso, temperatura, frecuencia, memoria, disco, latencias |
| `app.log`, `app.out`, `lab.log`, `meta.json`, `informe.txt` | registros y resumen |
| `sesion.json`, `config/` | participante, prueba, hora, versión, altura de ojos; perfiles y ajustes usados |
| `SHA256SUMS` | se genera al subir |

Las cámaras grabadas son el par estéreo (las que usa el VIO); la cámara central a color no se graba.

`./anda-lab pausar` / `grabar` detiene y reanuda `sensores_N.bin` y `core_N/`; `motor.jsonl`, `lines.jsonl` y
`system.jsonl` siguen. `start --sin-grabar` arranca en pausa.

**Espacio.** Unos 1 MB/s de imágenes. Con los ~590 MB libres del 14-dic caben del orden de 6 minutos de imágenes;
por debajo de 150 MB libres se deja de guardar imágenes (la IMU y lo demás siguen) y por debajo de 60 MB se deja
de escribir sensores. Entre pruebas largas, deja terminar la subida (o `bajar --borrar`).

## Reproducir un fallo

En la placa (el motor es ARM64), sin gafas:

```bash
cd ~/ANDA-LAB && source lab.env
export PYTHONPATH=$PWD/app/src/anda_ar_v03
$PYTHON_BIN -m anda_ar_v03.lab_replay stream sesiones/SESION/sensores_1.bin \
  | $ENGINE $CONFIG backend=1 reloc=1 reloc_v3=1 keep_map=1 mask=1 reloc_rinf=30 sync=1 lite_noise=5 > /tmp/replay.jsonl
```

Verificado con una toma de 44 s: las 44 170 muestras de IMU y los 552 pares llegaron a la grabación; la trayectoria
reproducida desde el JPEG difirió de la original 0,8 cm de mediana y 3,3 cm como máximo. Una grabación que empieza
a mitad de sesión (tras `pausar`) arranca el motor de cero y no reproduce su estado anterior.

## Consumo medido en el UNO Q (100 % = un núcleo, de 4)

| Proceso | CPU |
|---|---:|
| App de las gafas | 70–83 % |
| Motor Lite | 40–60 % |
| Núcleo de líneas | 28 % sin líneas, 64 % con líneas a la vista |
| Grabador + derivación | 17 % + 8 % |

Temperatura de 65 a 70 °C en reposo sobre la mesa. Latencia pose→pantalla mediana 24–28 ms (no incluye la óptica).
No se midió consumo eléctrico: la placa no expone batería ni corriente.

## Instalación y cambios

`./anda-lab instalar` copia este árbol a `~/ANDA-LAB/app`, compila en `~/ANDA-LAB/bin`, copia el perfil `cfg82`
aprobado y escribe `~/ANDA-LAB/SHA256SUMS`. Solo lee de `~/ANDA-UNOQ` (SDK y Python), `~/ANDA-UNOQ-vio` (motor) y
`~/ANDA-anclas-lite` (perfil). No modifica ninguna.

- `native/anda_lab_tap/anda_tap.cpp`: deriva la entrada del motor hacia el grabador sin tocar el VIO.
- `src/anda_ar_v03/anda_ar_v03/lab_{run,record,replay}.py`: supervisor, grabador y reproducción.
- `src/anda_ar_v03/anda_ar_v03/lab_upload.py`: nombres de sesión y subida verificada.
- `anda_ar_linux.cpp`: con Lite, al perder seguimiento se descarta la escena dibujada y se anota en `app.log`;
  `g_lite` sale del bloque del SDK, lo que arregla la compilación sin SDK.
- Ajustes del VIO, óptica y parámetros de líneas: sin cambios. Única diferencia de uso: la altura de ojos es la real
  y no la compensación 2,15 m del perfil v0.3.6, que se validó con Carina.

## Pendiente

- Una toma con las gafas conectadas que pase por `stop` y la subida. La subida se probó el 14-dic en la placa con
  la app simulada (`--mock`) y sensores sintéticos: copia verificada, sin conexión y reintento.
- Primera marcha real y primer anclaje con las gafas puestas. Lo probado en placa usó poses reproducidas; con las
  gafas apoyadas en una mesa, ni este binario ni el aprobado llegan a inicializar.
- Calibración de fábrica y óptica por ojo (ver `research/anda_vio/unoq/ANCLAS-14.md`).

## Primera marcha con líneas (14-dic, pasillo de ~1,5 m con muchos giros)

Sesión `2026-12-14_10-32-13_Miguel_verificacion-anclaje`: anclaje a los 15 s, líneas enviadas 41 s, ~12,6 m de
recorrido, una pérdida del motor de 0,34 s. En las gafas: líneas estables, bien ancladas, se reponen bien y nunca
aparecieron donde no debían. Es una sola toma con una persona.

Mejoras pendientes (**propuestas, sin aplicar**):

1. **Primera aparición lenta.** De los 15 s, ~3 son hasta tener pose y el resto la espera fija de 12 s.
   Propuesta: probar `start ... --espera 6` (opción ya existente, sin tocar código). El mínimo práctico son unos
   8–9 s por los 6 s que pide la comprobación de gafas puestas. Riesgo: anclar antes de que la persona esté lista.
2. **Retardo tras los giros.** En un medio giro las líneas tardaron ~1–2 s en volver delante (registro
   `LINES_OUT/IN_GLASSES_FOV` y `TRACK_ANTICIPATED_GAZE`): el rumbo de marcha (`gait_cycle`) espera a ver pasos en
   la nueva dirección. Propuesta: en pasillo, recordar el eje del pasillo y ofrecer el rumbo contrario en cuanto la
   cabeza confirme el medio giro. Comparar antes en reproducción con las grabaciones (`heading_replay`), incluido
   que no aparezcan líneas al solo mirar atrás.

Para vigilar, no percibido en la toma: el registro de recuperación anotó el suelo en −1,75 m frente a −1,62 m al
anclar, unos 13 cm de deriva vertical en 40 s de marcha.

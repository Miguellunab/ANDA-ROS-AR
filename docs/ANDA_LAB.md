# ANDA LAB (UNO Q + VITURE, marcha con líneas y grabación)

Primera versión para pruebas de marcha, del 14 de diciembre de 2026. Rama `agent/claude/anda-lab`, sobre `77948cd`
(ancla Lite aprobada). **No está validada caminando ni es un producto clínico.** Probarla con alguien al lado, en suelo
plano y despejado.

## Primera prueba

En el Mac, desde `/Volumes/HumanDev/ANDA`, con la placa encendida (batería) en el mismo Wi-Fi o por Tailscale.

```bash
./anda-lab start --ojos 1.62
```

`--ojos` es la altura real de tus ojos de pie, en metros. Se recuerda para la siguiente vez. Mídela: de ella depende
que las líneas queden en el suelo y no parezcan moverse contigo.

1. Ponte las gafas **antes** de `start` o justo después. Ponte de pie.
2. Mira a la izquierda, vuelve al frente hacia donde vas a caminar y quédate quieto. El anclaje ocurre pasados 12 s
   desde que hay seguimiento, con 2 s de quietud.
3. Mira al suelo (unos 42° o más) para ver las líneas. Al levantar la vista se ocultan, como en v0.3.6.
   Con `--siempre` se ven sin esa condición.
4. Camina. Pantalla negra significa que no hay seguimiento fiable: para y espera.

```bash
./anda-lab marca        # anota "aquí pasó algo" (repetible)
./anda-lab recentrar    # vuelve a anclar hacia donde miras, si las líneas quedaron mal
./anda-lab estado
./anda-lab stop         # detiene y muestra el informe
./anda-lab bajar        # copia a ANDA-LAB-Recordings/ y verifica (--borrar libera la placa)
```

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

`./anda-lab pausar` / `grabar` detiene y reanuda `sensores_N.bin` y `core_N/`; `motor.jsonl`, `lines.jsonl` y
`system.jsonl` siguen. `start --sin-grabar` arranca en pausa.

**Espacio.** Unos 1 MB/s de imágenes. Con los ~590 MB libres del 14-dic caben del orden de 6 minutos de imágenes;
por debajo de 150 MB libres se deja de guardar imágenes (la IMU y lo demás siguen) y por debajo de 60 MB se deja
de escribir sensores. Baja con `--borrar` entre pruebas largas.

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
- `anda_ar_linux.cpp`: con Lite, al perder seguimiento se descarta la escena dibujada y se anota en `app.log`;
  `g_lite` sale del bloque del SDK, lo que arregla la compilación sin SDK.
- Ajustes del VIO, óptica y parámetros de líneas: sin cambios. Única diferencia de uso: la altura de ojos es la real
  y no la compensación 2,15 m del perfil v0.3.6, que se validó con Carina.

## Pendiente

- Primera marcha real y primer anclaje con las gafas puestas. Lo probado en placa usó poses reproducidas; con las
  gafas apoyadas en una mesa, ni este binario ni el aprobado llegan a inicializar.
- Calibración de fábrica y óptica por ojo (ver `research/anda_vio/unoq/ANCLAS-14.md`).

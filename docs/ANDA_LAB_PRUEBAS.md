# ANDA LAB: pruebas con participantes

Estado al 14 de diciembre de 2026. **Prototipo de investigación, no es un producto clínico.** Siempre con alguien al
lado, en suelo plano y despejado. Si las líneas se apagan, la persona se detiene.

## Versión de referencia

Todos prueban la misma: commit `79472a3` (`agent/claude/anda-lab-rapido`). El código instalado en la placa es
`d2ee535`; los commits posteriores solo añaden documentación. `anda-prueba` comprueba antes de cada toma que los 154
archivos de la placa (código, binarios y calibración `cfg82`) coinciden con `research/anda_lab/referencia/SHA256SUMS`.
El motor VIO (`anda_engine`) no tiene huella registrada: se guarda con `respaldar`.

Durante las evaluaciones: no usar `anda-lab instalar`, `anda-lab prediccion` ni `--espera`, `--suavizado`, `--siempre`.

## Antes de la primera persona

Desde `/Volumes/HumanDev/ANDA`, con la placa encendida (batería), en el mismo Wi-Fi, y las gafas conectadas.

```bash
./anda-prueba verificar
```

```bash
./anda-prueba respaldar
```

## Cada persona

Mide la altura real de sus ojos, de pie (metros). Usa un código (P01, P02…), no el nombre.

```bash
./anda-prueba start P01 1.62 "marcha pasillo" 60
```

```bash
./anda-prueba start P01 1.62 "marcha pasillo" 120
```

1. Gafas puestas, de pie, mirando al suelo hacia donde va a caminar, quieta hasta `ANCLADO` (unos 5 s). El Mac dice
   «Comienza» y ahí empieza a contar la duración.
2. Mirar abajo (≥42°) para ver las líneas. Pantalla negra: parar y esperar.
3. En la misma terminal: `m` marca un incidente, `r` recentra, `q` o Ctrl-C termina antes.
4. Al terminar se imprime el informe. La sesión queda en la placa.

Desde otra terminal:

```bash
./anda-prueba marca
```

```bash
./anda-prueba stop
```

Si se corta el Wi-Fi, la placa detiene la toma sola al cumplirse el tiempo. No la mezcles con `anda-lab start/stop`
a mano: puede quedar armado el temporizador de la toma anterior.

## Resultados y Drive

```bash
./anda-prueba resultados
```

```bash
./anda-prueba subir
```

`subir` copia a `8.MUESTRAS_Anda_AR/Miguel/<fecha_hora_código_prueba>/`, verifica tamaño y MD5 de cada archivo y solo
entonces borra de la placa. Si falla, la sesión se conserva. Es lenta (~340–410 KiB/s medidos): una toma de 120 s
tarda del orden de 5–7 min. Hazlo al final o en un descanso; no apagues la placa hasta «Verificada en Drive».

Espacio: el 14-dic había ~590 MB libres, unas 3–4 tomas de 120 s o 6 de 60 s sin subir. `start` se niega si no cabe.

## Protecciones

| Situación | Comportamiento |
|---|---|
| Sin pose válida, pose atrasada o cámaras tapadas | pantalla negra |
| Salto de la pose sin aviso | negro y re-anclaje |
| Gafas apoyadas en una mesa | no ancla |
| Tiempo cumplido o Wi-Fi caído | temporizador en la placa ejecuta `stop` |
| Poco disco | `start` se niega; en toma, deja de grabar imágenes antes de llenarse |

Limitaciones conocidas: escala 0,967 (las líneas se adelantan ~3 cm por metro), algo de vibración, asimetría al girar
a la derecha, huecos de 0,6–3 s tras giros de 180°, y líneas ocultas ~4 s si se mira de cerca una pared. Gira a ≥1 m.

## Si algo va mal

```bash
./anda-prueba restaurar referencia
```

```bash
./anda-prueba restaurar manana
```

`referencia` usa la copia hecha con `respaldar`. `manana` es `respaldo-14dic/` de la placa (versión de las pruebas
01–04, verificada con sus huellas al crearla el 14-dic); no se ha ensayado la restauración en sí. Con ella `verificar`
y `start` fallan a propósito, porque no es la referencia: usa `./anda-lab start` y vuelve con `restaurar referencia`.

## Qué está dónde

- GitHub: código, calibración `cfg82`, huellas, guías y análisis. Sin grabaciones ni credenciales.
- Solo en la placa (y en `Backups/anda-lab-referencia/` tras `respaldar`): binarios, motor VIO, `lab.env`.
- Solo en la placa: `rclone.conf` (credenciales de Drive) y SDK de VITURE. No se publican.
- Grabaciones: Google Drive; copias de análisis del 14-dic en `Results/anda-lab-20261214/` (sin las imágenes de 07–09).

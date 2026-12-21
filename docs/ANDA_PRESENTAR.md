# Comandos para presentar ANDA (18-dic-2026)

Desde `/Volumes/HumanDev/ANDA`, en el Terminal del Mac. Uno cada vez; salir siempre con `q` y esperar a «Listo».

| Comando | Qué hace |
|---|---|
| `./anda-presentar revisar` | Comprueba placa, gafas, sonido y perfiles |
| `./anda-2d` | Solo 2D, con la app del teléfono. `./anda-2d 165` arranca sin teléfono (estatura en cm) |
| `./anda-menu3d perfil1` | Solo el menú, en 3D con el perfil. Los números cambian de persona |
| `./anda-3d2d perfil1 160` | Menú en 3D; Enter pasa a las líneas en 2D con voz y metrónomo; Enter vuelve al menú |
| `./anda-calibrar-voz perfil1` | Calibración guiada por voz (Astra). `g` guarda en ese perfil; el anterior queda en `~/anda-perfiles/anteriores/` |
| `./anda-calibrar perfil1` | Calibración con las flechas |

- Al abrir y al cerrar los de 3D, gafas en la mesa: la imagen cambia. Abrir tarda unos 12 s; cerrar, unos 35 s.
- Con uno de 3D abierto, la app no puede iniciar: contesta «gafas ocupadas». En `anda-3d2d` se inicia con Enter, no con el teléfono.
- La calibración por voz solo prueba ±4 píxeles alrededor del perfil. Persona nueva: primero `anda-calibrar`, después la voz.
- Si algo queda raro, `./anda-2d` devuelve las gafas a 2D.

## Cómo funciona

El código está en `tools/anda_sbs/laboratorio/dsc/cambio/` y se instala con `anda-presentar instalar` en `~/anda-menu-prueba`. No cambia `~/ANDA-LAB`, `~/anda-servicio` ni `~/anda-voz`.

El audio solo se abre con la señal de 148,5 MHz (`cambio.timing2d`), que las gafas aceptan también sin salir del modo por ojo. Con la de 135,6 MHz la IMU se corta cada
12 s y se pierden las líneas (`docs/ANDA_SERVICIO.md`, rama `agent/claude/anda-servicio`). La voz usa las reglas y el reproductor de la app (`sonido.py`).

## Medido en la mesa

| Prueba | Resultado |
|---|---|
| 3D → 2D con voz, tres sesiones (48, 33 y 21 s) | 0 cortes de IMU durante la marcha; uno de 0,12 s al cerrar el audio |
| Líneas simuladas en 2D, con el algoritmo real al lado | 60 fps, 17 ms de retardo |
| Lo mismo con líneas en 3D | 34 fps, 29 ms: para caminar, 2D |
| Sesión 2D de la app después de usar 3D | 1 corte al abrir el audio, ninguno periódico en 30 s |
| Calibrador con voz | Abre, habla, lee la IMU y vuelve a 2D; gestos contestados por teclado |

En la mesa no se puede anclar: el aviso de «anclado» se simuló. **Falta caminar con `anda-3d2d` y las gafas puestas.**

# Servicio ANDA: la app manda directo a la placa (17-dic-2026)

Un programa siempre encendido en la UNO Q. Recibe órdenes por BLE, abre las gafas, cierra la sesión, calcula el resumen y lo guarda.
No hacen falta terminal, SSH ni Mac. **Versión lite: iniciar, detener, duración, pasos, metrónomo y música.**

## Para la app: conexión (protocolo lite)

La placa se sigue anunciando como `ANDA`. Dentro de esa conexión hay un servicio nuevo; el de la música (Nordic UART, `6e40…`) no cambia.
Documento para el compañero de la app: https://claude.ai/artifact/63v8XkjeLZwkZrpVscjqom. Si cambia algo de aquí, cambiar también ese.

| | UUID | Uso |
|---|---|---|
| Servicio | `a17d0001-5c1e-4b7a-9d52-0e6f3a2b7c10` | |
| ORDEN | `a17d0002-5c1e-4b7a-9d52-0e6f3a2b7c10` | escribir (con respuesta) |
| ESTADO | `a17d0003-5c1e-4b7a-9d52-0e6f3a2b7c10` | leer y recibir avisos |

**Al conectar o reconectar:** activar los avisos de ESTADO y leerlo una vez; la pantalla se pinta con eso, no con lo que la app recordaba.
Android guarda la lista de servicios: si no aparece el nuevo, apagar y encender el Bluetooth del teléfono una vez.

## Órdenes (app → placa)

| Bytes | Orden |
|---|---|
| `20 AA` | INICIAR; el segundo byte es la estatura en cm, de 120 a 220 (`AA` = 170) |
| `21` | DETENER |

La sesión dura hasta DETENER: no hay tiempo máximo. Repetir una orden no hace daño. Tras cada orden llega enseguida el estado.
Para uso interno: un código opcional tras la estatura (`20 AA 50 30 31`, 0 a 12 letras o números), `22` RECENTRAR y `23` ESTADO.

## Estado (placa → app)

Un solo mensaje de 9 bytes, números con el byte bajo primero. Llega tras cada orden, al cambiar, cada segundo en sesión y cada 5 s en reposo.

`81 [estado] [error] [sesión: 2] [duración en s: 2] [pasos: 2]`. Ejemplo real: `81 01 00 09 00 51 00 33 00` = LISTO, sin error, sesión 9, 81 s, 51 pasos.

- **Estado:** 0 PREPARANDO, 1 LISTO, 2 INICIANDO, 3 ANCLANDO, 4 CAMINANDO, 5 GUARDANDO.
- **Duración y pasos:** caminando, segundos desde que ancló y 0 pasos. Al volver a LISTO, los definitivos; se conservan hasta el siguiente INICIAR aunque se
  reinicie la placa. 0 y 0 si no ancló. LISTO nunca sale antes de tener el resultado.
- **Guardar en la app:** cuando estado = 1, duración > 0 y la sesión es distinta de la última guardada.

| Error | | |
|---|---|---|
| 0 | OK | |
| 2 | SIN_GAFAS | conectar las gafas |
| 3 | GAFAS_OCUPADAS | otro programa (p. ej. `anda-go`) las usa |
| 4 | DATOS_NO_VALIDOS | estatura fuera de 120–220 |
| 5 | AHORA_NO | está cerrando o guardando; se quita solo al volver a LISTO |
| 6 | SIN_ESPACIO | no empieza con menos de 400 MB; en sesión, con menos de 200 MB se cierra y guarda |
| 7 | FALLO_INTERNO | ANDA no carga; la placa sigue intentándolo |
| 8 | ANDA_SE_CERRO | se cerró sola; lo caminado se guarda |
| 10 | SIN_RESUMEN | no se pudo calcular; la sesión se conserva en la placa |
| 11 | ORDEN_DESCONOCIDA | solo en la respuesta a esa orden |

El error se queda a la vista hasta que un INICIAR sale bien. INICIAR también vale en PREPARANDO: arranca en cuanto termina de cargar.

## Si algo se corta

| Pasa | Resultado |
|---|---|
| Se va el BLE o el teléfono | la sesión sigue hasta DETENER; hay que reconectar para pararla |
| Se reinicia Bluetooth en la placa | la sesión sigue; el servicio se vuelve a registrar |
| ANDA se cae | error 8, se guarda lo caminado y queda listo para otra |
| ANDA no quiere cerrar | a los 20 s se fuerza |
| No hay internet | el JSON espera en la placa y se reintenta (30 s … 10 min); la app recibe el resultado igual |
| Se apaga la placa | al encender sale GUARDANDO, calcula el resultado de esa sesión y lo publica con su número |

## Metrónomo y música

Al pasar a CAMINANDO suena el **metrónomo fijo a 50 BPM**. Con PLAY se calla y suena la música; con PAUSE sigue el metrónomo, en el mismo compás.
Los dos salen de `musica_ble.py` (`--metro-bpm 50`), porque la salida de audio solo admite un programa. Se cierra con DETENER, si ANDA se cae o al apagar el servicio.
El golpe es el de `anda_audio.py` (Madera, 0,68, tres primeros golpes suaves), idéntico muestra por muestra: es con el que se ajustó el filtro de vibración.
La app no cambia: sus botones llegan a `anda-ble-gatt` y el reproductor los lee de ese diario. Un PLAY anterior a INICIAR no cuenta: cada sesión empieza con metrónomo.
Si el reproductor falla se reintenta 3 veces y queda como `[MUSICA]` en el registro, sin error para la app ni efecto en las líneas.

**Pendiente: la música empeora las señales.** Miguel la probó caminando el 17-dic: se oye, pero la vibración las daña. El filtro está ajustado al metrónomo. Se deja para después.

**Instalar:** `anda-app instalar` y luego `anda-app reiniciar`. Reiniciar solo el servicio cambia sus direcciones GATT; Android recordaba las viejas y la app se quedó sin INICIAR.

Al vigilar la placa por SSH: un proceso cuyo comando contenga el nombre de la app de las gafas hace que INICIAR responda GAFAS_OCUPADAS.

## Asistente de voz (18-dic)

Guía a la persona por las gafas. La app no cambia. Las frases están en `tools/anda_servicio/voz.py`; `anda-app instalar` las genera en el Mac
(voz Paulina) y las copia a `~/anda-servicio/voz/`. Para una voz humana: los mismos nombres, en WAV mono de 48 kHz y 16 bits. Sin esa carpeta, todo funciona como antes.

| Momento | Dice |
|---|---|
| Tras INICIAR (~3–5 s) | Hola. Quédate de pie, sin moverte, y mira hacia el piso |
| No ancla: cada 12 s; tras cinco avisos, cada 30 s | según el motivo: sigue mirando / no camines todavía / acomódate las gafas / pide ayuda |
| Ancla | Anclado. Ya puedes caminar, siguiendo las líneas verdes |
| Seguimiento perdido más de 1,5 s (como mucho cada 15 s) | Detente un momento y mira hacia el piso |
| Vuelve | Listo. Ya puedes seguir |
| DETENER | Sesión finalizada. Detente con calma. Muy bien hecho |

- La reproduce `musica_ble.py --voz`. Mientras habla callan metrónomo y música; antes de anclar no suena ninguno de los dos.
- Las gafas solo tienen sonido con ANDA abierta. Por eso no habla antes de INICIAR ni si ANDA se cae, y con DETENER las gafas se cierran al acabar la
  despedida (7 s como mucho). En ese rato el estado sigue igual y las líneas siguen. `fin.txt` marca el DETENER: la despedida no cuenta en duración ni pasos.
- El motor se inicializa en silencio: la primera frase espera a que haya pose, 2,5 s como mucho.
- Vibración medida con las gafas en la mesa, volumen 8/8 (sacudida filtrada, límite 300): silencio 6, voz 59, metrónomo 60.
- **Primera prueba puesta (18-dic, sesión 24):** 62 % de seguimiento y tres pérdidas. No fue la voz: ver «Cortes de la IMU con audio».
- **Sin probar:** con las gafas puestas, que ancle mientras habla, el volumen para personas mayores y los avisos de pérdida reales.

Volver a lo anterior: `Backups/anda-servicio-antes-voz-20261218/anda-servicio.tar` en `~/anda-servicio`, borrar `voz/` y `anda-app reiniciar`.

## Cortes de la IMU con audio (18-dic)

Las gafas cambian la señal 1080p60 que anuncian: 148,5 MHz (la de siempre) o 135,6 MHz, la que queda tras pasar por 3D (calibrador por ojo). `cta.so` de
`~/anda-oficina-audio` solo reconoce la primera, así que el modo con audio dejó de aplicarse sin avisar. Con esa señal y cualquier audio abierto, la IMU se
corta 0,12 s cada 11,95 s; con más de 0,1 s el motor se reinicia. En la mesa: sin audio, 0 cortes en 42 s; con voz o solo metrónomo, 3 de 3 ventanas con cortes.

Dos caminatas sin audio de P01 (16-dic), repetidas en el motor de la placa:

| Se añade | Seguimiento | Reinicios |
|---|---|---|
| nada | 99,8 / 100 % | 0 / 0 |
| vibración real de la voz | 99,8 / 100 % | 0 / 0 |
| la misma ×3 | 99,8 / 100 % | 0 / 0 |
| cortes de 0,123 s cada 11,945 s | 68 / 83 % | 7 / 6 |

Filtrar la IMU a 60 Hz antes del motor no cambia nada, por eso no se añadió. La vibración se midió en la mesa, no en la cabeza.

**Arreglo:** `tools/anda_servicio/cta.c` aplica el modo con audio a cualquier 1080p60 de las VITURE; `anda-app instalar` lo compila en la placa. Si no se aplica, el
servicio lo registra (`[MUSICA] las gafas no están en el modo…`) y sigue sin sonido: antes sin voz que sin líneas. `anda-probar`, `anda-demo` y demás siguen con
la biblioteca antigua. **Instalado y medido en la mesa el 18-dic**, con las gafas anunciando 135,6 MHz:
primera sesión, 1 corte al abrir el audio (antes de anclar) y ninguno periódico en ~50 s; segunda, con voz y metrónomo, 0 cortes y 0 reinicios en ~50 s.
Falta caminar con las gafas puestas. Copia anterior: `Backups/anda-servicio-antes-cta-20261218/`.

## Sesiones largas

Cada hora ocupa unos 300 MB mientras dura (3,1 GB libres: unas 9 h). Al detener, el resumen de **60 min simulados tarda 74 s en la placa** y usa 209 MB;
el tope crece con el tamaño (60 s + 1 s por MB). Durante ese rato el estado es GUARDANDO. `gait_session.py` se aligeró para esto: mismo resultado en las 18 tomas reales.

## Lo que se ve en las gafas

Mientras no hay líneas, las gafas muestran ANDA y qué hacer: «Preparando», «Abre la app en tu teléfono», «Teléfono conectado», «Iniciando», «Guardando» o
«ANDA se cerró». «Abre la app» solo sale si el teléfono puede encontrarla: adaptador encendido, servicio ANDA registrado y
anuncio propio aceptado por BlueZ, 1 s seguido. El servicio emite ese anuncio (mismo nombre y UUID que `anda-ble-gatt`) cada ~0,1 s. Si falta algo, «Encendiendo Bluetooth».
`pantalla.py` escribe en `/dev/fb0`; ANDA toma la pantalla al iniciar y al cerrarse vuelve la imagen. Si algo la borra, se repone en 2 s.
«Teléfono conectado» es cualquier dispositivo Bluetooth conectado a la placa, no necesariamente la app.

La consola del sistema es dueña de la pantalla hasta que se instala esto **una vez** (pide la contraseña de la placa):

    ssh -t anda-unoq sudo anda-servicio/pantalla_arranque.sh instalar      # quitar: lo deja como estaba

Pone la consola principal en modo gráfico y desactiva su inicio de sesión (`getty@tty1`). Siguen SSH, el puerto serie y Ctrl+Alt+F2.
También quita los 15 s de espera del menú de arranque (`timeout 0` en `loader.conf`) y calla los mensajes del kernel en la entrada en uso
(`quiet loglevel=3`…). Los originales quedan al lado como `*.antes-anda`; `quitar` los repone. Medido antes del cambio (17-dic): unos 45 s
del encendido al servicio en marcha (firmware 5,8, menú 17,2, kernel 6,4, sistema 16). Después: 25,7 s (firmware 5,7, menú 1,9, kernel 3,6,
sistema 14,5), un solo encendido medido.

**ANDA antes que el resto de Linux** (una vez, se deshace con `quitar`; activo desde el 17-dic):

    ssh -t anda-unoq sudo anda-servicio/arranque_rapido.sh instalar

Red, Drive, escritorio remoto, Arduino App y otros esperan a `anda-prioridad`, que termina cuando el servicio crea
`$XDG_RUNTIME_DIR/anda-servicio.listo` (motor cargado) o a los 15 s. La sesión de usuario deja de esperar a la red con una copia de
`systemd-user-sessions.service` sin `network.target`. SSH llega unos segundos después que antes.
Medido en un encendido: LISTO a los 25,4 s (antes 28,7) y Bluetooth anunciando a los 22,8 (antes 25,5).
`user@1000` tardaba 3 s porque 74 particiones internas sin sistema de archivos creaban ~800 unidades `.device`. La regla
`99-zz-anda-arranque.rules` las deja fuera de systemd (siguen en `/dev`): abre en 1 s, y LISTO baja a 14,0 s tras el kernel (antes 17,8).
Con el cable puesto, `poweroff` no la deja apagada: vuelve a encender sola.

## Datos: copia en Google Drive

Al terminar se calcula el resumen de `anda-go` (mismos campos, ver `ANDA_GO.md`) y se sube un JSON por sesión a `8.MUESTRAS_Anda_AR/Miguel/app-db/`.
Solo tras comprobar la copia se borra la sesión de la placa. Nunca se sube durante una sesión. Las que no anclan se descartan.
La app guarda por su cuenta duración y pasos, que recibe en ESTADO. Drive es la copia completa.

## Cómo está hecho

`tools/anda_servicio/`: `protocolo.py` (mensajes), `nucleo.py` (estados, sin BLE), `ble.py`, `servicio.py`, `trabajador.py` (proceso con ANDA ya
importado, uno por sesión). Usa `~/ANDA-LAB` sin modificarlo. En la placa vive en `~/anda-servicio`; `anda-go`, `anda-musica` y `anda-ble-gatt` no cambian.
`scripts/anda-app` lo instala y hace de app desde el Mac.

## Comprobado (17-dic)

- 29 pruebas en el Mac (`pytest tools/anda_servicio`) con procesos simulados y cortes a propósito.
- En la placa, gafas conectadas y sin poner: de la orden a tener las gafas configuradas (lens shade incluido), **1,74, 1,28 y 1,38 s**; con `anda-go` eran 17–20 s.
  Órdenes mandadas por el socket local; por BLE hay que sumar el viaje (~0,1 s, sin medir).
- Reiniciar el servicio en sesión: cierra las gafas en 3,2 s, sin procesos sueltos. Matar la app de las gafas: error 8 y listo de nuevo. `anda-lab` en marcha: GAFAS_OCUPADAS.
- Una sesión real del 16-dic dejada como si se hubiera ido la luz: resumen calculado, subido a Drive, comprobado y borrada de la placa.
- Sobre la mesa el motor no da pose, ni con el servicio ni con `anda-lab`: el anclaje hay que verlo con las gafas puestas.

- Versión lite en la placa, por el socket local: iniciar, repetir, parar, repetir y rechazar, con los bytes de arriba; de `20 AA` a ANCLANDO, 1,4 s; de `21` a LISTO, 4,3 s
  (sin anclar). Una caminata real dejada como un apagón publicó 81 s y 51 pasos, y seguían ahí tras reiniciar el servicio.

**Sin probar:** una orden BLE desde un teléfono, caminar con las gafas, el volumen a 8/8 y un corte real de Bluetooth.

## Falta

- Filtrar la vibración de la música.
- Decidir quién puede mandar: hoy cualquier teléfono cercano puede escribir, igual que en el servicio de música.

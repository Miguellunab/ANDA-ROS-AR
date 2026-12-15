# Audio nativo S24_LE para ANDA Lite

Versión independiente para UNO Q con Debian, kernel 7.2.11-arduino1+ y VITURE Luma Ultra. Reutiliza el ajuste 1080p60 de audio_dp, sin alterar la copia estable. No instalar con un kernel que ya haya cambiado la alineación I2S sin verificar el nivel de salida.

## Uso desde el Mac

- `ssh -t anda-unoq '~/anda-audio-dp24/iniciar.sh 300 100'` abre Lite durante cinco minutos a 100 pulsos/min sin grabador.
- `ssh -t anda-unoq 'ANDA_TIMBRE=gota ANDA_NIVEL=0.19 ~/anda-audio-dp24/iniciar.sh 60 95'` elige timbre y ganancia lineal. Los timbres son madera, gota y pulso.
- `ssh -t anda-unoq 'python3 ~/anda-audio-dp24/escuchar.py'` compara los tres timbres y una pista local de jazz con rótulos. Solo se ejecuta con la pantalla libre.
- Para instalar en una placa nueva con la misma configuración, ejecutar `bash tools/audio_dp24/enviar.sh` desde el repositorio. Crea una carpeta nueva y falla si ya existe. Para volver a la anterior, ejecutar el lanzador de ~/anda-audio-dp. La versión de 24 bits no instala servicios, firmware ni módulos.

## Integración

El proceso de imagen debe activar primero el modo C (148,5 MHz, 1920/2008/2052/2200 por 1080/1084/1089/1125 y flags 0). Con ese modo y el PCM libre, usar `python3 anda_audio.py metro --style madera --bpm 100 --seconds 30`, `python3 anda_audio.py tono --hz 440 --seconds 1` o `python3 anda_audio.py archivo --file ruta.mp3 --seconds 60`. La pista se repite si dura menos. El volumen de las gafas es independiente de la ganancia digital. Evitar dos reproductores simultáneos con hw directo.

El parámetro --raw emite PCM de dos canales a 48 kHz, 8 bytes por cuadro. Cada muestra es un entero con signo de 24 bits en los bits bajos de una palabra little-endian de 32 bits. El byte superior extiende el signo. No usar S24_3LE ni escalar a 32 bits completos. La entrada de ffmpeg se reduce aritméticamente 8 bits antes de enviarla al PCM. Los pulsos se calculan por posición absoluta de muestra y tienen ataque y caída graduales.

## Evidencia y límites

En la placa de prueba, S16_LE distorsionó al pasar de una amplitud de 0,00388 a 0,00391. El umbral coincide con 1/256. Quitar el bit de justificación derecha del puente recuperó S16_LE, pero redujo mucho el nivel de S24_LE. Se restauró ese bit y se eligió S24_LE con el controlador intacto. No combinar este reproductor con una corrección de registro pensada para S16_LE.

El barrido captado con el Mac detectó fundamentales hasta 20 kHz. La respuesta no es plana, y el micrófono y la posición también aportan su propia respuesta. Las medidas en graves por debajo de 250 Hz tienen más ruido y armónicos. No se ha aplicado una ecualización inversa. Ver los resultados locales en Results/audio-dp-20261215/calidad y el informe de temporización en Results/audio-dp-20261215/notas.md.

## Niveles

El metrónomo usa 0,68 de ganancia y sube en los primeros cuatro pulsos (30 %, 52 %, 75 %, 100 % del valor elegido). ANDA_RAMPA=0 desactiva esa entrada gradual. El ajuste de ganancia del programa no cambia el nivel físico de las VITURE. Para consultar el nivel actual fuera de una sesión usa `ssh anda-unoq 'python3 ~/anda-audio-dp24/volumen.py'`. Para fijar un nivel añade el entero de 0 a 8 después de volumen.py. El script requiere el SDK ARM64 instalado en el directorio personal. No presupone que todos los oyentes necesiten el nivel máximo.

En la comparación, el jazz se reproduce con ganancia 0,56 ajustable con ANDA_MUSICA. Pasa --ritmos a escuchar.py para omitirlo. La sesión con Lite reproduce solo el metrónomo.

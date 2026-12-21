# Prueba de lectura con voz en la UNO Q

Desde el Mac, con la UNO Q y las VITURE conectadas, sin otra sesión de ANDA.
El instalador requiere la instalación previa de `~/anda-calibrador` en la placa,
el SDK Linux ARM64, la ruta SEC_MI2S_RX de audio DP S24_LE ya configurada y la voz Paulina en el Mac.
Solo para el banco UNO Q probado con kernel 7.2.11-arduino1+. No ejecutar el instalador durante una sesión.

```sh
# Solo cambiar las preguntas de lectura en un asistente ya instalado
./actualizar-lectura.sh
# Solo para instalar o actualizar desde esta carpeta
./instalar.sh
# Probar sin persona, gafas fuera de los oídos
ssh -t anda-unoq 'anda-voz/probar --banco'
# Iniciar el asistente (volumen físico de prueba 8 de 8)
ssh -t anda-unoq 'anda-voz/probar'
# Alternativa con volumen reducido y respuestas del acompañante
ssh -t anda-unoq 'anda-voz/probar --volumen 4 --teclado'
```

1. Con las gafas quitadas, pulsa Enter. Escucha la frase de prueba antes de ponértelas.
   Si molesta, pulsa q, espera el cierre y reduce el volumen con --volumen. El SDK intenta
   restablecer el nivel previo al cerrar. El éxito de aplay no verifica la audibilidad.
2. Solo sentado, con acompañante. Pulsa espacio. Espera a que termine cada frase.
   El audio se abre una vez y se mantiene activo entre frases.
   Practica primero un sí y después un no, volviendo al centro tras cada movimiento.
   Al aprender cada gesto se oye «Entendido». Se conserva el movimiento durante
   los últimos 3,2 segundos de la instrucción de práctica. Si pasan siete segundos
   sin reconocimiento, la terminal muestra la velocidad de giro máxima registrada.
   En las Luma Ultra de esta prueba el sí corresponde al eje X y el no al Z.
   La práctica verifica cada eje. Se busca un cambio de sentido en el mismo eje
   sin exigir una pausa en el centro. Si no avanza, pulsa r
   para repetir o t para que el acompañante responda con s o n. No fuerces el gesto.
3. Comprueba la comodidad con MESA, después lee dos palabras a tamaño del menú.
   La voz nombra la palabra visible. Responde sí si la lees con claridad y no si te cuesta. Al final se
   muestra un ejemplo estático del menú. La respuesta es sobre la lectura, sin dictado
   ni reconocimiento de voz. No se graba audio ni se guardan muestras de la IMU.
4. Ante un fallo se apaga la imagen y se pregunta si se quiere continuar. Se prueban
   como máximo cinco posiciones del ojo derecho respecto a la inicial, sin acumular
   desplazamientos. Se parte de cero salvo si pasas el nombre de un perfil explícito.
   El primer ajuste que pasa la prueba es un candidato, no una medida de fusión binocular.
5. Si hay molestias, pulsa q de inmediato y quita las gafas. No caminar. Al terminar,
   g guarda un perfil nuevo en ~/anda-perfiles/voz_FECHA_HORA.json sin activarlo.
   q descarta. Espera el mensaje de 2D 1080p60 antes de cerrar la terminal.
   La recuperación puede tardar más de un minuto. No se modifica la app ni la navegación.

Pruebas sin abrir las gafas en la instalación de la UNO Q

```sh
ssh anda-unoq 'cd anda-voz && python3 -B test_voz.py && python3 -B test_calibrador.py'
```

## Monitor de gestos

Con el asistente cerrado, ejecuta `ssh -t anda-unoq 'cd anda-voz && python3 -Bu diagnostico.py'`.
Usa la IMU durante un máximo de cinco minutos sin cambiar el vídeo ni reproducir audio.
Imprime los picos de X, Y y Z en rad/s y los gestos reconocidos. Una etiqueta seguida
de Enter marca un nuevo bloque, d muestra un resumen y q cierra. Las muestras se
mantienen en memoria hasta cambiar de bloque o cerrar.

# Paquetes DSC del host DSI del UNO Q

Estado al 17 de diciembre de 2026. Compilación cruzada ARM64 y simulación local completadas. Compilación nativa completada. El parche completo sigue sin instalar. Las [pruebas físicas del módulo auxiliar](temporal/README.md) mantienen el controlador original. El ensayo anterior con ruido utilizó el controlador original.

## Hipótesis

La [ruta DSC de Arduino](https://github.com/arduino/linux-qcom/blob/f56a3e0c99c68925a954778910129f3ee6371849/drivers/gpu/drm/msm/dsi/dsi_host.c) ajusta tiempos para una imagen todavía sin comprimir. Aquí los bytes del modelo DSC ya ocupan tres canales por píxel de transporte. El parche conserva el modo RGB888 estrecho y programa exclusivamente VIDEO_COMPRESSION_MODE_CTRL en el host al encender DSI0. Usa el [mapa de registros de esa misma revisión](https://github.com/arduino/linux-qcom/blob/f56a3e0c99c68925a954778910129f3ee6371849/drivers/gpu/drm/msm/registers/display/dsi.xml). El mezclador sigue por debajo de 2048 píxeles. El ANX recibe los PPS por I²C como en el primer ensayo. La generación de cabeceras, ECC y CRC queda a cargo del host. No se emite un paquete PPS por DSI.

| Solicitud decimal | Transporte | Paquetes por línea | WC en bytes | Registro esperado |
|---|---|---:|---:|---|
| 32 | 1280 × 1080 | 2 | 1920 | 0x07800b41 |
| 31 | 1280 × 1080 | 1 | 3840 | 0x0f000b01 |
| 22 | 1920 × 1080 | 2 | 2880 | 0x0b400b41 |
| 21 | 1920 × 1080 | 1 | 5760 | 0x16800b01 |

Priorizar 32, con un segmento por paquete. DT 0x0b, VC 0 y sin relleno final. El modo 3:1 tiene total 1334 × 1130 y reloj de 90445 kHz. Al triplicar 1334 se obtiene 4002, dos ciclos más que el total de salida de 4000. Sigue pendiente comprobar la corrección del puente. En 2:1 se solicita 135601 kHz para distinguir la prueba de 135600 kHz en 2D. Si DRM ajusta el valor se rechazará la prueba.

## Reproducción sin vídeo

Desde dsc/ con los archivos de Results/dsc-20261217/nativo en la variable DIR y con un directorio temporal vacío en TMP.

```sh
(cd "$DIR" && shasum -a 256 -c SHA256SUMS)
mkdir -p "$TMP/generated"
cp "$DIR/dsi.xml.h" "$TMP/generated/"
bash nativo/test_host.sh "$TMP"
python3 -B -m unittest -v nativo.test_enlace
python3 -B nativo/paquetes.py "$DIR"
tar -xzf "$DIR/f56a3e0c99c6.tar.gz" -C "$TMP"
```

El archivo msm.cross.ko.offline se enlazó en macOS con GCC 15.2 y cabeceras Arduino. Coinciden vermagic y dependencias del original. Los dos símbolos importados adicionales están exportados en Module.symvers. Esto no certifica compatibilidad binaria. No cargar el artefacto cruzado. Para compilar con Kbuild en Linux ARM64 con las cabeceras de 7.2.11-arduino1+ se preparó `bash nativo/compilar.sh "$TMP"`, validado en la placa indicando KDIR con la ruta de las cabeceras extraídas. Sólo trabaja sobre una copia temporal. Conservar el original del sistema y verificar su hash y la recuperación por SSH antes de plantear una carga transitoria. Evitar descarga forzada, instalación permanente y cambios de arranque.

## Plan original para el parche completo

Avisar al operador y esperar su regreso. Gafas en la mesa, sin usuario. Antes de emitir, validar por separado el módulo nativo, la ruta de recuperación y el funcionamiento 2D sin armar. Mantener nativo/ junto a banco.py. El banco exige el indicador de ensayo óptico y una selección explícita de paquetes. Para el primer ensayo elegir ratio 3, dos paquetes, RGB y dos segundos. El tiempo limita la espera solicitada, no bloqueos del controlador ni la recuperación. El parche completo carece de temporizador autónomo de apagado. Para el auxiliar se usa un solo paquete por línea por los errores medidos con dos.

La petición vence en cinco segundos si no se consume. Una vez aplicada permanece hasta apagar el host. El banco verifica la lectura guardada al habilitar, el modo y los bytes del framebuffer antes de quitar el silencio del puente. El estado en sysfs es una copia de la lectura inicial, no una medición continua del bus. Al salir se intenta restaurar el puente, volver a 2D y verificar que el estado sea cero. Ante ruido o fallos interrumpir y comprobar la recuperación antes de otra prueba. Una caída abrupta puede requerir reiniciar con el módulo original.

Queda por demostrar que el DPU conserva los bytes, que el host genera realmente paquetes comprimidos sin codificador DSC activo en el DPU y que el ANX acepta su temporización y decodifica. Verificar la imagen I/D por separado antes de concluir que existe Full SBS autónomo. La lectura de un registro o la respuesta de Carina por sí solas no prueban ese resultado.

**Superado.** La causa del ruido no era el tipo de paquete. Full SBS funciona con RGB888 normal y el controlador original, ver [RESULTADO.md](../RESULTADO.md). Este módulo ya no hace falta.

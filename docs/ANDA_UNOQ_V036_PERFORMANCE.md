# ANDA UNO Q V0.3.6 · Prueba A/B de rendimiento

La rama `agent/codex/unoq-v036-perf` parte del port `f1ea5e1` de macOS V0.3.6 RC1. En el lanzador UNO Q, el runtime directo selecciona `--performance optimized` por defecto. `--performance original` vuelve al procesamiento de referencia para comparar en el mismo binario y perfil.

## Prueba física

Desde el Mac, con la placa disponible, las gafas liberadas por el equipo de kernel/audio y cualquier otra sesión de ANDA detenida:

```bash
ssh anda-unoq
cd ~/ANDA-UNOQ-v036-perf

# Pase de referencia.
./scripts/anda-unoq record --eco --direct --no-replace --performance original \
  --record "recordings/original-$(date +%Y%m%d_%H%M%S)" --duration 60

# Pase optimizado.
./scripts/anda-unoq record --eco --direct --no-replace --performance optimized \
  --record "recordings/optimized-$(date +%Y%m%d_%H%M%S)" --duration 60
```

Usa la misma estatura o perfil, gafas, trayecto, luz, modo de pantalla y configuración de audio en ambos pases. Para el uso normal sin grabación, ejecuta `./scripts/anda-unoq run --eco --direct --no-replace`. Cada grabación conserva poses, estados, eventos, log nativo y `system.jsonl`. `meta.json` identifica el modo de rendimiento y el algoritmo de suelo. Si se necesita RGB o vídeo, habilita `--rgb-cam`, `--rgb-device` o `--dev` en ambos pases.

La copia de pruebas tiene binario, perfil, grabaciones, PID, métricas y caché VITURE propios. Reutiliza el entorno Python y las bibliotecas SDK instalados en la placa. Los puertos de una sesión física siguen siendo los de ANDA. `--no-replace` comprueba los PID de este lanzador.

## Pruebas sin gafas

```bash
./scripts/anda-unoq verify
./scripts/anda-unoq verify --performance original
./scripts/anda-unoq benchmark --repeat 2 ~/anda-recordings/session_20261211_123526
./scripts/anda-unoq benchmark --realtime ~/anda-recordings/session_20261211_123526
```

`verify` compara 841 pasos sintéticos con la huella de macOS RC1. `benchmark` lee poses, calibración y tiempos de la grabación, ejecuta ambos modos con puertos UDP efímeros y registra las salidas en directorios temporales. Compara quads, estados, eventos, visibilidad de gafas y desvanecimiento. Usa las muestras de estado existentes como reloj de planificación y alinea los dominios de reloj distintos si la captura lo requiere. Aplica los eventos de calibración de suelo y altura. Los cambios de otros parámetros en vivo y el vídeo de entrada quedan fuera de este benchmark. `--realtime` conserva el ritmo de la grabación y mide también la composición de dashboard. El comando falla si hay diferencias de salida.

En el Mac se puede ejecutar el mismo lanzador con `PYTHON_BIN` apuntando al Python de ANDA y `ANDA_UNOQ_RUNTIME` y `ANDA_RECORDINGS_DIR` apuntando a una carpeta propia bajo `Cache/`. Los datos de prueba se mantienen fuera del repositorio.

## Cambios

- La grabación sin fuente RGB guarda los datos de sesión sin disparar vista RGB ni MP4. Con RGB, conserva los JPEG originales y decodifica el último cuadro cuando lo consume un visor o la grabación de vídeo. La composición de grabación se ejecuta al recibir un cuadro nuevo. Un render iniciado por una sesión terminada no entrega su frame a otra grabación.
- La visibilidad se proyecta por lotes, con la proyección escalar en cruces del plano cercano y bordes numéricamente sensibles del display. El empaquetador reutiliza las esquinas del mismo paso. Cuando la mirada bloquea la escena y el perfil carece de RGB, se omite el cálculo de visibilidad de las líneas.
- Durante los giros se descartan pares de segmentos cuyas cajas están demasiado separadas. Se conserva la distancia exacta, con el mismo orden y umbral, para decidir el desvanecimiento de los pares restantes.
- `--performance optimized` es independiente de `--floor-algorithm optimized`. Para el A/B se usa el algoritmo de suelo original en ambos casos, con los mismos plazos de pose, salud, calibración, recuperación, generación y reglas de salida a negro. El SDK, el render GLES y el binario nativo son los de la referencia UNO Q.

## Resultados del 11 de diciembre de 2026

| Replay en UNO Q | p95 CPU con líneas, original → optimizado | p95 CPU durante transiciones, original → optimizado |
| --- | ---: | ---: |
| `122200` | 52,25 → 12,73 ms | 65,99 → 14,42 ms |
| `123526` | 40,87 → 14,77 ms | 67,95 → 18,28 ms |

Son medias de los p95 de dos pasadas por modo, a ritmo libre, sobre planificación, UDP local y escritura JSONL. Las escenas UDP y los eventos del núcleo coincidieron en 1.994 ticks únicos en el UNO Q y 6.605 en el Mac, por host. La huella sintética de macOS coincidió dentro de tolerancia en los dos equipos.

El replay `123526` a ritmo real duró 39,7 s por modo. El proceso pasó de 21,47 a 8,39 segundos de CPU y de 195 a cero composiciones de dashboard. Los ticks cuyo tiempo de ejecución superó 33 ms bajaron de 153 a 6. El replay no mide CPU de Carina, hilos de kernel/audio, swaps reales ni latencia del panel. Esas métricas quedan para la prueba física.

El binario nativo del despliegue pasó una prueba en `--mock --headless` con 90 poses y 90 escenas UDP recibidas. Las cifras detalladas están en `Results/unoq-v036-optimized-20261211/` del proyecto.

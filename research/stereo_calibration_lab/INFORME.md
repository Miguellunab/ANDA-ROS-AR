# ANDA · geometría con las dos grayscale

**8 de diciembre de 2026 · Estudio offline de P01_B01–B04**

Las cámaras sí contienen evidencia local para recuperar **baldosa** si el algoritmo ya tiene una buena referencia del plano. Con la geometría disponible hoy, la clasificación automática mezcla paredes, puertas y suelo, y pierde las patas y superficies de muebles. Las cuatro grabaciones sustentan usar el estéreo como **complemento** de un plano de suelo anclado por pose, después de calibrar las cámaras. No sustentan un recorte automático de referencias verdes.

## Qué mostró el benchmark de Antigravity

Revisados el commit `ce9eb0b`, las planchas por sesión, el mosaico de seis métodos y el vídeo B03/B04 de 16 segundos. El mapa de colores es el desplazamiento horizontal, en píxeles, entre las imágenes cuasi-rectificadas. En estéreo calibrado, una disparidad mayor suele indicar una superficie más cercana. Aquí el cero puede desplazarse al cambiar la transformación. Un parche azul o naranja en el mapa de disparidad, por sí solo, no identifica suelo ni obstáculo.

La comparación anterior mostró que alinear las filas es indispensable. El BM crudo generaba parches dispersos y SGBM producía mayor cobertura después del ajuste. El informe anterior midió **16,60 % BM y 27,86 % SGBM** de disparidad positiva en 320 × 240. Su prueba de v-disparidad obtenía un ajuste en 28/28 pares evaluados. Al revisar el vídeo, hay residuo naranja sobre el pavimento y regiones ocupadas por el portátil o el propio cuerpo, además de zonas sin respuesta. Ajustar una recta de disparidad no demuestra que la superficie elegida sea el suelo. El p95 vertical de 1,69–1,86 px anterior se calculó sobre correspondencias aceptadas por el ajuste.

## Prueba independiente

Se evaluaron **675 pares** a 5 Hz (125 de B01, 125 de B02, 125 de B03 y 300 de B04) de cuatro grabaciones a 640 × 480. Cada sesión tiene una rectificación proyectiva fija, estimada con 20 pares y comprobada con 23 pares con otras secuencias. Son fotogramas de las mismas sesiones, algunos cercanos en tiempo. La comprobación usa correspondencias ORB filtradas por RANSAC dentro de cada par, de modo que mide el error vertical de correspondencias razonables, con sesgo hacia los sitios con textura.

| Grabación | p95 vertical crudo → cuasi-rectificado, px a 640 × 480 |
| --- | ---: |
| B01 Cabeza estática | 23,34 → 5,90 |
| B02 Caminata al frente | 20,64 → 4,25 |
| B03 Caminata hacia abajo | 19,00 → 3,22 |
| B04 Caminata natural | 21,11 → 4,21 |

La rectificación mejora las filas, pero el residuo queda alrededor de 1,6–3 px incluso al reducir a 320 × 240. Con ópticas angulares, una homografía por cámara no corrige la distorsión radial. Además, el sol sobre las baldosas, las áreas poco texturadas, los bordes de campo compartido y las manos/cuerpo/portátil restan correspondencias. Se leyó únicamente L0/R0, los únicos planos presentes. De 3.368 callbacks originales, uno de B02 tenía solo L0 y quedó fuera del muestreo de 5 Hz.

**Los tres métodos.** BM y SGBM usaron 64 disparidades con inicio negativo según cada transformación, igualación CLAHE, correspondencia de ida y vuelta, filtro de bordes válidos, textura y saturación. ORB usó descriptores binarios, fila epipolar, verificación mutua y prueba de razón. Solo dibuja puntos medidos. En los tres, RANSAC estima `d(x,y)=ax+by+c` con puntos del área central inferior. Exigir una pendiente vertical positiva y soporte espacial elimina algunos ajustes degenerados. La geometría proyectiva todavía admite el plano equivocado. Cerca de los datos que sostienen el ajuste, verde indica residuo absoluto ≤1,7 px y naranja residuo positivo ≥3,2 px con soporte, sin equivalencia en centímetros. Los residuos intermedios, los negativos, las oclusiones y las regiones sin datos quedan grises. Se conservó el gris aun cuando ocupaba todo el fotograma.

### Parches anotados y semilla de suelo

Se marcaron **31 parches** en 10 pares de los cuatro vídeos, sobre la vista original L0. Nueve son de baldosa y 22 corresponden a muebles, paredes, puertas, portátil, mano o cuerpo. Son parches de diagnóstico y no una segmentación exhaustiva. En ocho pares se probó además semillar SGBM con otra región de baldosa marcada a mano. Las regiones blancas se puntúan, la azul aporta al ajuste. Los porcentajes ponderan píxeles; los parches y escenas no son estadísticamente independientes.

| Variante | Baldosa compatible | Otros marcados como suelo | Otros marcados como obstáculo |
| --- | ---: | ---: | ---: |
| BM automático (9 / 22 parches) | 2,6 % | 0,5 % | 0 % |
| SGBM automático (9 / 22) | 0 % | 0 % | 0 % |
| ORB automático (9 / 22) | 0 % | 0 % | 0 % |
| SGBM con semilla manual (8 / 17) | 21,5 % | 0,3 % | 0 % |

En la variante con semilla hubo un plano en 7 de 8 pares. Es evidencia a favor de suministrar un plano externo, pero incluso con esa ayuda **78,5 %** de la baldosa evaluada quedó desconocida. Ningún método clasificó como obstáculo los interiores de los parches de mueble o pared revisados. Hubo fragmentos naranjas fuera de esos parches, tanto sobre objetos como sobre suelo real, y mezclas erróneas como verde sobre puertas. Las cifras de parches no estiman precisión o sensibilidad de una escena completa.

### Cómo leer los entregables visuales

Los cuatro MP4 están a velocidad aproximadamente real, con una muestra cada 0,2 s. Arriba están ambas cámaras originales y SGBM; abajo BM y ORB. Todas las etiquetas se pintan encima de L0 original. **Verde** = compatible con el plano propuesto, **naranja** = candidato a obstáculo, **gris** = desconocido. «Sin plano» significa que el estimador se abstuvo.

- **B02 a 18,24 s**, `B02/Candidatos-maximos.png`. La puerta izquierda recibe naranja, pero BM y SGBM mezclan suelo con zonas verticales verdes. Hay separación parcial, con un plano dudoso.
- **B03 a 10,01 s**, `B03/Revision-249.png`. Los tres automáticos se abstienen. Con semilla manual aparece baldosa y un fragmento en el borde de una silla; el asiento y el portátil siguen mayoritariamente desconocidos.
- **B04 a 22,02 s**, `B04/Candidatos-maximos.png`. BM produce naranja sobre baldosa cerca de un reflejo. Recortar una línea con esa máscara crearía huecos falsos.
- **B04 a 35,83 s**, `B04/Revision-892.png`. Con semilla, 403 de 456 píxeles del parche de baldosa quedan compatibles. La pared y casi toda la silla siguen desconocidas, y aparecen falsos positivos cerca del portátil.
- **B03 a 19,61 s**, `B03/Revision-489.png`. Mano y portátil ocluyen; abstención apropiada. Usa el resto de las imágenes para cambios de inclinación, zonas luminosas y bordes.

### Coste computacional

Apple M2, OpenCV 4.11, un hilo de OpenCV, 675 pares por variante. Incluye reducción, remapeo, CLAHE, asociación, filtros, ajuste y reproyección de la máscara. Excluye acceso a SQLite, ajuste inicial de rectificación y render/codificación de vídeo. RSS pico del proceso completo, con todas las variantes y rectificación, **115,5 MiB**; no atribuye memoria nativa por algoritmo ni mide RSS del codificador.

| Método | CPU p50 / p95 | Reloj p50 / p95 | Evidencia mediana | Planos propuestos |
| --- | ---: | ---: | --- | ---: |
| StereoBM | 23,2 / 29,3 ms | 30,7 / 42,9 ms | 11.282 px válidos de 76.800 | 157/675 |
| StereoSGBM | 50,4 / 54,2 ms | 64,8 / 78,2 ms | 19.227 px válidos de 76.800 | 51/675 |
| ORB epipolar | 20,7 / 24,8 ms | 26,3 / 34,6 ms | 64 puntos | 151/675 |

SGBM entrega ~70 % más píxeles medidos que BM al doble de coste, y una hipótesis dominante con menos frecuencia bajo el mismo filtro. ORB sirve para verificar geometría, pero la máscara de puntos no tiene cobertura para recortar. BM es la primera variante densa que llevaría al UNO Q. SGBM queda como comparador de cobertura, especialmente si se puede acotar el ROI y el intervalo de disparidad con datos calibrados.

En el UNO Q de 2 GB, ejecutaría la prueba en Linux sobre el QRB2210 Cortex-A53, primero a **2 Hz** y en zona de interés. Un ciclo de 2 Hz da 500 ms; a 5 Hz da 200 ms. Son presupuestos, no predicciones del Mac al ARM. Medir p95 de extremo a extremo, CPU, RSS y pares descartados bajo carga simultánea de ANDA. Precalcular los mapas, reutilizar buffers y procesar el último par disponible con cola de un elemento. Subir a 5 Hz solo si el p95, el consumo y el flujo de pose lo permiten. La disponibilidad de captura VITURE en la distribución y arquitectura concretas del UNO Q también requiere una prueba real.

## SDK y calibración

Los encabezados públicos macOS 2.4.3 instalados y el SDK runtime declarado en las cuatro bases coinciden. Revisé `viture_camera_provider.h`, `viture_device_carina.h` y `viture_glasses_provider.h` además de la documentación pública. El callback Carina ofrece imágenes grayscale y tiempos; el proveedor RGB da fotogramas. `xr_device_provider_initialize` acepta un directorio de caché de calibración y existe un error de inicialización de calibración. No encontré un getter público para K, distorsión, baseline ni extrínsecos de cámara en los encabezados o la referencia pública. Las cuatro sesiones declaran `opaque_cache_if_available` y ninguna tiene un archivo de calibración adjunto ni caché presente. Eso es compatible con una calibración interna del SDK que no esté disponible al consumidor. Si VITURE entrega una exportación oficial por unidad y modo, puede contrastarse con la calibración física. Para mañana, usar el patrón físico.

La herramienta de laboratorio estima intrínsecos y las tres transformaciones relativas de L0/R0/RGB a partir de una toma estática por poses. Incluye validación reservada y soporta elección de pinhole o fisheye por cámara. Se comprobó recuperación de extrínsecos con proyecciones sintéticas de dimensiones conocidas y detección del patrón. **Aún no hay resultados métricos con las gafas reales.** Ver [guía de captura](GUIA-CALIBRACION.md).

## Cómo recortar las referencias verdes cuando haya geometría validada

1. Rectificar y triangular solo pares con correspondencias consistentes. Llevar esos puntos a las coordenadas usadas por ANDA mediante las extrínsecas verificadas y pose asociada al instante de captura.
2. Usar la gravedad y el plano de apoyo de ANDA como prior. Medir el residual vertical de puntos triangulados sobre ese plano. Acumular ocupación de obstáculos en una pequeña cuadrícula local con envejecimiento y persistencia a través de varias observaciones.
3. Para cada línea verde, mantener el segmento original y sustraer solo los intervalos que se proyectan detrás de geometría confirmada en la vista de render. Un test de profundidad permite recortar detrás de una mesa o una pared sin recortar el tramo delante. Una cuadrícula a nivel de suelo permite además limitar tramos ocupados. Si el punto es desconocido, la calibración es dudosa, la pose es antigua o hay solo una observación, conservar el comportamiento actual.
4. Validar por separado paredes, patas delgadas y bordes, con medidas físicas y marcando tramos que deben permanecer visibles. No hay base en B01–B04 para fijar márgenes o alturas en cm.

## Tomas para el 9 de diciembre

| Escena | Qué aislar | Referencia física y variantes |
| --- | --- | --- |
| Suelo despejado | Rechazo de falsos positivos | Mismo recorrido con baldosa, tapete con textura y zonas sin textura. Cabeza fija, al frente, abajo y movimiento natural. Sin portátil en el encuadre. |
| Pasillo y una esquina | Distinguir pared de suelo | Pared lisa y pared con textura temporal removible. Trazar la unión pared–suelo y marcar posiciones del observador con cinta. |
| Silla, mesa, caja baja, escalón | Obstáculos gruesos y patas delgadas | Medir altura, ancho y distancia del frente de cada objeto en posiciones marcadas. Grabar escena vacía y repetir con un objeto a la vez; incluir objeto entre referencias y parcialmente ocluido. |
| Exterior con sombra, sol y transición | Exposición y pavimento | Mismo obstáculo medido sobre pavimento mate y cerca de reflejos. Incluir cambios de luz sin moverlo. |
| Control de degradación | Abstención y recuperación | Una cámara cubierta brevemente, mirada rápida, persona cruzando y manos ajustando las gafas en clips separados. Anotar inicio y fin. |

Por escena guardar una vista estática, una aproximación lenta y un giro de cabeza, con unos segundos de pausa. Registrar las medidas reales y marcar en unos pocos fotogramas completos suelo, obstáculo y desconocido/ocluido. Conservar tiempo, posición de referencia e iluminación. Medir por separado falsos obstáculos en suelo, obstáculos omitidos, cobertura desconocida y falsos recortes por segmento de línea.

## Fuentes

- Antigravity, [commit `ce9eb0b`](https://github.com/Miguellunab/ANDA-ROS-AR/commit/ce9eb0b5df5c8a6776fd1477e6d2704e5a9791fa) y `Results/Multisensor-Benchmark/Stereo_Experiments`.
- [VITURE XR Glasses SDK](https://www.viture.com/developer/glasses-sdk/glasses), más los encabezados públicos del SDK macOS 2.4.3 instalados en ANDA.
- [OpenCV, calibración y reconstrucción 3D](https://legacy-docs.opencv.org/4.x/d9/d0c/group__calib3d.html) y [tablero ChArUco](https://docs.opencv.org/doc/doxygen/html/d0/d3c/classcv_1_1aruco_1_1CharucoBoard.html).
- [Arduino UNO Q, documentación oficial](https://docs.arduino.cc/hardware/uno-q/) y [ficha técnica](https://docs.arduino.cc/resources/datasheets/ABX00162-datasheet.pdf).

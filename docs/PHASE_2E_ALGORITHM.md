# Fase 2E · Algoritmo de marcas ancladas

`anda_ar_algorithm` genera marcas en coordenadas del mundo a partir de pose, ocupación y altura. El paquete es una biblioteca Python con NumPy y estado por sesión. Se puede compilar con colcon y probar sin lanzar ROS, cámara, RViz ni simulador.

## Qué se reutiliza

La referencia es `Miguellunab/Simulacion-ANDA@bbd85c3`, fase 2B, en el modo **Anclado** con percepción. La rama principal del simulador (`e9f42e1`) ya fijaba la fase de las marcas, contemplaba el retroceso y buscaba corredores paralelos. Fase 2B agregó selección por continuidad de altura y revalidación ante cambios de piso y obstáculos. Las ramas experimentales `b1d6a84` y `aa56dc9` agregan sus propias memorias y políticas de selección, incluida **Asistencia básica V1**, predeterminada en la rama de ese experimento. Fase 2E usa la política de fase 2B y delega la evidencia y su historial a los proveedores del entorno.

| Origen en el simulador | Lógica en fase 2E |
| --- | --- |
| `corredor.py`, recorrido observado | Rejilla alineada con el avance de 16 cm, 32 filas y 40 columnas. Elige el corredor continuo más largo con ancho de tres celdas y desplazamiento lateral de hasta una celda por fila. Penaliza los desplazamientos y exige continuidad de altura (5 cm lateral, 5,5 cm entre filas). |
| `corredor.py`, colocación | Marcas transversales, separadas 64 cm por defecto, con primera fila a 56 cm desde el origen del anclaje. Longitud dependiente de la distancia, limitada por el estilo y recortada al intervalo confirmado. Los extremos toman su Z de la superficie. |
| `rumbo.py` | Conserva `RumboEstimado` íntegro. En automático combina historial de desplazamiento, ruta reciente y eje óptico. La fuente `mirada` permite usar el eje óptico directamente. |
| `anclaje.py`, seguimiento | Conserva fase, IDs y extremos mientras encajan. Avanzar elimina filas pasadas y añade filas al horizonte. Retroceder vuelve a habilitar filas observadas en la misma fase. Un desplazamiento lateral de 64 cm busca un trayecto paralelo. El giro usa umbral de 20° y confirmación de 400 ms por defecto. |
| `anclaje.py` y `lineas.py`, presentación | Conserva la aparición y el fundido escalonados. La elegibilidad se actualiza con el sello de captura y el alfa con el tiempo de presentación. Las líneas caducan a los 350 ms por defecto, medidos desde el sello más antiguo de pose y entorno. |

La clasificación que en fase 2B se deducía contando puntos de la nube ahora proviene del mapa. Cada celda de planificación consulta su área completa y la franja final de cada marca consulta su huella con grosor. También se revalidan las líneas salientes antes de mantener su fundido. Si el centro cambia como máximo una celda y los extremos previos siguen en el intervalo transitable, la huella continúa libre y la cota coincide con la tolerancia original de 4,5 cm, la marca conserva sus extremos e ID. Esto evita cambios de ID cuando fluctúa el centro entre dos celdas o cuando el avance de la ventana vuelve a proponer una línea más corta sobre el mismo suelo. Se usa el modo anclado observado, con el cálculo de etiquetas, el ajuste del suelo, la rama ideal, el modo dinámico y el renderizado a cargo de sus componentes respectivos.

El corredor conserva la búsqueda inicial tras la zona ciega del simulador. Puede empezar después de filas sin evidencia dentro del límite original de 17 filas de búsqueda, siempre que la comprobación frontal del arranque encuentre el eje central sin bloqueo confirmado. Una vez iniciado, exige continuidad de suelo confirmado. El máximo nominal es 5,12 m desde la base de la ventana. La cobertura métrica disponible determina el alcance efectivo.

## Contrato para el adaptador físico

| Interfaz | Datos requeridos |
| --- | --- |
| `Pose` | Marco mundial, sello de captura en segundos, posición XYZ en metros y vector óptico hacia delante en el mismo marco. XY es horizontal y +Z apunta hacia arriba. Para `T_world_cam` de ANDA, se extraen la traslación y la tercera columna de la rotación. Informar una pérdida de seguimiento con una pose inválida de sello nuevo, o llamar a `reiniciar()` al invalidar la sesión. |
| `MapaEntorno.clasificar(centros_xy, avance_xy, largo_m, ancho_m)` | Consulta vectorizada con forma `(..., 2)`, incluido un rectángulo individual. La salida tiene forma `centros_xy.shape[:-1]`. El largo se mide en el eje unitario de avance y el ancho en su perpendicular. Devolver `OCUPADA` (100) si la huella intersecta un bloqueo confirmado, `LIBRE` (0) si todo el rectángulo tiene suelo transitable confirmado, y `DESCONOCIDA` (-1) para cobertura parcial, indeterminada o fuera de mapa. El bloqueo confirmado prevalece sobre el suelo. |
| `Superficie.altura(xy)` | Consultas XY en metros y mismo marco. Devuelve una cota Z por punto, con `NaN` donde no hay cota. La reconstrucción existente admite una superficie constante con `ground_plane_z`. Una fuente de relieve puede aportar cotas variables mediante el mismo contrato. |
| `Entorno` | Marco y sello efectivo del dato más antiguo usado por la instantánea de mapa y superficie. Las respuestas deben ser coherentes durante una actualización. El adaptador alinea los flujos, transforma marcos y gestiona la edad de la evidencia acumulada por celda. |
| `Linea` | ID de la instancia, marco, dos extremos XYZ, grosor en metros y opacidad de 0 a 1. Cada lectura devuelve la lista visible completa. El consumidor retira IDs ausentes y reproyecta los extremos con la pose al tiempo de visualización. |

El futuro puente puede combinar el suelo confirmado de `/anda/floor_map` con la ocupación de Antigravity. En la rejilla actual, `0` representa suelo confirmado y `-1` representa desconocido. Para contestar consultas de 16 cm sobre celdas de 5 cm, el puente debe tener en cuenta la resolución, el origen y la orientación del mapa, así como las intersecciones al rotar el corredor. La evidencia de un mapa de obstáculos se aplica según su vigencia y cobertura al decidir si una huella completa se puede clasificar como libre. El contrato Python permite incorporar esas reglas y el formato que acuerde el equipo de Antigravity en el adaptador.

Instancia un motor por sesión y serializa las llamadas. Entrega poses con sellos crecientes y presenta con tiempos no decrecientes del mismo reloj. Puede consultarse `visibles(ahora_s)` entre capturas para avanzar el alfa y retirar las marcas caducadas. El motor ignora poses repetidas o atrasadas y descarta instantáneas de entorno anteriores a la última aceptada en el mismo marco mientras esté vigente. Tras reiniciar o relocalizar, el adaptador descarta también los datos pendientes de la sesión anterior. Los IDs siguen creciendo dentro de la instancia.

```python
from anda_ar_algorithm import Entorno, MotorLineas, Pose

motor = MotorLineas()
pose = Pose("marker_0", captura_s, posicion_xyz, frente_optico_xyz)
entorno = Entorno("marker_0", sello_entorno_s, mapa, superficie)
lineas = motor.actualizar(pose, entorno, presentacion_s=ahora_s)
```

## Verificación

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select anda_ar_algorithm
source install/setup.bash
colcon test --packages-select anda_ar_algorithm --return-code-on-test-failure
colcon test-result --verbose
```

Las pruebas recorren suelo plano, rampa, escalón, zona ciega, hueco, giro, desplazamiento lateral y marcha hacia atrás. Inyectan obstáculos durante la marcha y el fundido y comprueban la permanencia de IDs, el recorte de la línea, la caducidad y los cambios de seguimiento. El mapa sintético comprueba la intersección de huellas giradas con zonas rectangulares. Harán falta las pruebas del puente, de la pose y de la proyección con el mapa físico cuando se conecten los componentes.

En una comparación directa con fase 2B sobre 16 capturas sintéticas, 12 coincidieron en IDs, extremos y opacidad. Las otras cuatro corresponden al avance y retroceso sobre suelo amplio, donde la revalidación conserva líneas que fase 2B volvía a generar al mover la ventana.

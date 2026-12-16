# anda-go: sesión con resumen de marcha (16-dic-2026)

Cuarto comando de la oficina. Usa ANDA igual que `anda-demo` (sin grabar sensores) y al terminar guarda solo el resumen de la
marcha. **Sin probar todavía en la placa ni con las gafas**: validado con tomas grabadas y con una placa simulada.

    ./anda-go P01                 Enter o q = terminar y ver el resumen;  r = recentrar
    ./anda-go P01 --minutos 5     máximo (por defecto 15)
    ./anda-go P01 --revisar       guarda también el recorrido (pose, sin cámaras) para comparar con un conteo a mano
    ./anda-go pendientes          recoge el resumen si se cortó el Wi-Fi

No cambia nada de `~/ANDA-LAB` (`cb26949`). En la placa crea `~/anda-go/`: `gait_session.py` (un archivo, solo numpy) y `salida/`.
El resumen se calcula en la placa, se copia al Mac (`pruebas-oficina/<perfil>/resumenes-go/`), se comprueba y entonces se borra la
carpeta de la sesión. Si algo falla, la sesión se conserva.

## Para la app (BLE)

El servicio BLE debe leer `~/anda-go/salida/ultima.json` (se reemplaza de forma atómica; unos 2 KB para 130 pasos). **Falta conectarlo**: su código no
está en este repositorio. Lleva el código del perfil, nunca el nombre. `null` = sin dato; no mostrarlo como 0.

| Campo | Qué es |
|---|---|
| `formato` | versión del formato (1) |
| `sesion`, `perfil`, `inicio`, `version` | identificación |
| `duracion_s`, `andando_s`, `parado_s` | desde el anclaje |
| `pasos`, `distancia_m` | solo con seguimiento: lo perdido no se inventa |
| `cadencia_ppm` | pasos/min, mediana al caminar |
| `paso_medio_m`, `velocidad_ms` | longitud media de paso; velocidad al caminar |
| `pausas`, `pausa_max_s`, `pausas_s` | paradas de 1 s o más entre dos ratos andando. **No son congelamientos** |
| `lineas_pct`, `metronomo_bpm` | ayuda visual y sonora |
| `seguimiento_pct`, `calidad` | `buena` ≥95 %, `regular` ≥80 %, `mala`, `sin datos` |
| `detalle_pasos` | por paso: `[segundos desde el anclaje, longitud en cm o null]` |
| `detalle_pausas` | `[segundo, duración]` |

## Cómo se detectan y miden los pasos

Solo con la posición de la cabeza que calcula el motor. En cada paso la cabeza acelera y frena hacia delante y sube y baja; el máximo de
esa oscilación (0,6–3 Hz, 70 % avance y 30 % altura) marca el paso. La longitud es lo que avanza el cuerpo entre dos pasos, sin el vaivén.

**Referencia:** las cámaras de las gafas ven los zapatos. Cada imagen se proyecta sobre el suelo con la pose; un pie apoyado queda quieto en el mundo.
De ahí salen instante, lado y longitud (`research/marcha/pies.py`). En 20 s revisados a ojo coinciden los 19 apoyos, con un lado confundido.

| 555 pasos, 4 personas sanas | Contador de la v0.3.4 | anda-go |
|---|---|---|
| Detectados una sola vez | 90 % | **98 %** (P01 98 %, P02–P04 97 %) |
| Perdidos / dobles | 9,0 / 1,3 % | 1,1 / 1,1 % |

| Longitud (455 pasos) | |
|---|---|
| Media | 40,9 cm cámara, 40,5 anda-go |
| Media por toma | error 0,9 cm, r 0,98 (14 tomas) |
| Un paso suelto | error 4,9 cm, r 0,77 |
| Corto (<36 cm) frente a largo (>46 cm) | 88 % bien separados |
| Detección de pasos de menos de 25 cm | 94 % (31 pasos) |

Nueve tomas de P01 en la misma ruta: 0,36–0,38 m de paso medio y 62–72 pasos/min.

**Límites.** Cámara y detector comparten la pose del motor: la comparación no ve su error de escala (−3 % medido sobre 3 m, solo P01). La referencia no cubre
los pasos al girar en el sitio. Parámetros elegidos sobre todo con P01, pero mirando también P02–P04. Todos son personas sanas a unos 0,3–0,5 m/s: **nada está probado con
párkinson, pasos arrastrados ni festinación**. Dos pasos a menos de 0,35 s cuentan como uno.

**Primera prueba en la placa (16-dic 14:22, P02, 50 BPM; se grabó por error como P01, con su altura de ojos):** 40 pasos contados a mano, 45 de `anda-go`. Dos de los de más venían de la cabeza
(un giro de 180° y un cabeceo a los 57 s). Desde entonces se cuenta con el cuello y no con las gafas (`al_cuello`: 10 cm atrás, 15 abajo):
la misma sesión da 43 y la referencia de cámaras se mantiene (98 % una vez, 1,4 % perdidos, 0,7 % dobles; un paso suelto ±5,2 cm; cortos y
largos 87 %). De los 43, uno a los 8,7 s coincide con agacharse antes de andar y es dudoso; los otros 42 van a ~1,2 s, el ritmo del metrónomo.
Los 2–3 restantes no están explicados: esta sesión no tiene cámaras. Descartados: quitar pasos que rompan el ritmo (borraría los cortos y
rápidos de un paciente) y quitar pasos con cabeceo (borraba el último, real). Pruebas en `cuello.py` y `cabeceo.py`.

**Segunda prueba (16-dic 14:31, perfil P02, ya con el cuello):** 48 contados a mano, 52 de `anda-go` (+8 %). Hay 4 pasos detectados con la
cabeza girando a más de 60°/s; encaja con que sobren en los giros, pero sin cámaras no está demostrado. Miguel lo da por aceptable de momento.

**Toma con cámaras (16-dic 14:41, P02, `anda-probar`):** revisión a ojo de los pies. (1) A los 33,2 s contaba un paso con los pies juntos: es el
balanceo previo al arranque, que también salía en las dos pruebas contadas a mano. Corregido (`V_ARRANQUE`, uno por arranque; la referencia no
empeora): 14:22 → 42, 14:31 → 51, 14:41 → 53. (2) En los dos giros de 180° se ven unos 4 apoyos y el contador da 2: **en los giros faltan
pasos**, no sobran, al menos en esta toma; corrige la lectura de la segunda prueba. Pendiente. (3) La detección automática de pies solo vio 18
apoyos aquí; los de marcha recta coinciden todos. (4) Cadencia 67–71 hasta el segundo 47 y 51 desde el 52, con el metrónomo a 50.

**P04, zancada lenta (16-dic 14:53, `anda-probar`):** 39 pasos contados; leídos a ojo en las cámaras, unos 32 (30 acertados, 2 perdidos, 9 de más).
Los de más caen con el pie quieto en el suelo, en apoyos largos (~1,2 s): el cuerpo hace un segundo vaivén débil. La distancia (13,3 m) no sale
de los pasos, pero la longitud media sí se queda corta (35 cm frente a ~41). Exigir una señal más fuerte no lo arregla: lo que limpia a P04
(33 de 32) baja los pasos cortos detectados de 97 a 78 % (`debiles.py`). **Sin corregir.** Pista: usar el lado del pie (IMU) o la fase del apoyo.

**P04, segunda sesión (16-dic 14:56, `anda-go`, con la corrección del arranque ya en la placa):** 75 pasos, 33,3 m, 49 pasos/min, 46 cm. Ritmo limpio en
recto (uno cada ~1,2 s; solo el de 101,5 s es dudoso); huecos de 2–3 s en los giros, donde seguramente faltan pasos. Sin cámaras ni conteo a mano.
El motor perdió el seguimiento en los tres giros hechos en el mismo extremo del cuarto (x≈-1,8, y≈-0,6; pared lisa y puerta oscura muy cerca), el
mismo sitio que en la toma de las 14:53, y en ninguno de los dos del otro extremo.

**P06 (16-dic 15:09, `anda-probar`, 60 s):** 41 pasos, 14,5 m, 39 cm, 62 pasos/min (no sigue los 50 del metrónomo), 8 pausas que suman 20,5 s. Los pies
casi no se ven (ningún apoyo automático): conteo sin confirmar; dudosos 23,6, 37,2 y 62,7 s. En varias pausas levanta o extiende la mano izquierda
delante de las gafas: no llamarlas bloqueos. La pausa larga (43,9–49,2 s) coincide con una pérdida de seguimiento en el giro: 4,4 s sin líneas
(43,3–47,7), y vuelve a andar 1,5 s después de que reaparecen. Esta pérdida es en el extremo de salida (como la de P02 14:22), al pasar rápido de zona
clara a oscura: el problema de los giros no es solo del extremo de la puerta.

**Los tres contadores** (`contadores.py`, 555 pasos; CPU de un núcleo del Mac, falta medirla en la placa):

| Contador | Bien | Perdidos / dobles | Cadencia local, error mediano | CPU |
|---|---|---|---|---|
| v0.3.4, pose, en vivo | 90 % | 9,0 / 1,3 % | 2,7 pasos/min | 0,51 % durante toda la sesión |
| `ImuStepTracker` del metrónomo adaptativo, en vivo | 58 % | 7,7 / 34,6 % | 37 pasos/min | 0,17 % durante toda la sesión |
| anda-go, pose, al terminar | 98 % | 1,3 / 1,1 % | 2,9 pasos/min | 0 durante la sesión; ~0,2 s al final por 3 min |

`ImuStepTracker` acierta en las dos tomas con las que se ajustó (72–79) y cuenta de más en otras: en 8 de las 9 de P01 del 16-dic da 118–148 «estable» con 58–75 reales.
El de anda-go usa muestras futuras: no sirve en vivo tal cual.

## Investigación: qué más se puede sacar

`research/marcha/`: `pies.py` (referencia), `validar.py`, `filtro.py`, `clinica.py`, `tabla.py`. Salidas en `Results/marcha-20261216/`.

| Dato | Resultado con las tomas de hoy | Decisión |
|---|---|---|
| Pie izquierdo/derecho | 99 % con la IMU, en tomas o personas no vistas al ajustar; 92 % solo con la pose | Viable; hay que pasar la IMU al resumen |
| Asimetría izquierda/derecha | No coincide con la cámara (r 0,15) | Aún no: pocos pasos por lado |
| Variabilidad entre pasos (CV) | Misma persona y ruta: tiempo 15 ± 5 %, longitud 19 ± 5 % | Aún no: error de 100 ms por intervalo y rutas de 1–3 m con giros |
| Duda al arrancar | Del cuerpo en marcha al primer apoyo: 0,3–0,5 s en la mayoría de tomas; algunas medianas salen negativas | Prometedor; la definición falla en parte de los arranques. Falta una señal de «empieza» |
| Giros | Repetibles: medias vueltas de 160–180° en ~2 s, 5–8 por toma en la misma ruta | Número y duración, viable pronto. Pasos por giro, sin referencia |
| Fatiga (primer tercio frente a último) | En 60 s el margen es ±10–25 % | Hacen falta sesiones de varios minutos en la misma ruta |
| Seguir el metrónomo | Con 50 BPM no hay sincronía (0,02–0,09; azar hasta 0,24), igual que sin sonido | La medida sirve; el ritmo está lejos de la cadencia natural (62–72) |
| Índice de congelamiento (3–8 Hz / 0,5–3 Hz) | Sanos parados ya dan hasta 5,5 | Solo no sirve desde la cabeza. Hacen falta pacientes etiquetados |

## Pruebas

`src/anda_ar_v03/test/test_gait_session.py` (13): marcha sintética, quietud, pausas, pérdidas, archivos cortados y el comando completo contra una placa simulada.

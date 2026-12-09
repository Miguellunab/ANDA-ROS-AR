# Calibración de las tres cámaras VITURE

Usa la [aplicación de calibración](../../docs/CALIBRACION_CAMARAS.md) para adquirir y calibrar RGB y L0/R0 por separado. Para calcular los enlaces de RGB con L0 y R0, el procedimiento conjunto de esta guía permite procesar grabaciones offline con pausas anotadas y obtener los intrínsecos, la distorsión y las tres transformaciones.

## Imprime y mide

| PDF | Cuadro | Marcador | Zona del tablero |
| --- | ---: | ---: | ---: |
| Carta o A4, `compacto` | 25 mm | 17,5 mm | 125 × 175 mm |
| A3, `grande` | 40 mm | 28 mm | 200 × 280 mm |

1. Imprime **un** tablero al 100 %, en papel mate, sin ajuste de página. A3 da más detalle cuando hay que alejarlo para que entre en los tres encuadres.
2. Mide la barra de 100 mm entre las marcas extremas. Comprueba también el ancho y el alto del tablero con la tabla. Si la escala varía entre ejes o alguna dimensión difiere más de 1 %, reimprime. Mide la barra con precisión y pasa el valor real al comando.
3. Fija toda la hoja sobre una superficie plana y rígida. Mantén los márgenes blancos libres de cinta, evita reflejos y procura luz difusa. Utiliza el mismo tablero durante toda la sesión.

## Graba una sesión de 104 segundos

Los siguientes comandos están preparados para el Mac de ANDA. Ejecuta el bloque desde Terminal. La toma se guarda en `ANDA/ANDA-Dataset`. El adaptador usa el grabador multisensor existente.

```sh
anda_root=/Volumes/HumanDev/ANDA
cd "$anda_root/.desktop-worktrees/ANDA-ROS-AR"
export PYTHONPATH="$anda_root/anda_env/v030_pydeps"
export PYTHONDONTWRITEBYTECODE=1
anda_python="$anda_root/anda_env/ros2_ws/.pixi/envs/default/bin/python"

"$anda_python" -m research.stereo_calibration_lab.capture \
  --name Calibracion-Viture-2026-12-09 --viewer
```

- Apoya las gafas en un soporte estable. Una persona mueve el tablero y otra mira el visor y lleva el cronómetro. Inicia el cronómetro cuando Terminal diga **«Capturando»**. Coloca la primera pose antes de iniciar.
- Haz 24 poses diferentes. Quédate inmóvil durante las ventanas **6–8 s, 10–12 s, 14–16 s … 98–100 s**. Usa los dos segundos entre ventanas para mover el tablero. La plantilla `pausas-24.csv` ya contiene esos tiempos. Si cambias el ritmo, guarda un CSV nuevo de dos columnas, `inicio_s,fin_s`, con los tiempos reales desde «Capturando». Una fila por pose quieta.
- Empieza con el tablero visible en las tres vistas. Varía tamaño aparente, posición, inclinación hacia delante/atrás, giro lateral e inclinación diagonal. Alterna cerca y lejos dentro de la zona enfocada. Muestra el patrón cerca de los cuatro bordes de cada imagen. Si para cubrir un borde no se ve el tablero en las tres, intercala esas tomas con vistas comunes. Intenta que **al menos 18 poses** cubran las tres cámaras, repartidas por toda la sesión, para que haya pares suficientes también en las ventanas de validación.
- En cada pausa congela ambas cosas, gafas y tablero. L0/R0 vienen en el mismo callback. RGB se selecciona por hora de recepción cercana dentro de la pausa. Eso no estima desfase de exposición ni sincronización durante movimiento.

## Calcula y revisa

En la misma Terminal, ajusta el tipo de patrón y sustituye el ejemplo `100.0` por la longitud que mediste. La herramienta exige un directorio nuevo para proteger calibraciones anteriores.

```sh
"$anda_python" -m research.stereo_calibration_lab.calibrate \
  "$anda_root/ANDA-Dataset/Calibracion-Viture-2026-12-09" \
  --holds research/stereo_calibration_lab/pausas-24.csv \
  --pattern compacto --measured-100mm 100.0 \
  --out "$PWD/calibration/stereo-calibration-lab-2026-12-09"
```

- `capturas.csv` muestra cuántas esquinas vio cada cámara por pausa y la brecha de recepción con RGB. Si faltan vistas, revisa el encuadre, la iluminación o los tiempos de pausa. El código requiere 9 pausas de ajuste y 3 reservadas por cámara y por par. Las vistas de validación son cada cuarta pausa.
- `rig.json` guarda K, distorsión, resolución, modelo óptico y las transformaciones, en metros según el patrón medido. Las coordenadas ópticas son +X derecha, +Y abajo y +Z hacia delante. Se aplica `p_destino = R @ p_origen + t_m`. El modo automático compara pinhole y fisheye por cámara usando error en esquinas reservadas. El ajuste entre cámaras usa coordenadas desdistorsionadas y una cámara virtual común para respetar los tamaños nativos diferentes.
- Revisa p95 de reproyección por cámara, p95 de transferencia al otro sensor, cobertura de bordes y cierre L0→R0→RGB frente a L0→RGB. Los avisos de 2 px por cámara y 3 px entre cámaras son guías para repetir capturas. Antes de usar el resultado, comprueba en una segunda toma que el error vertical rectificado cae aproximadamente por debajo de 1 px en la zona donde se calculará disparidad, y que recuperas las dimensiones de un objeto medido por separado.
- Si una pareja falla, conserva el diagnóstico, corrige la toma y elige un directorio nuevo. Un JSON completo contiene las tres ópticas y los tres enlaces. Todavía requiere validación física y contra otras escenas antes de usarlo en ANDA.

## Aprovecha la sesión para la IMU y el seguimiento

El grabador ya almacena IMU y poses junto a las cámaras. Guarda también un clip con las gafas quietas y a nivel. Después graba un clip con el tablero fijo, rotaciones lentas sobre tres ejes y algunas traslaciones, manteniendo el tablero visible. Marca claramente las pausas y el comienzo del movimiento. Los clips sirven para estimar sesgo en reposo y estudiar el desfase y la transformación cámara→IMU/Carina en un ajuste aparte. Para compensar el zoom aparente, la pose métrica del tablero necesita el `rig.json` validado. La calibración de óptica de pantalla, el ojo y la línea del usuario usan otro procedimiento.

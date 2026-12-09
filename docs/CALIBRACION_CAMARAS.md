# Calibración ChArUco de las VITURE Luma Ultra

Ejecuta este comando en el Mac de ANDA, con HumanDev montado.

```sh
/Volumes/HumanDev/ANDA/anda-calibracion
```

Si abriste el repositorio desde un ZIP o clon nuevo, usa `./scripts/anda-calibracion` desde su raíz. El lanzador reutiliza Python, Tk, NumPy y OpenCV del entorno ANDA. Al abrir las cámaras por primera vez compila el grabador con el SDK VITURE ya instalado. Se necesita macOS arm64 con las herramientas de Xcode. Si macOS pide acceso a Cámara, habilítalo para ANDA Recorder o Terminal.

## Adquisición

1. Libera las gafas de cualquier otra aplicación o proceso ANDA. Conecta **una sola** Luma Ultra por USB con un cable de datos y comprueba que el encabezado muestre **USB · Luma Ultra detectada**. Apoya las gafas y utiliza un tablero rígido, plano y bien iluminado.
2. Escribe la etiqueta física de la unidad, como `Luma-01` o `Luma-02`. Selecciona el patrón y escribe la longitud real de la barra de 100 mm. El ajuste del patrón escala las dimensiones de cuadro y marcador. El predeterminado es Carta/A4, 5 × 7, cuadros de 25 mm, marcadores de 17,5 mm y `DICT_4X4_50`. La alternativa es A3, con cuadros de 40 mm y marcadores de 28 mm.
3. Pulsa **Abrir cámaras**. Las tres vistas superponen las esquinas detectadas. Mueve e inclina el tablero, varía su distancia y llévalo a los bordes. Cuando una pose aporte información nueva, la app la guardará tras detectar que quedó quieta y enfocada. La cuadrícula de cada cámara muestra las celdas con esquinas en las poses de ajuste. Sigue la indicación bajo las vistas.
4. Alterna poses que llenen la cobertura de una sola cámara con poses donde el tablero se vea en varias. Cada par tiene su propio contador. L0 y R0 deben pertenecer al mismo callback. Las vistas RGB se admiten para un par cuando la recepción al host difiere como máximo 100 ms y el tablero está estable en ambas cámaras. Ese criterio se aplica a poses estáticas y usa tiempos de recepción.
5. Pulsa **Calibrar** cuando el progreso llegue a **Listo para calibrar**. Por cámara se necesitan al menos 9 poses de ajuste, 3 para comparar modelos y 3 reservadas para la validación final. Cada par requiere 9 poses de ajuste y 3 de validación con esquinas comunes. El indicador comprueba también cobertura, cambios de distancia e inclinación de las vistas de ajuste. La interfaz permanece disponible durante el cálculo.

El grabador conserva las capturas originales en SQLite, incluidos los planos grayscale y el JPEG RGB del SDK. La pestaña de adquisición muestra por separado las capturas individuales y las comunes. Si la unidad expone su identificador desde el SDK, se guarda su hash y se verifica antes de admitir poses de otra conexión en la misma sesión. En las unidades que no lo exponen, la identificación depende de la etiqueta física.

## Resultados y repetición

- **Resultados** muestra pinhole y fisheye por cámara, sus métricas de selección, intrínsecos y distorsión, RMS de ajuste, p95 de la validación final y RMS por pose. En **Error de reproyección**, el círculo verde marca la esquina detectada y la cruz naranja su proyección. En **Original y corregida**, la original queda a la izquierda.
- Revisa los tres enlaces, el error p95 de transferencia, el cierre y la alineación de L0–R0 en **Estéreo rectificado**. Las guías corresponden a líneas epipolares y el p95 rectificado se calcula con esquinas comunes de las poses reservadas. Los límites orientativos son 2 px de reproyección, 3 px de transferencia y 1 px en el eje perpendicular a la disparidad. El cierre se señala desde 1° o 10 mm.
- Si la calidad es insuficiente, vuelve a **Adquisición** y añade vistas donde falte diversidad o solapamiento. Cada uso de **Calibrar** crea un intento. Puedes cerrar las cámaras, reabrir después la misma sesión con **Abrir sesión…** y continuar con la misma unidad y el mismo patrón.
- Antes de adoptar un resultado, comprueba la rectificación en otra escena y recupera la escala de un objeto medido por separado. La aplicación guarda los candidatos en la sesión de calibración. Incorporar una calibración en ANDA es una operación aparte.

## Archivos de la sesión

Cada sesión queda en `/Volumes/HumanDev/ANDA/Calibraciones/<fecha-UTC>/`.

| Ruta | Contenido |
| --- | --- |
| `sesion.json`, `unidad.json` | Etiqueta física, dimensiones, versión de software e identificador del SDK cuando está disponible |
| `fuentes/*/session.sqlite3` | Grabaciones originales, con un segmento por conexión |
| `fuentes/*.log` | Mensajes del grabador y diagnóstico de arranque |
| `poses/*.json` | Esquinas, enfoque, partición, pares admitidos y referencias temporales a los eventos originales |
| `intentos/*/poses.json` | Inventario inmutable de las poses utilizadas por el intento |
| `intentos/*/rig.json` | Ópticas, transformaciones, métricas, procedencia, matrices de rectificación y avisos |
| `intentos/*/*.png` | Ejemplos reservados de corrección, reproyección y rectificación |

Las transformaciones siguen los ejes ópticos de OpenCV: +X hacia la derecha, +Y hacia abajo y +Z hacia delante. Para transformar un punto se aplica `p_destino = R @ p_origen + t_m`. Conserva la carpeta completa para mantener las referencias a las grabaciones. Cierra las cámaras antes de copiar una sesión.

El visor se puede comprobar con una grabación existente sin conectar las gafas.

```sh
/Volumes/HumanDev/ANDA/anda-calibracion --replay /Volumes/HumanDev/ANDA/ANDA-Dataset/P01_B01_Cabeza_Estatica
```

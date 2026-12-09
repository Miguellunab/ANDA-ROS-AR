# Calibración ChArUco de las VITURE Luma Ultra

Ejecuta este comando en el Mac de ANDA, con HumanDev montado.

```sh
/Volumes/HumanDev/ANDA/anda-calibracion
```

Si abriste el repositorio desde un ZIP o clon nuevo, usa `./scripts/anda-calibracion` desde su raíz. El lanzador reutiliza Python, Tk, NumPy y OpenCV del entorno ANDA. Al abrir las cámaras por primera vez compila el grabador con el SDK VITURE ya instalado. Se necesita macOS arm64 con las herramientas de Xcode. Si macOS pide acceso a Cámara, habilítalo para ANDA Recorder o Terminal.

## Adquisición

1. Libera las gafas de cualquier otra aplicación o proceso ANDA. Conecta **una sola** Luma Ultra por USB con un cable de datos y comprueba que el encabezado muestre **USB · Luma Ultra detectada**. Apoya las gafas y utiliza un tablero rígido, plano y bien iluminado.
2. Escribe la etiqueta física de la unidad, como `Luma-01` o `Luma-02`. Selecciona el patrón y escribe la longitud real de la barra de 100 mm. El ajuste del patrón escala las dimensiones de cuadro y marcador. El predeterminado es Carta/A4, 5 × 7, cuadros de 25 mm, marcadores de 17,5 mm y `DICT_4X4_50`. La alternativa es A3, con cuadros de 40 mm y marcadores de 28 mm.
3. En **Modo de cámara**, empieza por **RGB sola**. Pulsa **Abrir cámaras** y mueve el tablero. La vista muestra las esquinas detectadas y el ritmo de actualización. La app guarda automáticamente posiciones nuevas cuando el tablero se mantiene enfocado y quieto. La cuadrícula muestra la cobertura de las poses de ajuste.
4. Pulsa **Calibrar** cuando el progreso llegue a **Listo para calibrar**. El modo RGB calcula intrínsecos y distorsión de esa cámara. Cierra la cámara y cambia a **Grayscale L0 sola** o **Grayscale R0 sola** para calibrar una cámara por vez. Puedes hacerlo dentro de la misma sesión.
5. En **Grayscale L0 sola** o **Grayscale R0 sola**, el visor y la grabación conservan el plano seleccionado de Carina. Pulsa **Calibrar** para calcular los intrínsecos y la distorsión de esa cámara. Cierra el visor de cámara y elige la otra para repetir.
6. Para medir la transformación L0→R0 y rectificar las dos cámaras, usa **Grayscale L0 / R0**. Alterna poses hacia los bordes con poses visibles en las dos cámaras. Las poses comunes deben pertenecer al mismo callback del SDK.

Cada cámara necesita al menos 9 poses de ajuste, 3 para comparar modelos y 3 de validación final. Para la transformación L0→R0 se necesitan 9 poses comunes de ajuste y 3 de validación con esquinas comunes. El indicador comprueba cobertura, cambios de distancia e inclinación. Mueve el tablero hacia los bordes que señala la app, varía la distancia y gíralo en ambos ejes.

El grabador conserva las imágenes originales en SQLite. En RGB sola abre la cámara RGB sin iniciar Carina. En Grayscale abre Carina con el callback estéreo del SDK y guarda el plano o par seleccionado. El proveedor RGB permanece cerrado. El visor se actualiza en paralelo a la detección. La detección inicial de RGB usa una imagen reducida y refina las esquinas en los píxeles originales antes del ajuste. Si el SDK expone el ID de la unidad, se verifica al reabrir. RGB sola puede depender de la etiqueta física que elegiste, así que mantén la misma unidad en los dos pasos.

Las transformaciones de RGB a las cámaras grayscale requieren poses compartidas entre ellas. Si necesitas esos enlaces, utiliza aparte el [procedimiento conjunto](../research/stereo_calibration_lab/GUIA-CALIBRACION.md).

## Resultados y repetición

- **Resultados** muestra pinhole y fisheye por cámara, sus métricas de selección, intrínsecos y distorsión, RMS de ajuste, p95 de la validación final y RMS por pose. En **Error de reproyección**, el círculo verde marca la esquina detectada y la cruz naranja su proyección. En **Original y corregida**, la original queda a la izquierda.
- En un intento de grayscale en pareja, revisa la transformación L0→R0, el error p95 de transferencia y la alineación en **Estéreo rectificado**. Las guías corresponden a líneas epipolares y el p95 rectificado se calcula con esquinas comunes de las poses reservadas. Los límites orientativos son 2 px de reproyección, 3 px de transferencia y 1 px en el eje perpendicular a la disparidad.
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

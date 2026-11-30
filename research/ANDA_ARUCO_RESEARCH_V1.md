# ANDA-ROS-AR — Investigación Técnica, Validación Matemática y Auditoría Independiente (V1)

**Fecha:** 2026-11-30  
**Rol:** Agente independiente de investigación, experimentación matemática, validación y auditoría técnica  
**Entorno verificado de pruebas sintéticas:** Contenedor `ros-jazzy` (`osrf/ros:jazzy-desktop`), Python `3.12.3`, OpenCV `4.6.0` (compilado con TBB), NumPy `1.26.4`, SciPy `1.11.4`, `rclpy`, `cv_bridge`, `tf2_ros`, sobre host Fedora Linux (`AMD Ryzen 5 3500U`, 4 núcleos / 8 hilos).  
**Restricciones respetadas:** Ninguna modificación en el repositorio principal (`Simulacion-ANDA`), cero acceso a la webcam física y cero instalaciones globales. Todos los experimentos se ejecutaron en el directorio independiente `/home/miguel/Documentos/anda-aruco-research/` sobre datos e imágenes sintéticas reproducibles.

---

## 1. Resumen ejecutivo

El laboratorio **ANDA-ROS-AR** tiene como objetivo validar con precisión métrica el anclaje de marcas de paso en el suelo mediante una webcam física y un marcador ArUco antes de la llegada de las gafas **VITURE Luma Ultra**. A partir de la auditoría del entorno real de ROS 2 Jazzy y de cinco experimentos matemáticos y computacionales reproducibles (`exp1`–`exp5`), se establecen las siguientes conclusiones clave:

1. **Incompatibilidad de API ArUco entre OpenCV 4.6.0 (`ros-jazzy`) y OpenCV 4.7+ (CRÍTICA):**  
   El paquete `python3-opencv` preinstalado en el contenedor `ros-jazzy` es **OpenCV `4.6.0`**, donde `cv2.aruco.ArucoDetector` y `cv2.aruco.generateImageMarker` **no existen**, y donde `estimatePoseSingleMarkers` aún existe (pero usa internamente estimación iterativa única y difirió en **`4,61°`** respecto a `IPPE_SQUARE` en una vista frontal). En contraste, a partir de **OpenCV `4.7.0+`** (e.g. `pip` en Fedora o Raspberry Pi OS reciente), `estimatePoseSingleMarkers` fue **eliminada** y `detectMarkers`/`DetectorParameters_create` migraron a la API orientada a objetos. Es obligatorio implementar una capa de compatibilidad y usar directamente `cv2.solvePnPGeneric(..., flags=cv2.SOLVEPNP_IPPE_SQUARE)`.

2. **Ambigüedad planar frontal y efecto palanca en las 5 líneas (CRÍTICA):**  
   Para el marcador `DICT_4X4_50` ID `0` de `0,15 m`, la línea 5 situada a `2,75 m` tiene una relación de palanca de **`36,67×`** respecto al semiancho del marcador (`0,075 m`). Un error de **`1°`** en la inclinación del marcador produce **`47,56 mm`** de error 3D y **`4,48–7,61 px`** de desplazamiento en la línea 5. Cerca del plano frontal (`0°–5°`) o a `3,0 m`, la razón de reproyección `e2/e1` de `IPPE_SQUARE` cae a `1,51–2,71` y la tasa de *flips* sin desambiguación alcanza **`22,5%`** a `3,0 m` (`rot_p95 = 52,12°`). La desambiguación temporal/normal reduce los *flips* a **`6,0%`** a `3,0 m` (y **`0,0%`** hasta `2,0 m`), y un filtro **1-Euro en SE(3)** reduce el *jitter* estático cuadro a cuadro en la línea 5 de **`23,74 px` a `6,12 px`** (`~3,9×` menos vibración) manteniendo menor retardo en movimiento en la línea 1 (`8,31 px` frente a `18,77 px` de un EMA fijo).

3. **Recorte 3D obligatorio antes de `cv2.projectPoints` (CRÍTICA):**  
   Si la cámara avanza sobre una línea (`Z_cam <= 0`), llamar directamente a `cv2.projectPoints` sobre vértices en mundo provoca inversión proyectiva (`Z_cam = -0,817 m` proyecta la línea 1 en `v = 44..53 px` en lo alto de la imagen) o explosión polinomial de distorsión (`[-1,77e20, 2,55e20]` cuando `Z_cam ≈ 0`). El recorte poligonal en el plano `Z_cam >= 0,05 m` seguido de subdivisión de bordes elimina el artefacto al 100%.

4. **Calibración: el RMS interno engaña si no hay cobertura periférica (CRÍTICA):**  
   Calibrar con 8 vistas centrales de ajedrez produce un RMS *in-sample* aparentemente bueno (**`0,339 px`**), pero un error real *out-of-sample* de **`29,04 px`** (`36,31 px` en bordes) y **`160,07 mm`** de error de pose ArUco. Con 20 vistas diversas cubriendo esquinas, bordes e inclinaciones, el error cae a **`1,948 px`** y **`5,99 mm`**. Además, cambiar la resolución sin reescalar `K` produce **`801,1 mm`** de error, el encogimiento de impresión del `6%` en el marcador ArUco induce **`76,6 mm`** de error lineal (`1,0638×` en profundidad) y un desplazamiento del `5%` en focal por autoenfoque induce **`57,32 mm`** de error.

5. **Rendimiento y cuello de botella real (IMPORTANTE):**  
   En nuestras mediciones sintéticas `640×480` en PC (`OpenCV 4.6.0` TBB, 4 hilos), **`detectMarkers` consume el `91,8%`** del tiempo total (`15,09 ms` de `16,43 ms`), mientras que `solvePnPGeneric` tarda **`0,027 ms`**, `cvtColor` **`0,091 ms`** y el recorte+proyección+dibujo de las 5 líneas **`1,215 ms`**. El enfoque híbrido (**detección en `320×240` + `cornerSubPix` en ROI `640×480`**) reduce la detección a **`2,90 ms`** (**`4,75×–5,2×` más rápido**) manteniendo **`100%`** de detección y **`0,897°`** de error rotacional mediano. Para Raspberry Pi 4, estas cifras **no son extrapolables directamente** y deben validarse con `15 FPS` o detección híbrida en C++ / `rclcpp` intra-proceso.

6. **Preparación para VITURE Luma Ultra (IMPORTANTE):**  
   La abstracción `PoseProvider` / `PoseSample` en ROS REP-103 permite sustituir ArUco por el SDK 6DoF de VITURE (`Carina`/OpenGL) manteniendo intacto todo el módulo geométrico de las 5 líneas en mundo, migrando únicamente el proyector final de monocular distorsionado (Video-See-Through) a estereoscópico aditivo sobre fondo negro (Optical-See-Through).

---

## 2. Arquitectura recomendada

Para integrarse limpiamente con las convenciones del paquete existente `anda_sim` (ver `docs/integracion-gafas.md` y `src/anda_sim/anda_sim/escena.py#L44`) y evitar acoplar el algoritmo geométrico a la webcam o a OpenCV, se recomienda una arquitectura modular de 4 capas desacopladas en ROS 2 Jazzy:

```mermaid
flowchart LR
    CAM["1. Captura USB/V4L2<br/>640x480 fijo, AF OFF<br/>+ CameraInfo YAML"] -->|"Image (mono8/bgr8)<br/>SensorDataQoS depth=1"| DET["2. PoseProvider (ArUco)<br/>detectMarkers + IPPE_SQUARE<br/>+ Desambiguacion + 1-Euro SE(3)"]
    DET -->|"PoseSample / TF2<br/>odom -> camera_link -> optical<br/>+ /anda/reinicio_seguimiento"| ANC["3. Gestor de Mundo y Anclaje<br/>5 lineas constantes en mundo<br/>Maquina estados: TRACKING/COAST/LOST"]
    ANC -->|"Rectangulos 3D en mundo<br/>+ Pose filtrada"| REN["4. Renderizador AR<br/>Clip Z>=0.05m + Subdividir<br/>VST (projectPoints) o OST (estereo)"]
    CAM -->|"Fondo RGB"| REN
```

### 2.1 Árbol de marcos TF2 (REP-103 y REP-105)

1. **`world` / `marker_0`** *(fijo en el suelo, origen físico del laboratorio)*:  
   - En la convención de mundo ArUco en suelo usada en `exp2`: `+X` derecha, `+Y` dirección de avance del corredor, `+Z` arriba (normal al piso).  
   - Alternativamente, si se alinea `odom` directamente con REP-103 (`+X` frente, `+Y` izquierda, `+Z` arriba), basta aplicar la rotación fija de `90°` alrededor de `+Z` entre `marker_0` y `odom`.
2. **`odom`** *(marco continuo de sesión; coincide con `marker_0` o con el último origen tras `reset_origin()`)*:  
   - Equivalente al `odom` utilizado por `src/anda_sim/anda_sim/lineas.py` y `docs/integracion-gafas.md`.
3. **`camera_link`** *(marco físico del sensor en ROS REP-103: `+X` frente, `+Y` izquierda, `+Z` arriba)*:  
   - Publicado dinámicamente como `odom -> camera_link` (o publicado en `/anda/sensor/pose_captura` como `TransformStamped` con el sello exacto de la imagen, lo cual evita errores de interpolación TF2 cuando hay latencia).
4. **`camera_optical_frame`** *(marco óptico OpenCV/ROS: `+X` derecha, `+Y` abajo, `+Z` frente)*:  
   - Publicado mediante `StaticTransformBroadcaster` (`tf_static`) como hijo de `camera_link` con la rotación exacta verificada en `anda_sim/escena.py:44`:  
     `Quaternion(x=-0.5, y=0.5, z=-0.5, w=0.5)` (y su antípoda equivalente `(0.5, -0.5, 0.5, -0.5)`).

### 2.2 Uso correcto de TF2 vs tópico directo de pose de captura

- **Regla crítica de sincronización:** Nunca consultar `tf_buffer.lookup_transform(..., Time())` ("última disponible") para proyectar sobre un frame de cámara concreto si hay movimiento de cabeza: cualquier desfase de `1–2` frames introduce deslizamiento visual proporcional a la velocidad angular.
- Usar el `header.stamp` exacto de la captura (`Image.header.stamp`) o, preferiblemente en el mismo nodo/proceso compuesto, asociar directamente la `PoseSample` calculada sobre ese frame con la imagen correspondiente antes de renderizar (equivalente al tópico `/anda/sensor/pose_captura` ya previsto en `anda_sim`).

---

## 3. Fundamentos matemáticos

### 3.1 Orden de esquinas ArUco y sistema local del marcador

Verificado empíricamente en OpenCV `4.6.0` (`exp1_pose_estimation.py`) sobre un marcador `DICT_4X4_50` ID `0` frontal: `detectMarkers()` devuelve las 4 esquinas en sentido horario en imagen (desde superior izquierda):

$$
\mathbf{P}_{\text{obj}} =
\begin{bmatrix}
-L/2 & +L/2 & 0 \\
+L/2 & +L/2 & 0 \\
+L/2 & -L/2 & 0 \\
-L/2 & -L/2 & 0
\end{bmatrix}, \quad L = 0{,}15\text{ m}
$$

Esto define un sistema diestro en el marcador con centro geométrico en `(0, 0, 0)`, `+X` a la derecha, `+Y` hacia arriba en el plano del marcador y `+Z` saliendo perpendicularmente hacia la cámara. En nuestro experimento frontal (`K_DEFAULT`, `d=1.0 m`), las esquinas detectadas coincidieron con la proyección exacta con errores de `0,3587 px` por esquina (debido únicamente a discretización de píxel al rasterizar).

### 3.2 Modelo de cámara Pinhole + Brown-Conrady

Dado un punto $\mathbf{X}_c = [X_c, Y_c, Z_c]^T$ en coordenadas ópticas OpenCV ($Z_c > 0$):

$$
x' = \frac{X_c}{Z_c}, \quad y' = \frac{Y_c}{Z_c}, \quad r^2 = x'^2 + y'^2
$$

$$
x'' = x'(1 + k_1 r^2 + k_2 r^4 + k_3 r^6) + 2 p_1 x' y' + p_2 (r^2 + 2 x'^2)
$$

$$
y'' = y'(1 + k_1 r^2 + k_2 r^4 + k_3 r^6) + p_1 (r^2 + 2 y'^2) + 2 p_2 x' y'
$$

$$
u = f_x x'' + c_x, \quad v = f_y y'' + c_y
$$

donde $K = \begin{bmatrix} f_x & 0 & c_x \\ 0 & f_y & c_y \\ 0 & 0 & 1 \end{bmatrix}$ y $D = [k_1, k_2, p_1, p_2, k_3]$ (`plumb_bob` en ROS).

### 3.3 `solvePnP`, `solvePnPGeneric` y `SOLVEPNP_IPPE_SQUARE`

Para un objetivo plano cuadrado, Collins & Bartoli (IJCV 2014) demostraron que la homografía proyectiva admite en general **dos mínimos locales** de pose en $SE(3)$ cuya diferencia corresponde aproximadamente a una reflexión del plano del marcador respecto a la normal de vista:

- `cv2.solvePnP(..., flags=cv2.SOLVEPNP_ITERATIVE)` converge a un único mínimo local y puede quedar atrapado en la solución falsa.
- `cv2.solvePnP(..., flags=cv2.SOLVEPNP_IPPE_SQUARE)` devuelve únicamente la solución de menor error de reproyección (`rvec[0], tvec[0]`).
- **`cv2.solvePnPGeneric(..., flags=cv2.SOLVEPNP_IPPE_SQUARE)`** devuelve `(retval, rvecs, tvecs, reprojectionError)` con **ambas soluciones** $(R_1, \mathbf{t}_1)$ y $(R_2, \mathbf{t}_2)$ ordenadas por error RMS de reproyección $e_1 \le e_2$:

$$
e_j = \sqrt{\frac{1}{4}\sum_{i=1}^{4} \left\| \mathbf{u}_i^{\text{obs}} - \pi(K, D, R_j \mathbf{P}_{\text{obj},i} + \mathbf{t}_j) \right\|_2^2}
$$

**Criterio validado de desambiguación (implementado en `exp1`):**
1. Filtrar por cheiralidad: descartar soluciones con $t_z \le 0$.
2. Evaluar la razón de ambigüedad $\rho = e_2 / \max(e_1, 10^{-9})$:
   - Si $\rho \ge 2{,}2$, la solución `0` es geométricamente inequívoca.
   - Si $\rho < 2{,}2$ (típico cuando la inclinación respecto a la cámara es $< 8^\circ$ o la distancia $\ge 2{,}0\text{ m}$), elegir la solución que minimice la distancia geodésica rotacional respecto a la pose válida anterior $T_{\text{prev}}$ (y, opcionalmente, consistencia con la normal esperada del suelo).

### 3.4 Inversión exacta en $SE(3)$, Rodrigues y Cuaterniones

La salida de `solvePnPGeneric` es `T_cam_marker` ($^{C}T_{M}$), que transforma puntos del marco del marcador al marco óptico de la cámara. Para obtener la pose de la cámara en el mundo del marcador (`T_marker_cam` $= {}^{M}T_{C} = ({}^{C}T_{M})^{-1}$), **no** se debe usar `np.linalg.inv` genérica sin validar ortogonalidad; se explota la estructura exacta de $SE(3)$:

$$
T = \begin{bmatrix} R & \mathbf{t} \\ \mathbf{0}^T & 1 \end{bmatrix} \implies T^{-1} = \begin{bmatrix} R^T & -R^T \mathbf{t} \\ \mathbf{0}^T & 1 \end{bmatrix}
$$

Verificado en `exp1`: error máximo de inversión $|T \cdot T^{-1} - I|_\infty = 1{,}38 \times 10^{-17}$.

- **Rodrigues $\leftrightarrow R$:** `cv2.Rodrigues` convierte $\mathbf{r} = \theta \hat{\mathbf{u}}$ en $R = I + \sin\theta [\hat{\mathbf{u}}]_\times + (1-\cos\theta)[\hat{\mathbf{u}}]_\times^2$.
- **$R \leftrightarrow q_{xyzw}$:** Conversión mediante el método de Shepperd (verificada frente a `scipy.spatial.transform.Rotation` con diferencia `0.0`).
- **Doble cobertura $q \equiv -q$:** Al filtrar o interpolar cuaterniones (SLERP / 1-Euro), si $\mathbf{q}_1 \cdot \mathbf{q}_2 < 0$, debe invertirse $\mathbf{q}_2 \leftarrow -\mathbf{q}_2$ antes de interpolar; de lo contrario, el filtro recorre el arco largo de $360^\circ - \Delta\theta$ generando giros bruscos.

### 3.5 Matrices exactas de cambio de base: OpenCV $\leftrightarrow$ ROS REP-103 $\leftrightarrow$ OpenGL

Definiciones de ejes de cámara:
- **OpenCV óptico:** $+X$ derecha, $+Y$ abajo, $+Z$ frente.
- **ROS REP-103 (`camera_link`):** $+X$ frente, $+Y$ izquierda, $+Z$ arriba.
- **OpenGL cámara:** $+X$ derecha, $+Y$ arriba, $-Z$ frente ($+Z$ hacia atrás).

Las matrices de cambio de coordenadas de vectores ($\mathbf{v}_{\text{dst}} = R_{\text{dst}\leftarrow\text{src}} \mathbf{v}_{\text{src}}$) son:

$$
R_{\text{ROS}\leftarrow\text{CV}} =
\begin{bmatrix}
0 & 0 & 1 \\
-1 & 0 & 0 \\
0 & -1 & 0
\end{bmatrix}, \quad
R_{\text{GL}\leftarrow\text{CV}} =
\begin{bmatrix}
1 & 0 & 0 \\
0 & -1 & 0 \\
0 & 0 & -1
\end{bmatrix}, \quad
R_{\text{ROS}\leftarrow\text{GL}} =
\begin{bmatrix}
0 & 0 & -1 \\
-1 & 0 & 0 \\
0 & 1 & 0
\end{bmatrix}
$$

El cuaternión correspondiente a $R_{\text{ROS}\leftarrow\text{CV}}$ es `[-0.5, 0.5, -0.5, 0.5]` (idéntico módulo signo al definido en `src/anda_sim/anda_sim/escena.py:44`). Para transformar una pose completa $T \in SE(3)$ entre convenciones de cuerpo, se aplica cambio de base por similitud: $T_{\text{ROS}} = C \, T_{\text{GL}} \, C^{-1}$ con $C = \text{diag}(R_{\text{ROS}\leftarrow\text{GL}}, 1)$ (error de ida y vuelta verificado en `exp5`: `0.0`).

### 3.6 Anclaje en mundo, recorte `Z_cam >= z_near` y factor de palanca

Las 5 líneas verdes permanecen **constantes** en el marco del mundo del marcador ($Z_W = 0$), definidas para $k \in \{1, 2, 3, 4, 5\}$ con $y_k = 0{,}55 \cdot k\text{ m}$, ancho $W = 0{,}80\text{ m}$ ($x \in [-0{,}40, +0{,}40]$) y grosor $t = 0{,}05\text{ m}$ ($y \in [y_k - 0{,}025, y_k + 0{,}025]$).

Para renderizar sobre un frame con pose estimada $T_{\text{cam}\leftarrow\text{world}}$:
1. Transformar los 4 vértices al marco óptico de cámara: $\mathbf{P}_c = R_{cw}\mathbf{P}_w + \mathbf{t}_{cw}$.
2. **Recortar el polígono 3D** con Sutherland-Hodgman contra el semiespacio $Z_c \ge z_{\text{near}}$ (e.g. $0{,}05\text{ m}$). Si quedan $< 3$ vértices, la línea está detrás de la cámara y no se dibuja.
3. **Subdividir cada borde** (e.g. 6–10 muestras por segmento) para que la línea ancha siga la curvatura de la distorsión radial de la lente tras `cv2.projectPoints`.
4. Proyectar con `cv2.projectPoints(pts_cam, rvec=0, tvec=0, K, D)`.

**Factor de palanca geométrico:** El semiancho del marcador es $r_m = 0{,}075\text{ m}$ y la línea 5 está a $y_5 = 2{,}75\text{ m}$, lo que genera un brazo de palanca de $y_5 / r_m = \mathbf{36{,}67\times}$. Un error de rotación $\Delta\theta$ del marcador provoca un desplazamiento 3D aproximado $\Delta s \approx y_5 \sin(\Delta\theta)$ (`47,56 mm` para $\Delta\theta = 1^\circ$).

---

## 4. Procedimiento de calibración

### 4.1 Patrón recomendado y comparación técnica

| Criterio | Tablero de Ajedrez (`9×6` esquinas internas) | Tablero ChArUco (`7×5` o `8×6`, `DICT_4X4_50`) |
| --- | --- | --- |
| **Visibilidad requerida** | **Estricta:** exige ver las 54 esquinas; si falta 1 esquina, descarta la imagen completa. | **Parcial:** permite oclusiones y cortar bordes del tablero para muestrear esquinas del sensor. |
| **Ambigüedad de simetría** | Riesgo en rotaciones de $180^\circ$ si es cuadrado (`8×8`); usar siempre dimensiones asimétricas (p. ej. `9×6`). | Nula: cada marcador tiene ID único. |
| **Precisión potencial (20+ vistas válidas)** | Excelente (`1,95 px` *out-of-sample* en `exp3`), pero difícil de capturar en los bordes para un principiante. | Alta cuando hay densidad suficiente (`7×5` tiene 24 esquinas; se recomienda `8×6` o `9×6` con 35–40 esquinas internas para máxima densidad + bordes). |
| **API en ROS 2 `camera_calibration`** | Soportado nativamente en GUI (`ros2 run camera_calibration cameracalibrator --size 9x6 --square 0.025`). | Soportado nativamente en jazzy (`--pattern charuco`) o mediante script OpenCV (`calibrateCameraCharuco`). |

**Recomendación práctica para V1:**
- **Si el usuario usará el asistente estándar de ROS 2 (`cameracalibrator`)**: usar **Ajedrez `9×6` esquinas internas** (`10×7` cuadros de `25 mm`, área útil `250 × 175 mm`, entra en hoja A4/Carta apaisada), imponiendo **captura guiada de bordes e inclinaciones**.
- **Si Codex implementa un script guiado propio en Python**: preferir **ChArUco `8×6` cuadros (`DICT_4X4_50`, cuadro `28 mm`, marcador `21 mm`)**, ya que permite capturar muestras válidas pegadas a las 4 esquinas del sensor sin perder el frame completo.

### 4.2 Guía paso a paso para principiantes (ejecutable por el usuario)

1. **Preparación física del patrón (CRÍTICO):**
   - Imprimir el patrón en papel mate en impresora láser o inyección de buena calidad a **escala 100% real ("Tamaño real / Sin escalar")**. Desactivar explícitamente *"Ajustar a página"* o *"Reducir para ajustar"*.
   - Pegar la hoja completamente plana sobre una superficie rígida (cartón pluma, tabla MDF o vidrio/acrílico; nunca sostenerla doblada en la mano).
   - **Medir con regla milimetrada** la longitud de `8` o `9` cuadros seguidos y dividir entre el número de cuadros. Verificar que la medida real coincida con el parámetro declarado (`0,0250 m` ± `0,2 mm`).
   - *Nota sobre pantalla externa:* Se puede mostrar temporalmente el patrón o un marcador ArUco en una pantalla externa mate **solo para verificar que el detector funciona**, pero **no es recomendable calibrar definitivamente sobre un monitor** si el vidrio refleja luz, tiene curvatura o introduce error de tamaño de píxel/escalado del sistema operativo; además para las pruebas de caminata con ArUco en el suelo se requiere el marcador físico impreso.
2. **Congelar parámetros de la cámara antes de capturar (CRÍTICO):**
   - Fijar la resolución exacta de operación (e.g. **`640×480`**) en `v4l2-ctl` o el driver ROS (`image_width=640`, `image_height=480`).
   - **Desactivar el autoenfoque** si la webcam dispone de él (`v4l2-ctl -d /dev/videoX -c focus_automatic_continuous=0` y fijar `focus_absolute` enfocado entre `1,0 m` y `1,5 m`, distancia típica de caminata). Si se deja el autoenfoque activo, un cambio del `5%` en la distancia focal efectiva introduce **`57,3 mm`** de error en profundidad (`exp3`).
   - Fijar exposición manual o evitar desenfoque por movimiento (*motion blur*) usando buena iluminación.
3. **Protocolo de captura (20 a 25 muestras válidas):**
   - Capturar pausando `~0,5 s` en cada pose (evitar *motion blur*):
     - **5 muestras frontales/cercanas** en centro y desplazadas hacia izquierda, derecha, arriba y abajo.
     - **8 muestras en las 4 esquinas** de la imagen (asegurando cubrir la periferia del sensor).
     - **8–12 muestras inclinadas** (`25°–40°` en cabeceo y guiñada) a dos distancias distintas (`~0,45 m` y `~0,80 m`), evitando poses estrictamente frontales repetitivas.
4. **Cálculo y exportación YAML ROS:**
   - Ejecutar `cv2.calibrateCamera` (modelo `plumb_bob` de 5 parámetros `[k1, k2, p1, p2, k3]`) o `cameracalibrator` y guardar el archivo YAML compatible con `camera_info_manager` (ver ejemplo validado en [`outputs/sample_camera_info.yaml`](outputs/sample_camera_info.yaml)).

### 4.3 Formato YAML compatible con ROS 2 (`camera_info_manager`)

```yaml
image_width: 640
image_height: 480
camera_name: anda_webcam_640x480
camera_matrix:
  rows: 3
  cols: 3
  data: [615.0, 0.0, 318.0, 0.0, 617.0, 242.0, 0.0, 0.0, 1.0]
distortion_model: plumb_bob
distortion_coefficients:
  rows: 1
  cols: 5
  data: [-0.28, 0.09, 0.001, -0.001, -0.02]
rectification_matrix:
  rows: 3
  cols: 3
  data: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
projection_matrix:
  rows: 3
  cols: 4
  data: [615.0, 0.0, 318.0, 0.0, 0.0, 617.0, 242.0, 0.0, 0.0, 0.0, 1.0, 0.0]
```

### 4.4 Criterios objetivos para aprobar la calibración

Una calibración se considera **apta para las primeras pruebas de anclaje** solo si cumple **todos** estos umbrales objetivos (no basta el RMS por sí solo):

1. **Error RMS de reproyección (*in-sample*):** `< 0,50 px` (ideal `< 0,35 px`) con `>= 20` vistas válidas.
2. **Cobertura espacial verificada:** al menos `15%` de los puntos detectados deben ubicarse en la corona exterior ($r > 0{,}70\,R_{\max}$) y existir inclinaciones $\ge 25^\circ$ en ambos ejes (X e Y).
3. **Coherencia física de intrínsecos:** $|c_x - W/2| < 0{,}08\,W$, $|c_y - H/2| < 0{,}08\,H$, $0{,}97 < f_x / f_y < 1{,}03$.
4. **Prueba de rectitud visual (`undistort`):** al pasar una imagen con líneas rectas largas en los bordes por `cv2.undistort`, los bordes no deben curvarse hacia dentro ni hacia fuera ("efecto bigote" por sobreajuste de $k_2, k_3$).
5. **Prueba métrica de distancia con ArUco ID 0 (`0,15 m`):** colocar el marcador medido con regla a exactamente `1,00 m` y `1,50 m` medidos con cinta métrica desde la lente (con inclinación `~25°`). La distancia euclidiana estimada $\|\mathbf{t}\|$ debe tener un error **`< 3%`** (`±30 mm` a `1,0 m`) tanto en el centro como cerca de una esquina de la imagen.

---

## 5. Resultados experimentales reproducibles

Todos los scripts residen en `/home/miguel/Documentos/anda-aruco-research/scripts/` y pueden reproducirse exactamente dentro del contenedor `ros-jazzy` con:
```bash
podman exec ros-jazzy bash -c 'source /opt/ros/jazzy/setup.bash && python3 /home/miguel/Documentos/anda-aruco-research/scripts/<script>.py'
```

### 5.1 Experimento 1 — Estimación de pose y ambigüedad planar (`exp1_pose_estimation.py`)

**Parámetros:** `L = 0,15 m`, `K_DEFAULT` (`640×480`, `fx=615, fy=617, cx=318, cy=242`), `D=[-0.28, 0.09, 0.001, -0.001, -0.02]`, `200` ensayos Monte Carlo por condición (`seed=42`).

#### A. Barrido por ángulo de inclinación (`d = 1,2 m`, ruido `σ = 0,35 px`)

| Inclinación (°) | Mediana `e2/e1` | `IPPE_0` Flips (>20°) | `IPPE_0` Rot p95 (°) | `IPPE + Desambig.` Flips | `IPPE + Desambig.` Rot p95 (°) | `ITERATIVE` Rot p95 (°) | `SQPNP` Flips |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| **0,0°** | `1,86` | `0,0%` | `10,00°` | `0,0%` | `10,00°` | `8,92°` | `0,0%` |
| **2,0°** | `2,17` | `0,0%` | `13,11°` | `0,0%` | `10,01°` | `11,02°` | `0,0%` |
| **5,0°** | `2,71` | `0,0%` | `14,23°` | `0,0%` | `7,37°` | `10,94°` | `1,0%` |
| **10,0°** | `3,99` | `0,5%` | `4,88°` | `0,0%` | `4,63°` | `4,33°` | `6,5%` |
| **20,0°** | `8,02` | `0,0%` | `2,47°` | `0,0%` | `2,47°` | `2,38°` | `3,5%` |
| **30,0°** | `12,11` | `0,0%` | `1,70°` | `0,0%` | `1,70°` | `1,74°` | `0,0%` |
| **45,0°** | `15,36` | `0,0%` | `1,13°` | `0,0%` | `1,13°` | `1,16°` | `0,0%` |
| **60,0°** | `19,06` | `0,0%` | `0,94°` | `0,0%` | `0,94°` | `0,91°` | `0,0%` |

#### B. Barrido por distancia y ruido donde aparece la inversión de pose (*flips*)

| Condición | Mediana `e2/e1` | `IPPE_0` Flips | `IPPE_0` Rot p95 (°) | `IPPE + Desambig.` Flips | `IPPE + Desambig.` Rot p95 (°) | `ITERATIVE` Flips | `SQPNP` Flips |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `tilt=25°, d=0,6 m, σ=0,35 px` | `35,09` | `0,0%` | `1,09°` | `0,0%` | `1,09°` | `0,0%` | `0,0%` |
| `tilt=25°, d=2,0 m, σ=0,35 px` | `3,72` | `1,5%` | `3,62°` | `0,0%` | `3,54°` | `1,0%` | `30,0%` |
| `tilt=25°, d=3,0 m, σ=0,35 px` | `2,03` | **`22,5%`** | **`52,12°`** | **`6,0%`** | `46,02°` | `23,5%` | **`50,5%`** |
| `tilt=25°, d=1,2 m, σ=1,50 px` | `2,54` | **`9,0%`** | **`51,26°`** | **`2,0%`** | **`9,55°`** | `9,5%` | **`35,5%`** |
| `tilt=2°, d=1,2 m, σ=1,50 px` | `1,68` | **`14,0%`** | `22,11°` | **`6,5%`** | `20,54°` | `12,5%` | `17,0%` |

**Interpretación:** A partir de `2,0 m` (o con ruido `>= 0,75 px`), la relación `e2/e1` cae por debajo de `3,8` y tanto `IPPE_0` como `ITERATIVE` y especialmente `SQPNP` sufren saltos rotacionales catastróficos (`>20°`–`52°`). La desambiguación basada en continuidad temporal (`ratio < 2.2`) recorta drásticamente las inversiones.

### 5.2 Experimento 2 — Anclaje espacial de 5 líneas (`exp2_line_anchoring.py`)

- **Invarianza en mundo:** Verificada estrictamente (`assert np.array_equal`), las 5 líneas (`y ∈ {0.55, 1.10, 1.65, 2.20, 2.75} m`, `ancho=0.80 m`, `grosor=0.05 m`) permanecen inmutables en `T_world`.
- **Rotación pura:** Error de deslizamiento en ida y vuelta `SE(3)` = `0,0 px`; un error de `1°` en cabeceo desliza las líneas `1` a `5` en `[1,96, 3,92, 5,46, 6,60, 7,42] px`.
- **Secuencia temporal 90 frames @ 30 FPS (`σ = 0,45 px`):**

| Método | Jitter frame-a-frame L5 estático (px) | RMSE estático L1 (px) | RMSE estático L5 (px) | Error en movimiento rápido L1 (px) |
| --- | ---: | ---: | ---: | ---: |
| **Sin filtro (Raw)** | `23,74` | `8,84` | `42,26` | `4,79` |
| **EMA fijo (`α = 0,30`)** | `6,72` | `7,43` | `34,53` | `18,77` *(alto retardo)* |
| **1-Euro SE(3)** (`pos:1.2/4.0`, `rot:1.0/0.3`) | **`6,12`** | **`6,65`** | `34,78` | **`8,31`** *(2,26× menos retardo que EMA)* |

- **Compuerta de rechazo (*Outlier Gate*):** Rechazó 100% de las poses corruptas: esquinas desplazadas (`reproj = 3,38 px > 2,5 px`), flip inyectado de `45°` (`kinematic_jump_rejected > 25°`), y cheiralidad negativa `Z = -0,8 m` (`invalid_cheirality`).
- **Geometría detrás de la cámara (`Z_cam <= 0`):** Con la cámara en `y = 1,35 m`, la línea 1 (`y = 0,55 m`) tiene `Z_cam ∈ [-0,817, -0,767] m`. Sin recorte, `cv2.projectPoints` devolvió `[[591.7, 53.4], [43.2, 52.9], [28.6, 44.0], [606.3, 44.4]]` dibujando un artefacto invertido gigante cruzando toda la pantalla ([`exp2_behind_cam_bug.png`](outputs/exp2_behind_cam_bug.png)); con recorte `Z_cam >= 0,05 m`, la línea 1 se descarta limpiamente y las líneas visibles se curvan correctamente ([`exp2_behind_cam_clipped.png`](outputs/exp2_behind_cam_clipped.png)). Las 4 perspectivas de anclaje están en [`exp2_anchoring_views.png`](outputs/exp2_anchoring_views.png).

### 5.3 Experimento 3 — Calibración, resolución, escala y autoenfoque (`exp3_calibration_validation.py`)

| Experimento | Vistas usadas | RMS *in-sample* | RMSE *out-of-sample* | RMSE periferia (`r>0.7R`) | Error `fx` (px) | Error pose ArUco periferia |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| **Ajedrez 8 vistas centrales** | `8` | `0,339 px` | **`29,038 px`** | **`36,311 px`** | `-85,89` | **`160,07 mm`** (`1,64°`) |
| **Ajedrez 24 poses agresivas (recortadas)** | `8` *(16 descartadas)* | `0,349 px` | **`158,510 px`** | **`326,946 px`** | `-1,03` | **`138,37 mm`** (`9,61°`) |
| **Ajedrez 20 vistas diversas válidas** | `20` | `0,340 px` | **`1,948 px`** | **`2,082 px`** | `+1,83` | **`5,99 mm`** (`0,28°`) |
| **ChArUco 7×5 (24 poses agresivas)** | `20` *(parciales)* | `0,325 px` | `7,180 px` | `7,623 px` | `+6,10` | `20,35 mm` (`0,74°`) |

*(Verificación adicional en OpenCV 4.6.0 con imágenes sintéticas reales ChArUco: `calibrateCameraCharuco` funcionó correctamente con 6 vistas parciales obteniendo `charuco_rms_px = 0,335 px`.)*

**Impacto cuantificado de errores operativos comunes:**
- **Subir a `1280×960` sin reescalar `K`:** `801,1 mm` de error traslacional y `43,05°` de error rotacional.
- **Reescalar isotrópicamente `K × 2` en `1280×960`:** `0,0000 mm` y `0,0000°` (exacto si es el mismo FOV 4:3).
- **Cambiar de `640×480` (4:3) a `1280×720` (16:9) multiplicando `fy` por `720/480=1,5`:** **`210,7 mm`** y **`36,21°`** de error (porque el recorte 16:9 cambia `cy` y mantiene la razón de aspecto de píxel de `1280×960`).
- **Impresión encogida al `94%` en tablero de calibración:** `max |ΔK| = 0,00017 px`, `max |ΔD| = 2e-6` (**no** corrompe `K` ni `D`, solo escala los `tvec` de calibración `1,0638×`).
- **Impresión encogida al `94%` en el marcador ArUco (`0,141 m` reales vs `0,150 m` declarados):** **`76,6 mm`** de error de profundidad a `1,2 m` (`depth_ratio = 1,0638×`).
- **Autoenfoque `+5%` en `fx, fy`:** **`57,32 mm`** de error en profundidad (`depth_ratio = 0,9522×`).

### 5.4 Experimento 4 — Rendimiento sintético en Fedora / `ros-jazzy` (`exp4_performance_benchmark.py`)

> **Advertencia metodológica:** Todas las mediciones siguientes son **propias** sobre lotes de 40 imágenes sintéticas texturadas en **AMD Ryzen 5 3500U (x86_64, OpenCV 4.6.0 TBB, Python 3.12.3)**. **No son equivalentes** a Raspberry Pi 4 (ARM Cortex-A72).

| Configuración (`640×480` salvo indicación) | Mediana (ms) | p95 (ms) | FPS máx. teórico | Ratio CPU/Wall | Error rot. mediano |
| --- | ---: | ---: | ---: | ---: | ---: |
| `setNumThreads(1)` (`SUBPIX`) | `27,50` | `32,79` | `36,4` | `0,99` | — |
| `setNumThreads(2)` (`SUBPIX`) | `19,76` | `21,82` | `50,6` | `1,64` | — |
| **`setNumThreads(4)` (`SUBPIX`)** | **`14,17`** | **`17,60`** | **`70,6`** | `2,57` | `0,894°` (`1,96 mm`) |
| `setNumThreads(8)` (`SUBPIX` - con SMT) | `15,58` | `19,28` | `64,2` | `2,75` | — |
| `CORNER_REFINE_NONE` | `14,25` | `15,93` | `70,2` | `2,64` | `1,165°` (`6,28 mm`) |
| `CORNER_REFINE_CONTOUR` | `14,19` | `16,66` | `70,5` | `2,63` | `0,714°` (`6,89 mm`) |
| `CORNER_REFINE_APRILTAG` | `84,63` | `93,82` | `11,8` | `1,01` | `0,711°` (`3,32 mm`) |
| `320×240` (`SUBPIX`) | `4,64` | `5,21` | `215,7` | `2,64` | — |
| **Híbrido (`320×240` detect + `640×480` `cornerSubPix`)** | **`2,90`** | **`3,83`** | **`344,8`** | `2,68` | **`0,897°`** (`100%` det.) |
| `1280×720` (`SUBPIX`) | `35,43` | `39,63` | `28,2` | `2,70` | — |

**Desglose por etapa (`640×480` completo con `SUBPIX`):**
- `cvtColor` BGR→Gray: `0,091 ms` (Nota: `detectMarkers` acepta BGR y convierte internamente; en nuestro ensayo `bgr_direct` `14,38 ms` vs `cvtColor+detect` `13,98 ms`, prácticamente idéntico, pero transportar `mono8` por ROS ahorra **3× ancho de banda** y reduce `cv_bridge` round-trip de **`0,334 ms` a `0,098 ms`**).
- `detectMarkers` (tuned + SUBPIX): `15,093 ms` (`91,8%` del pipeline).
- `solvePnPGeneric(IPPE_SQUARE)`: `0,027 ms` (`0,16%`).
- Recorte + `projectPoints` + dibujo 5 líneas: `1,215 ms` (`7,4%`).
- **Total en proceso:** `16,426 ms` (cumple `30 FPS` = `33,3 ms` y `15 FPS` = `66,7 ms` en Ryzen 5 3500U).

### 5.5 Experimento 5 — Interfaz VITURE y proyección estereoscópica (`exp5_viture_interface_prototype.py`)

- **Error de ida y vuelta `SE(3)` bajo similitud `OpenCV <-> ROS REP-103 <-> OpenGL`:** `0,0` (`< 1e-12`).
- **Ciclo de vida `ArucoPoseProvider`:** `tracking` (epoch 0) → `reset_origin()` → `tracking` en `[0, 0, 0]` relativo (epoch 1) → pérdida de `267 ms` → `lost` (`confidence=0.0`) → recuperación → `relocalized` (`confidence=0.928`).
- **Reutilización estereoscópica OST (`IPD = 0,064 m`, `52°` diagonal, `16:10`, fondo negro aditivo):** Paralaje estéreo medido de Línea 1 (`0,55 m`) a Línea 5 (`2,75 m`) = **`[24,92, 20,52, 17,44, 15,16, 13,42] px`** en vista previa `640×400` ([`exp5_ost_stereo_sbs.png`](outputs/exp5_ost_stereo_sbs.png)).

---

## 6. Riesgos técnicos

| Riesgo | Severidad | Probabilidad | Causa raíz | Mitigación |
| --- | --- | --- | --- | --- |
| **Fallo de arranque por API OpenCV 4.6 vs 4.7+** | **CRÍTICA** | **Alta** | `ros-jazzy` trae OpenCV 4.6 (`detectMarkers` libre), mientras `pip` trae 4.7+ (`ArucoDetector`, sin `estimatePoseSingleMarkers`). | Capa de compatibilidad `aruco_compat.py` + usar siempre `solvePnPGeneric(IPPE_SQUARE)`. |
| **Inversión brusca de las líneas (*flip* IPPE)** | **CRÍTICA** | **Alta** | Marcador casi frontal (`<8°`) o lejos (`≥2 m`) iguala `e1 ≈ e2` (`22,5%` flips a `3 m`). | Inclinación natural de caminata (`20°–45°`), `solvePnPGeneric` + desambiguación temporal + *outlier gate*. |
| **Polígonos invertidos / crash cuando `Z_cam <= 0`** | **CRÍTICA** | **Alta** | Al caminar sobre la Línea 1, `cv2.projectPoints` divide por `Z <= 0` o dispara el polinomio de distorsión (`1e20`). | Recorte 3D Sutherland-Hodgman en `Z_cam >= 0,05 m` antes de `cv2.projectPoints`. |
| **Congelación de líneas al perder el marcador** | **CRÍTICA** | **Media-Alta** | En pacientes con Parkinson, mantener líneas fijas en pantalla (*head-locked*) al perder el tracking induce confusión motora/tropiezo. | Máquina de estados: `COAST_FADE` máx. `200 ms` desvaneciendo opacidad → `LOST` oculta líneas. |
| **Calibración inválida por AF / cambio de resolución / escala** | **CRÍTICA** | **Alta** | Autoenfoque altera `f` (`57 mm` error), recorte 16:9 cambia `cy` (`211 mm`), impresión 94% encoge escala (`77 mm`). | Bloquear AF y resolución en arranque; validar YAML por resolución; medir el marcador impreso con regla. |
| **Amplificación de ruido en Línea 5 (`36,7×`)** | **IMPORTANTE** | **Alta** | Brazo de palanca `2,75 m / 0,075 m`. | `CORNER_REFINE_SUBPIX` + filtro 1-Euro en `SE(3)` + limitar alcance o usar marcador `0,20 m` / multimarcador en v2. |
| **Saturación de CPU en Raspberry Pi 4** | **IMPORTANTE** | **Alta** | `detectMarkers` a `640×480` en 30 FPS + copias `cv_bridge` entre procesos Python. | Usar `15 FPS` o pipeline híbrido `320×240 + ROI subpix` (`~5×` más rápido), `mono8`, `SensorDataQoS(depth=1)` y C++ intra-proceso si hace falta. |

---

## 7. Recomendaciones de rendimiento

### 7.1 Distinción entre benchmarks propios y datos publicados de terceros

- **Datos propios (sintéticos, Fedora PC, Ryzen 5 3500U x86_64, OpenCV 4.6.0 TBB):** `detectMarkers` `640×480` `SUBPIX` = `14,17 ms` (4 hilos) y `27,50 ms` (1 hilo); pipeline completo con `cv_bridge` = `16,76 ms` (`< 33,3 ms`, viable a 30 FPS en PC); híbrido `320×240 + ROI 640×480` = `2,90 ms`.
- **Datos publicados de terceros (Raspberry Pi 4 Cortex-A72 64-bit, `640×480`):** Las referencias comunitarias reportan **`25–35 FPS` (`~28–40 ms`)** para detección ArUco aislada con captura V4L2/Picamera2 eficiente y **`60–90%` de carga en 2 núcleos** (cayendo a **`12–18 FPS` (`55–83 ms`)** si hay renderizado pesado o captura subóptima). **Nunca asumir que el presupuesto de `16,76 ms` en Ryzen 5 se cumplirá en RPi 4** sin medir directamente sobre la Pi 4.

### 7.2 Estrategia recomendada para CPU, Python vs C++ y ROS 2

1. **Tasa objetivo inicial:** Arrancar a **`15 FPS` (`66,7 ms` de presupuesto)** si el destino es Raspberry Pi 4, o **`30 FPS`** en Fedora PC. `15 FPS` reduce a la mitad la carga térmica y de CPU sin comprometer el anclaje en caminata lenta.
2. **Hilos de OpenCV:** Fijar explícitamente `cv2.setNumThreads(4)` (igual al número de núcleos **físicos**; en `exp4`, subir a 8 hilos con SMT empeoró la mediana de `14,17 ms` a `15,58 ms`). Si conviven varios nodos pesados en RPi 4, limitar a `2` hilos para evitar contención.
3. **Detección híbrida en pirámide (`320×240` → `cornerSubPix` en `640×480`):** Si en RPi 4 `detectMarkers` supera `25 ms`, adoptar el pipeline híbrido validado en `exp4` (`4,75×` más rápido que `640×480` completo manteniendo precisión subpíxel en `640×480`). Nota: verificar rango máximo de detección (`minMarkerPerimeterRate`) para marcadores lejanos (`>2 m`), donde el marcador en `320×240` mide menos de `15 px`.
4. **Refinamiento de esquinas:** Usar **`CORNER_REFINE_SUBPIX`** (más rápido que `NONE` en `exp4`: `13,79 ms` vs `14,25 ms`, y mejor traslación `1,96 mm` vs `6,28 mm`). Prohibir `CORNER_REFINE_APRILTAG` en tiempo real (`84,63 ms` = `11,8 FPS`, un solo hilo).
5. **Python vs C++:** Para OpenCV puro (`detectMarkers` + `solvePnPGeneric`), la diferencia Python vs C++ es pequeña (`< 5–10%`) porque el núcleo se ejecuta en C++/SIMD. **La diferencia real en ROS 2 está en el transporte:** en `rclpy` **no existe zero-copy real** entre nodos; en `rclcpp` con `ComponentContainer` + `use_intra_process_comms(true)` + `std::unique_ptr<sensor_msgs::msg::Image>` se evitan serialización DDS y copias de memoria. Para ANDA-ROS-AR en Fedora, Python en **un único nodo integrado** (o máximo 2 nodos con `mono8`) es suficiente para V1; para RPi 4 en producción, migrar el nodo captura+ArUco a C++ compuesto.
6. **QoS y `cv_bridge`:**
   - Usar `QoSProfile(reliability=BEST_EFFORT, history=KEEP_LAST, depth=1, durability=VOLATILE)` (`SensorDataQoS` ajustado a **`depth=1`**, no `5`), para descartar frames viejos y evitar acumulación de latencia (*bufferbloat*).
   - Evitar `cv2_to_imgmsg`/`imgmsg_to_cv2` redundantes: si captura, detección y render viven en el mismo proceso durante V1, pasar referencias NumPy directamente y publicar solo imágenes de depuración cuando haya suscriptores (`count_subscribers() > 0`). Si se separan nodos, transportar `mono8` para el detector (`0,098 ms` round-trip vs `0,334 ms` `bgr8`).
7. **Métricas obligatorias de instrumentación:** Loguear en consola/tópico JSON cada segundo: `fps_efectivo`, `latencia_p50_p95_ms` (`t_render - t_captura_mono`), `tasa_deteccion_pct`, `reproj_err_px`, y `jitter_estatico_l5_px` (desviación estándar de esquina de Línea 5 con cámara fija en trípode).

---

## 8. Interfaz genérica de posicionamiento e integración futura con VITURE

### 8.1 Contrato `PoseProvider` / `PoseSample`

Implementado y probado en [`scripts/exp5_viture_interface_prototype.py`](scripts/exp5_viture_interface_prototype.py). Cualquier fuente de pose (`ArucoPoseProvider`, `ViturePoseProvider`) entrega un `PoseSample` inmutable en convención **ROS REP-103** (`+X` frente, `+Y` izquierda, `+Z` arriba):

- **`stamp_ns` (ROS Clock):** Sello de tiempo de captura del frame/muestra para sincronizar con sensores y `rosbag2`.
- **`monotonic_ns` (`CLOCK_MONOTONIC`):** Para calcular `dt` del filtro 1-Euro y timeouts de pérdida sin saltos si NTP/sistema ajusta el reloj.
- **`state` (`TrackingState`):** `UNINITIALIZED`, `TRACKING`, `DEGRADED` (*coast* breve ≤ 200 ms), `LOST`, `RELOCALIZED`.
- **`confidence` (`0.0–1.0`) y `reproj_error_px`:** Permite al renderizador modular opacidad o degradar suavemente.
- **`epoch_id` (entero incremental):** Se incrementa en cada `reset_origin()` o pérdida irrecuperable; equivale al tópico `/anda/reinicio_seguimiento` de `anda_sim` para invalidar anclajes previos.
- **`get_extrinsics()`:** Expone `T_camera_link_to_optical` en webcam o `T_glasses_link_to_left_eye` / `right_eye` (`IPD`) en gafas estéreo.

### 8.2 Video-See-Through (Webcam) vs Optical-See-Through (VITURE Luma Ultra)

| Aspecto | Webcam V1 (Video-See-Through) | VITURE Luma Ultra (Optical-See-Through) |
| --- | --- | --- |
| **Fuente de pose** | `T_marker_cam` invertido desde ArUco (`15–30 Hz`). | VIO 6DoF Carina + IMU alta frecuencia (reportado hasta 1000 Hz en SDK). |
| **Fondo de render** | Imagen real de la webcam; líneas mezcladas con `alpha` (`0,5–0,7`). | **Negro puro `(0,0,0)` = transparente** (pantallas MicroOLED aditivas). |
| **Proyección** | Monocular con intrínsecos `K` y distorsión `D` de la webcam. | **Estereoscópica (SBS izquierdo/derecho)** con `IPD`, frustum por ojo (`~52°` diag, `16:10`, `1920×1200`) y calibración óptica ojo-pantalla. |
| **Reutilización de ANDA** | **100%** de las coordenadas 3D en mundo (`build_world_lines`), lógica de `corredor.py`/`anclaje.py`, recorte `Z >= z_near` y máquina de estados. | **100% reutilizable** sin reescribir la geometría del mundo; solo cambia el proveedor `PoseProvider` y el backend de renderizado (OpenGL/XR). |

### 8.3 Hechos verificados en documentación VITURE vs Pendiente de verificación en hardware

| Elemento | Estado | Detalle |
| --- | --- | --- |
| **VITURE XR Glasses SDK (C API `libglasses`) y soporte Linux (`x86_64` / `aarch64`)** | **Verificado** *(docs oficiales VITURE)* | Portal `viture.com/developer`, VID `0x35CA`, PIDs Luma Ultra `0x1101`, `0x1104`, soporte 3DoF/6DoF Carina, IMU + cámaras estéreo VIO + RGB passthrough UVC. |
| **Especificación óptica base usada en `anda_sim`** | **Verificado** *(docs + repo)* | `1920×1200` (16:10), `52°` FOV diagonal; Luma Ultra no soporta WebAssembly en navegador. |
| **Ejes exactos de `xr_device_provider_get_gl_pose_carina` y offset de inclinación de cámara** | **Pendiente de verificación en hardware/SDK** | Integraciones Linux de terceros reportan convención OpenGL/NWU y un offset de pitch en las cámaras de Luma Ultra; debe validarse con el paquete oficial descargado del portal VITURE antes de escribir el adaptador real. |
| **Calibración extrínseca RGB↔Stereo↔Ojo (OST) y latencia real de VIO** | **Pendiente de verificación en hardware** | Tal como documenta `docs/integracion-gafas.md`, debe medirse en el dispositivo físico con `rosbag2` y calibración usuario-pantalla (*SPAAM* o equivalente). |

### 8.4 Limitaciones del marcador único y hoja de ruta evolutiva (no requerida en V1)

Un único marcador ArUco de `0,15 m` tiene **4 limitaciones físicas inherentes**: (1) pérdida inmediata al salir del FOV o ser ocluido por el pie/cuerpo, (2) deriva rotacional severa a `≥ 2,5–3,0 m` por el brazo de palanca `36,7×`, (3) ambigüedad frontal `< 8°`, y (4) alcance espacial limitado a una única zona estática.

**Evolución incremental recomendada (post-V1):**
1. **Etapa 2 (inmediata tras validar V1):** **Múltiples marcadores en el pasillo o `GridBoard` ArUco** (`estimatePoseBoard` / `solvePnP` multipunto). Elimina la ambigüedad planar frontal y reduce el brazo de palanca al cubrir todo el ancho del corredor.
2. **Etapa 3:** **Seguimiento temporal / Odometría Visual (VO)** con flujo óptico de puntos del suelo (Lucas-Kanade) durante oclusiones breves del marcador (`> 200 ms`).
3. **Etapa 4 (con hardware definitivo):** **Fusión VIO / SLAM nativo de VITURE Luma Ultra** (`PoseProvider`), donde la experiencia de ANDA-ROS-AR en **calibración, TF2, filtro 1-Euro, recorte 3D, máquina de estados ante pérdida y métricas de latencia/jitter** se transfiere directamente sin rediseño.

---

## 9. Recomendaciones específicas para Codex

Ordenadas exactamente según las próximas fases de implementación de Codex:

### Fase A — Calibración de la webcam
1. **[CRÍTICA] Implementar flujo de calibración con parámetros congelados y YAML ROS:** Fijar `640×480` y desactivar autoenfoque antes de capturar; guardar el resultado en YAML estándar `camera_info_manager` (`plumb_bob`). *Criterio de aceptación:* `rms_in_sample < 0,50 px`, `≥ 20` vistas con cobertura periférica (`r > 0,70 R_max`) e inclinación `≥ 25°`, y prueba métrica con regla a `1,00 m` y `1,50 m` con error `< 3%`.
2. **[CRÍTICA] Prohibir el reescalado ingenuo de resolución:** Si se cambia entre `640×480` y `1280×720`, cargar un YAML calibrado específicamente para esa resolución/aspecto. *Criterio de aceptación:* el nodo rechaza o advierte con error si `Image.width != CameraInfo.width` o `Image.height != CameraInfo.height`.
3. **[IMPORTANTE] Preferir ChArUco `8×6` o guiar explícitamente las esquinas en Ajedrez `9×6`:** Si se implementa script propio de calibración, usar ChArUco para aceptar vistas en bordes sin descartar el frame; si se usa `cameracalibrator`, exigir barras de cobertura X/Y/Size/Skew completas antes de habilitar `Calibrate`.

### Fase B — Estimación de pose ArUco
4. **[CRÍTICA] Usar capa compatible OpenCV 4.6 / 4.7+ y `solvePnPGeneric(SOLVEPNP_IPPE_SQUARE)`:** No depender de `cv2.aruco.estimatePoseSingleMarkers` (eliminada en 4.7+, menos precisa en 4.6) ni asumir que existe `ArucoDetector` en `ros-jazzy` (4.6.0). *Criterio de aceptación:* el detector arranca sin `AttributeError` tanto en `ros-jazzy` (`4.6.0`) como en OpenCV `4.8+`.
5. **[CRÍTICA] Desambiguación temporal de las 2 soluciones IPPE + compuerta de *outliers*:** Implementar la comprobación de `e2/e1 < 2,2`, cheiralidad (`Z > 0,10 m`), error máximo de reproyección (`<= 2,5 px`) y salto cinemático máximo (`<= 0,30 m`, `<= 25°` por frame a 30 FPS). *Criterio de aceptación:* 0 *flips* al inclinar el marcador entre `0°` y `45°` en pruebas sintéticas y reales estáticas.
6. **[IMPORTANTE] Activar `CORNER_REFINE_SUBPIX` y verificar inversión `SE(3)` exacta:** Invertir `T_cam_marker` mediante `[R^T, -R^T t]` y publicar `camera_link -> camera_optical_frame` con cuaternión `(-0.5, 0.5, -0.5, 0.5)` conforme a `anda_sim`.

### Fase C — Anclaje espacial de las 5 líneas
7. **[CRÍTICA] Mantener constantes las 5 líneas en mundo e implementar recorte `Z_cam >= 0,05 m` antes de `cv2.projectPoints`:** Nunca proyectar vértices sin recortar primero en el espacio 3D de la cámara, y subdividir los bordes (4–8 puntos) para respetar la distorsión radial. *Criterio de aceptación:* caminar por encima y más allá de la Línea 1 sin que aparezcan polígonos invertidos en la parte superior ni excepciones en `cv2.fillPoly`.
8. **[CRÍTICA] Máquina de estados ante pérdida del marcador (`TRACKING -> COAST_FADE ≤ 200 ms -> LOST`):** Nunca congelar las líneas indefinidamente en pantalla cuando el marcador desaparece. *Criterio de aceptación:* al tapar el marcador con la mano, las líneas se desvanecen en `≤ 200 ms` y desaparecen por completo hasta relocalizar.
9. **[IMPORTANTE] Integrar filtro 1-Euro en `SE(3)` (posición + SLERP con alineación de hemisferio `q ≡ -q`):** Aplicar después de la desambiguación y antes de proyectar. *Criterio de aceptación:* reducción `> 3×` del *jitter* estático en la Línea 5 sin retardo perceptible al girar la cámara.

### Fase D — Rendimiento y ROS 2
10. **[IMPORTANTE] `SensorDataQoS(depth=1)` + `setNumThreads(4)` + `mono8` para detección:** Evitar colas de frames atrasados y copias innecesarias de `cv_bridge`. *Criterio de aceptación:* latencia extremo-a-extremo estable `< 40 ms` en Fedora a `640×480` y telemetría de FPS/latencia/reproyección impresa por consola.
11. **[OPCIONAL] Detección híbrida en pirámide (`320×240` + `cornerSubPix` en `640×480`) o portado a `rclcpp` intra-proceso:** Implementar cuando se migre a Raspberry Pi 4 si `detectMarkers` supera `25 ms/frame`.

### Fase E — Preparación para VITURE
12. **[IMPORTANTE] Encapsular el detector ArUco detrás de la interfaz `PoseProvider` / `PoseSample`:** Aislar la fuente de pose del generador/proyector de líneas desde V1, preservando `epoch_id` para reinicio de origen. *Criterio de aceptación:* el renderizador de líneas consume exclusivamente `PoseSample` (posición, orientación REP-103, estado y sello) sin importar `cv2.aruco`.
13. **[OPCIONAL] Preparar nodo multimarcador (`GridBoard`) para V2:** Como mejora posterior tras validar el marcador único, permitir calibrar un corredor con 3–4 marcadores para extender el recorrido de caminata más allá de `2,75 m`.

---

## 10. Fuentes oficiales

1. **OpenCV — ArUco / `cv::aruco::ArucoDetector` y detección:** <https://docs.opencv.org/4.x/d5/dae/tutorial_aruco_detection.html>
2. **OpenCV — `calib3d` (`solvePnP`, `solvePnPGeneric`, `SOLVEPNP_IPPE_SQUARE`, `projectPoints`, `calibrateCamera`):** <https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html>
3. **OpenCV — Calibración con ChArUco:** <https://docs.opencv.org/4.x/da/d13/tutorial_aruco_calibration.html>
4. **Collins, T. & Bartoli, A. (2014):** *Infinitesimal Plane-Based Pose Estimation*, International Journal of Computer Vision (IJCV), Vol. 109(3), pp. 252–286. DOI: <https://doi.org/10.1007/s11263-014-0725-5>
5. **Casiez, G., Roussel, N., Vogel, D. (2012):** *1€ Filter: A Simple Speed-based Low-pass Filter for Noisy Input in Interactive Systems*, ACM CHI 2012. <https://gery.casiez.net/1euro/>
6. **ROS REP-103 — Unidades estándar y convenciones de coordenadas:** <https://www.ros.org/reps/rep-0103.html>
7. **ROS REP-105 — Marcos de coordenadas para plataformas móviles:** <https://www.ros.org/reps/rep-0105.html>
8. **ROS 2 Jazzy — `tf2`, `Quality of Service`, `Composition` e `Intra-Process Communication`:**  
   - <https://docs.ros.org/en/jazzy/Concepts/About-Tf2.html>  
   - <https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Quality-of-Service-Settings.html>  
   - <https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Composition.html>  
   - <https://docs.ros.org/en/jazzy/Tutorials/Demos/Intra-Process-Communication.html>
9. **ROS `camera_calibration` y `camera_info_manager`:** <https://index.ros.org/p/camera_calibration/> y <https://wiki.ros.org/camera_info_manager>
10. **VITURE — Developer Portal & Luma Series Specifications:** <https://www.viture.com/developer> y <https://www.viture.com/en-US/academy/xr-glasses/luma-series>
11. **Repositorio local ANDA (`Simulacion-ANDA`):** `docs/integracion-gafas.md`, `src/anda_sim/anda_sim/escena.py`, `src/anda_sim/anda_sim/lineas.py` y `src/anda_sim/anda_sim/proyeccion.py`.

---

## 11. Código experimental y artefactos generados

Todo el código experimental verificado se encuentra en `/home/miguel/Documentos/anda-aruco-research/`:

| Archivo | Propósito | Resultado / Salida |
| --- | --- | --- |
| [`aruco_compat.py`](scripts/aruco_compat.py) | Compatibilidad OpenCV 4.6/4.7+, SE(3), cuaterniones, REP-103/OpenGL, filtro 1-Euro SE(3), recorte `Z >= z_near`, render sintético distorsionado | Auto-test pasado (`q_link_opt`, inversión `1e-17`) |
| [`exp1_pose_estimation.py`](scripts/exp1_pose_estimation.py) | Barridos Monte Carlo de `IPPE_SQUARE`, `ITERATIVE`, `SQPNP`, desambiguación y pipeline `640×480` | [`exp1_results.json`](outputs/exp1_results.json) |
| [`exp2_line_anchoring.py`](scripts/exp2_line_anchoring.py) | Validación de 5 líneas en mundo, 8 escenarios de movimiento/ruido/fallo y recorte detrás de cámara | [`exp2_results.json`](outputs/exp2_results.json), [`exp2_behind_cam_bug.png`](outputs/exp2_behind_cam_bug.png), [`exp2_behind_cam_clipped.png`](outputs/exp2_behind_cam_clipped.png), [`exp2_anchoring_views.png`](outputs/exp2_anchoring_views.png) |
| [`exp3_calibration_validation.py`](scripts/exp3_calibration_validation.py) | Ajedrez vs ChArUco, cobertura, resolución, escala de impresión, autoenfoque y YAML ROS | [`exp3_results.json`](outputs/exp3_results.json), [`sample_camera_info.yaml`](outputs/sample_camera_info.yaml) |
| [`exp4_performance_benchmark.py`](scripts/exp4_performance_benchmark.py) | Benchmarks de hilos, BGR vs gris, refinamiento, híbrido `320×240+ROI` y `cv_bridge` | [`exp4_results.json`](outputs/exp4_results.json) |
| [`exp5_viture_interface_prototype.py`](scripts/exp5_viture_interface_prototype.py) | Prototipo `PoseProvider`, `ArucoPoseProvider`, `ViturePoseProviderStub` y demo OST estéreo | [`exp5_results.json`](outputs/exp5_results.json), [`exp5_ost_stereo_sbs.png`](outputs/exp5_ost_stereo_sbs.png) |

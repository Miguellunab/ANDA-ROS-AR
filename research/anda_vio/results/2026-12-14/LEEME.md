# Pruebas físicas del 14 de diciembre: UNO Q + VITURE Luma Ultra

Placa UNO Q (4× Cortex-A53, gobernador `schedutil`), Debian 13, SDK VITURE 2.4.3, gafas PID 0x1104. Paquete ARM64 de `dist/` (fuente `08276d2`), que funcionó sin recompilar; solo se recompiló el puente `anda_viture` y la app. **100 % = un núcleo**; la placa tiene cuatro. El % depende de la frecuencia: bajo poca carga el A53 baja a 614 MHz y el mismo trabajo marca más.

## 1. Carina en 3DoF conserva los sensores

`xr_device_provider_set_dof_type_carina(h, 0)` antes de `initialize`: el hilo `MsckfVio` no consume (0,0 %) y siguen llegando IMU a 1000 Hz y estéreo 640×480 L0/R0. Resultado A de la guía.

Al arrancar, el SDK entrega 9–13 imágenes con un reloj ~34 s anterior al de la IMU. El puente ahora las descarta.

## 2. Consumo

| Medida | ANDA VIO Lite | Carina 6DoF | OpenVINS |
|---|---:|---:|---:|
| **App real dibujando en las gafas, de pie y sentado, 60 s (app + motor)** | **135 %** (86 + 49) | **206 %** | — |
| Puente RAW solo, cabeza girando (sin estimador) | 89 % | 185 % (`MsckfVio` 91 %) | — |
| Motor sobre grabación VITURE, sin esperas | 22,5 % | — | 44,7 % |
| Motor sobre grabación VITURE, en tiempo real | 56 % | — | 76 % |
| Banco TUM-VI room3, sin esperas / en tiempo real | 26,0 / 53 % | — | 49,2 / 74 % |

- Con la app completa el ahorro es de 71 puntos (34 % del total del proceso). Solo en posicionamiento, el motor Lite (49) ahorra cerca de un 60 % frente a lo que añade Carina en 6DoF a la app (206 − 86 = 120) y la mitad frente a su hilo `MsckfVio` solo (98).
- El resto del coste es el SDK como fuente de datos: ~75 % de un núcleo en hilos de USB/IMU con ~1000 despertares por segundo, también en 3DoF. Es ahora la mayor partida.
- Una toma por modo y movimientos humanos no idénticos. Temperatura máxima: 57,6 °C con Lite, 62,0 °C con Carina.

## 3. Calibración de la unidad (`calib_luma01/`)

| Parte | Origen | Calidad |
|---|---|---|
| Intrínsecos L0/R0 (ojo de pez) | ChArUco del 9 de diciembre | p95 0,52 / 0,34 px |
| Rotación L0→R0 (22,6°) | `stereo_extrinsics.py`, matriz esencial, 24 734 correspondencias | 0,41 px mediana, 87 % < 2 px |
| Distancia entre cámaras 14,1 cm | **Supuesta** (el responsable confirma que midió 14 cm) | — |
| Rotación IMU→cámara y desfase (−2 ms) | `anda_calib imucam` | residuo 0,055 rad/s, escala 1,009, 224 pares |
| Traslación IMU→cámara | **Supuesta**: punto medio entre cámaras | sin medir |
| Ruido de IMU | tramo quieto ×2 (random walk supuesto) | — |

El perfil público de DroidDeck para Luma Ultra no sirve para esta unidad (20 px de error epipolar).

## 4. Seguimiento

| Grabación | Perfil | 1ª pose | Válidas después | Cierre | Guiñada al volver |
|---|---|---:|---:|---:|---:|
| Cabeza girando sentado, 73 s | Lite | 0,95 s | 100 % | 5,6 cm | −1,2° |
| La misma | OpenVINS | 13,2 s | 100 % | 7,8 cm | 29° |
| App en vivo, de pie y un paso, 74 s | Lite | 0,93 s | 98,8 % del total | 11,6 cm | −2,3° |
| App en vivo, segunda ronda (giros, ponerse de pie), 80 s | Lite | 0,93 s | 98,8 % del total | 24,3 cm | 0,3° |

En vivo, al ponerse de pie Lite marcó +0,43 m estables durante 30 s y al sentarse volvió a 0; el paso apareció como una salida de ~0,7 m y regreso. Es coherente, **sin referencia métrica externa**.

Observación del responsable (cuadro `--diag-anchor`): con Lite el cuadro se acercó y alejó al dar el paso (compatible con un ancla correcta, no confirmado); no pudo juzgar los giros. Con Carina el cuadro también se movió, peor al girar la cabeza. La óptica de la pantalla está sin calibrar (`hfov` 44,5° nominal), lo que mueve el cuadro en ambos modos.

**Segunda ronda de Lite** (`ab_lite_ronda2.txt`; app 88,7 % + motor 47,0 %, sin reinicios ni imágenes perdidas). Ponerse de pie volvió a medir +0,43 m. El cierre de 24,3 cm es de la cabeza, que pudo no volver al mismo sitio de la silla. El responsable vio el cuadro «mucho mejor que Carina»: fiel al espacio, volvió a su lugar, con una traslación ligera al girar; tras levantarse y sentarse quedó corrido hasta 30 cm.

Hipótesis para la traslación al girar, **sin probar**: la óptica sin calibrar (`hfov` 44,5°) y que la app dibuja desde la posición de la IMU, sin el desplazamiento hasta los ojos (`lite_pose.hpp`). La primera se puede tantear con `--hfov`.

## 5. Límites encontrados

- **Lite no arranca con las gafas apoyadas sobre una mesa**: solo 7–15 de 150 puntos superan el emparejamiento estéreo y exige 20 (`init_min_feats`). Puestas, pasan 75–92. Carina tampoco siguió en esa escena.
- El paso completo de ANDA (nodo Python con líneas de paso) no se probó con Lite; solo el ancla de diagnóstico.
- No se caminó un recorrido: la placa estaba alimentada por cable.

## 6. Para continuar (Opus/Astra)

1. **Coste del SDK en 3DoF** (~75 % de un núcleo). `open_imu` no afecta a Carina. Opciones sin explorar: leer el USB sin el SDK, o preguntar a VITURE por un modo solo sensores a menor ritmo.
2. **Calibración de fábrica**: `libcarina_vio.so` exporta `carina_get_cam_param` / `carina_a1088_viture_get_cam_param` (firma no publicada) y la lee de las gafas. Daría distancia entre cámaras e IMU→cámara reales. No se llamó.
3. **Sombra Carina/Lite**: correr Carina en 6DoF y alimentar a la vez a Lite, registrando ambas poses, para medir la diferencia sobre el mismo movimiento.
4. Recorrido marcado en el suelo con cinta métrica (escala y deriva), con la placa en batería.

## Reproducir

En la placa, `~/ANDA-UNOQ-vio/` (no toca `~/ANDA-UNOQ*` anteriores): `anda-vio-unoq/` (paquete), `cfg/` (calibración), `native/anda_ar_linux` (app con `--pose-source lite`).

```bash
~/ANDA-UNOQ-vio/anda-vio-unoq/ab_app.sh lite 75 --diag-anchor --eye-height 1.2
~/ANDA-UNOQ-vio/anda-vio-unoq/ab_app.sh carina 75 --diag-anchor --eye-height 1.2
```

Sin `--pose-source lite` la app usa Carina como antes. Grabaciones (fuera de Git, contienen imágenes de personas): `Cache/vio/grabaciones/2026-12-14/`.

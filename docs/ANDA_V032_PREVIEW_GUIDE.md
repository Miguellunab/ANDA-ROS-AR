# Guía Rápida — ANDA V0.3.2 Preview (Demostración en Mac + VITURE Luma Ultra)

**Rama Git:** `development/v0.3.2-preview`  
**Perfil activo:** [`config/v032/viture_preview_profile.yaml`](file:///Volumes/HumanDev/ANDA/ANDA-ROS-AR/config/v032/viture_preview_profile.yaml)  
**Alcance:** Demostración técnica controlada sobre **suelo plano y despejado** (sin IA, sin profundidad estéreo ni detección de obstáculos).

---

## 1. Comandos Simples para la Demostración

Ejecuta desde `/Volumes/HumanDev/ANDA/ANDA-ROS-AR`:

- **Iniciar (Modo Estable recomendado para la reunión):**
  ```bash
  ./scripts/anda-v032
  ```
- **Iniciar en Modo Experimental (anticipación por mirada sostenida en pausa):**
  ```bash
  ./scripts/anda-v032 run --hybrid
  ```
- **Grabar una sesión real:**
  ```bash
  ./scripts/anda-v032 record
  ```
- **Cerrar de emergencia y restaurar pantallas del Mac:**
  ```bash
  ./scripts/anda-v032 stop
  ```
- **Compilar / Probar / Verificar / Empaquetar:**
  ```bash
  ./scripts/anda-v032 build
  ./scripts/anda-v032 test
  ./scripts/anda-v032 verify
  ./scripts/anda-v032 package-zip
  ```

---

## 2. Qué Verás en las Gafas y en el Visor del Mac

- **En las gafas VITURE (60 Hz, perfil ECO):**
  - Únicamente las **líneas transversales verdes limpias** (sin rejilla, sin HUD ni telemetría).
  - Estética inicial V0.3.2: **42 cm de separación**, **45 cm de ancho**, **1,5 cm de grosor**, hasta **14 líneas**.
  - **Compuerta de mirada hacia abajo:** aparecen al mirar al suelo (`pitch >= 42°`) con histéresis (`36°` al levantar la vista) y transición suave (`0.16 s`). Al mirar al frente desaparecen de las gafas pero **siguen ancladas en el mundo real** con `0.0 mm` de deriva.
- **En el visor del Mac (`ANDA V0.3.2 Preview`, `1280×680`):**
  - Vista de cámara RGB frontal con líneas verdes (activas en gafas) o contorno cian (ancladas en mundo mientras miras al frente), mapa BEV, estado motor (`WALKING`, `PAUSE`, `HEAD_SCAN`, `HANDLING`) y panel inferior interactivo.

### Ajustes en Tiempo Real (sin recompilar ni reiniciar)

Puedes hacer clic directamente sobre los botones `[-]` / `[+]` y de acción en la ventana del Mac, o usar el teclado:

- **Seleccionar parámetro:** teclas `1`–`8` (`[1] Sep`, `[2] Ancho`, `[3] Grosor`, `[4] MaxLin`, `[5] Mirada`, `[6] Altura`, `[7] PitchOpt`, `[8] HFOV`)
- **Ajustar parámetro seleccionado:** `,` / `.` (o flechas `←` / `→`)
- **Altura ocular rápida:** `+` / `-` (`±5 cm`) y `]` / `[` (`±1 cm`)
- **Guardar preferencias en YAML:** tecla **`W`** (o botón `[W] Guardar`)
- **Cambiar modo de rumbo en vivo:** tecla **`L`** (`ESTABLE` → `EXPERIMENTAL` → `BLOQUEADO`)
- **Alternar compuerta de mirada abajo:** tecla **`D`**
- **Calibrar suelo de pie / toque / recentrar:** **`C`** / **`T`** / **`R`**
- **Cerrar limpiamente todo (y restaurar pantallas):** **`Q`** o **`ESC`**

---

## 3. Respaldo y Conservación de tu Calibración V0.3.1

Tu calibración guardada con `W` en V0.3.1 (`gait.eye_height_m: 2.15`, `eye_height_calibrated: true`) fue conservada intacta y respaldada antes de editar nada en:

- Respaldo V0.3.1: [`config/v030/viture_calibration.v031_user_backup.yaml`](file:///Volumes/HumanDev/ANDA/ANDA-ROS-AR/config/v030/viture_calibration.v031_user_backup.yaml)
- Archivo V0.3.1 original preservado: [`config/v030/viture_calibration.yaml`](file:///Volumes/HumanDev/ANDA/ANDA-ROS-AR/config/v030/viture_calibration.yaml)
- Perfil V0.3.2 Preview (hereda `2.15 m`): [`config/v032/viture_preview_profile.yaml`](file:///Volumes/HumanDev/ANDA/ANDA-ROS-AR/config/v032/viture_preview_profile.yaml)

Si notas cualquier desfase óptico en las gafas que no quedara calibrado en `display_optics`, puedes ajustar `[7] PitchOpt` y `[8] HFOV` en vivo desde el visor y guardarlos con **`W`**.

---

## 4. Verificación Causal Offline sobre Datos Reales (`P01_B01..B04`)

Ejecutado estrictamente sin muestras futuras (agregado causal IMU 1000 Hz + Carina 6DoF 60 Hz) con `./scripts/anda-v032 verify`:

| Sesión | Modo | Walk % | Handling % | Vis % Gafas | Oculto Frente % | Dist. (m) | Deriva (mm) | Realin. Mov/Mirada |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `P01_B01_Cabeza_Estatica` | `move_aligned` | `0.00` | `0.00` | `76.52` | `19.77` | `0.000` | `0.00000` | `0 / 0` |
| `P01_B02_Caminata_Frente` | `move_aligned` | `86.92` | `0.00` | `0.00` | `100.00` | `8.617` | `0.00000` | `9 / 0` |
| `P01_B03_Caminata_Abajo` | `move_aligned` | `79.95` | `6.32` | `99.93` | `0.00` | `7.473` | `0.00000` | `11 / 0` |
| `P01_B04_Caminata_Natural` | `move_aligned` | `76.55` | `0.00` | `88.05` | `1.10` | `18.757` | `0.00000` | `21 / 0` |
| `P01_B04_Caminata_Natural` | `hybrid_preview` | `76.55` | `0.00` | `88.05` | `1.10` | `18.757` | `0.00000` | `20 / 1` |

Artefactos en [`/Volumes/HumanDev/ANDA/Results/V032-Preview`](file:///Volumes/HumanDev/ANDA/Results/V032-Preview):
- `v032_preview_verification.json`
- `P01_B04_v032_preview_stable.mp4`
- `P01_B04_v032_preview_hybrid_turn.mp4`

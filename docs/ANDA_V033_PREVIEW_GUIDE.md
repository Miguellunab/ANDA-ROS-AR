# Guía Rápida — ANDA V0.3.3 Preview (`development/v0.3.3-preview`)

**Perfil activo:** [`config/v033/viture_v033_profile.yaml`](file:///Volumes/HumanDev/ANDA/worktrees/v0.3.3-preview/config/v033/viture_v033_profile.yaml)  
**Lanzador único:** `/Volumes/HumanDev/ANDA/anda-v033`  
**Alcance:** Evaluación física en tiempo real sobre gafas VITURE Luma Ultra (60 Hz, perfil ECO, suelo plano, sin IA ni profundidad estéreo).

---

## 1. Iniciar y Detener

- **Iniciar con gafas + visor interactivo Mac (modo Híbrido progresivo + Proximidad ON):**
  ```bash
  /Volumes/HumanDev/ANDA/anda-v033
  ```
- **Iniciar grabando directamente la sesión física:**
  ```bash
  /Volumes/HumanDev/ANDA/anda-v033 record
  ```
- **Iniciar directamente en modo Estable progresivo:**
  ```bash
  /Volumes/HumanDev/ANDA/anda-v033 --stable
  ```
- **Detener limpiamente y restaurar pantallas del Mac:**
  - Desde la ventana del visor o gafas: pulsa **`Q`** o **`ESC`** (o botón **`[Q] Salir`**).
  - Desde otra terminal si hiciera falta: `/Volumes/HumanDev/ANDA/anda-v033 stop`.

---

## 2. Cambiar Parámetros en Tiempo Real (Visor Mac)

Haz clic directamente en `[-]` / `[+]` y botones del panel inferior, o usa el teclado con la ventana del visor activa:

- **Seleccionar parámetro (`1`–`9`, `0`):**
  - `1`: Separación (`step_spacing_m`, 42 cm)
  - `2`: Ancho (`line_length_m`, 45 cm)
  - `3`: Grosor (`thickness_cm`, 1.5 cm)
  - `4`: Cantidad máxima (`max_lines`, 14)
  - `5`: Distancia mínima (`near_min_dist_m` / `start_dist_m`, 12 cm)
  - `6`: Umbral inclinación entrada (`down_gaze_enter_deg`, 42°)
  - `7`: Umbral inclinación salida (`down_gaze_exit_deg`, 36°)
  - `8`: Altura perceptual (`eye_height_m`, 2.15 m — compensación perceptual, no altura física)
  - `9`: Pitch óptico (`display_optics.pitch_offset_deg`)
  - `0`: HFOV óptico (`display_optics.hfov_deg`, 44.5°)
- **Ajustar valor seleccionado:** `,` / `.` o flechas `←` / `→`.
- **Alternar modo de rumbo:**
  - **`B`**: alterna directo **Estable** ↔ **Híbrido**.
  - **`L`**: cicla **Híbrido** → **Estable** → **Bloqueado**.
- **Regla de proximidad ON/OFF:** **`P`**.
- **Compuerta de mirada abajo ON/OFF:** **`D`**.
- **Filtro causal (Adaptado ~30.3 Hz vs Legado 60 Hz):** **`F`**.
- **Resaltado área OLED vs RGB:** **`O`**.
- **Calibrar suelo de pie / toque / recentrar:** **`C`** / **`T`** / **`R`**.

---

## 3. Registrar Sesiones, Marcar Incidencias y Guardar Configuraciones

- **Iniciar / detener grabación:** **`V`** (o `record`, guarda en `/Volumes/HumanDev/ANDA/ANDA-V033-Recordings/session_YYYYMMDD_HHMMSS/`).
  - Graba el MP4 del visor directamente en vivo y en paralelo con VideoToolbox (`h264_videotoolbox`, VFR a la tasa real de la cámara RGB hasta ~25–30 FPS sin duplicar fotogramas), dejando el MP4 listo al detener la grabación.
  - Conserva `poses.jsonl`, `events.jsonl` (cambios de rumbo, mirada abajo/frente, calibraciones, snapshots de parámetros), `states.jsonl` (estados de movimiento, frecuencia efectiva, rumbo y referencias generadas) y `meta.json`.
- **Marcar incidencia en vivo:** **`M`** o **`Espacio`** (o botón **`[M] Incid.`**).
  - Si no estabas grabando, inicia la grabación automáticamente y guarda un evento `USER_INCIDENT_MARK` con timestamp, pose, estado motor, estado espacial y parámetros activos.
- **Guardar configuración en el perfil activo:** **`W`**.
- **Guardar una copia fechada sin sobreescribir el perfil principal:** **`K`** (en `ANDA-V033-Recordings/saved_configs/`).

---

## 4. Exportar Sesiones Anteriores a Vídeo MP4

Las grabaciones nuevas de V0.3.3 ya generan su MP4 directamente en tiempo real. Para sesiones anteriores que solo tengan fotogramas (`frames.jsonl` + `states.jsonl`), puedes reconstruirlas con:
```bash
# Exportar la sesión más reciente
/Volumes/HumanDev/ANDA/anda-v033 export-video

# Exportar una sesión específica
/Volumes/HumanDev/ANDA/anda-v033 export-video /Volumes/HumanDev/ANDA/ANDA-V033-Recordings/session_YYYYMMDD_HHMMSS

# Exportar todas las sesiones que aún no tengan MP4
/Volumes/HumanDev/ANDA/anda-v033 export-video --all
```

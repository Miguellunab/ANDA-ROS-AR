# Guía Rápida — ANDA V0.3.4 Preview (`development/v0.3.4-preview`)

**Perfil activo:** [`config/v034/viture_v034_profile.yaml`](file:///Volumes/HumanDev/ANDA/worktrees/v0.3.4-preview/config/v034/viture_v034_profile.yaml)  
**Lanzador único:** `/Volumes/HumanDev/ANDA/anda-v034`  
**Alcance:** Asistencia visual espacial V0.3.3 (modos progresivos, regla de proximidad OLED, filtro causal ~30.3 Hz) + asistencia auditiva convencional CoreAudio para investigación de cueing rítmico durante la marcha.

---

## 1. Iniciar y Detener

- **Iniciar con gafas + visor interactivo Mac:**
  ```bash
  /Volumes/HumanDev/ANDA/anda-v034
  ```
- **Iniciar grabando directamente la sesión A/V completa:**
  ```bash
  /Volumes/HumanDev/ANDA/anda-v034 record
  ```
- **Iniciar con metrónomo encendido a 100 BPM o sólo auditiva:**
  ```bash
  /Volumes/HumanDev/ANDA/anda-v034 --audio --bpm 100
  /Volumes/HumanDev/ANDA/anda-v034 --audio --no-visual --bpm 80
  ```
- **Verificar dispositivos de salida CoreAudio (sin cambiar la salida global del Mac):**
  ```bash
  /Volumes/HumanDev/ANDA/anda-v034 audio-devices
  ```
- **Detener limpiamente y restaurar pantallas del Mac:**
  - Pulsa **`Q`** o **`ESC`** (o botón **`[Q] Salir`**), o ejecuta `/Volumes/HumanDev/ANDA/anda-v034 stop`.

---

## 2. Nuevos Controles Auditivos y Modalidades (Visor Mac)

Las 4 modalidades experimentales se controlan de forma independiente (tanto por teclado como por clic en la franja superior de controles del visor):

- **`I`**: Activa / desactiva la **asistencia visual** en las gafas (`VISUAL ON/OFF`) manteniendo el seguimiento 6DoF, el registro y el metrónomo activos.
- **`A`**: Activa / desactiva el **metrónomo auditivo** (`AUDIO ON/OFF`). El ritmo sigue funcionando de forma independiente aunque levantes la cabeza y desaparezcan las referencias visuales.
- **`N`** (o clic en **`80`** / **`100`** / **`120`**): Cambia entre los tres niveles configurables de frecuencia (**Lento 80 BPM**, **Intermedio 100 BPM**, **Rápido 120 BPM**).
- **`Z` / `X`**: Baja / sube el **volumen** del metrónomo en pasos de 10%.

### Combinaciones resultantes en el visor:
1. **`SIN ASISTENCIA`** (`Visual OFF`, `Audio OFF`)
2. **`SOLO VISUAL`** (`Visual ON`, `Audio OFF`)
3. **`SOLO AUDITIVA`** (`Visual OFF`, `Audio ON`)
4. **`COMBINADA`** (`Visual ON`, `Audio ON`)

El visor muestra en todo momento la modalidad activa, el BPM, el nivel, el volumen, el dispositivo de salida seleccionado (`VITURE` o fallback del Mac), el LED de pulso en vivo y la cadencia estimada (`Cad=... spm`).

---

## 3. Salida de Audio Directa a VITURE Luma Ultra

- El motor nativo `anda_audio_metronome` abre un `AudioUnit` (`HALOutput`) directamente sobre el `AudioDeviceID` de las gafas VITURE (coincidencia por `viture`/`luma` en CoreAudio) **sin modificar** el dispositivo de salida predeterminado global del Mac.
- Si las gafas no exponen interfaz de audio en ese momento, hace fallback automático al dispositivo predeterminado actual del Mac (reflejándolo en el indicador `Salida:` del visor).

---

## 4. Controles Espaciales Conservados (V0.3.3)

- **`1`–`9`, `0`** y **`,/.` o `←/→`**: Selección y ajuste de parámetros espaciales/ópticos.
- **`B` / `L`**: Alternar / ciclar modo de rumbo (**Estable**, **Híbrido**, **Bloqueado**).
- **`P`**: Regla de proximidad OLED ON/OFF.
- **`D`**: Compuerta de mirada abajo ON/OFF.
- **`F`**: Filtro causal (`Adaptado ~30.3 Hz` vs `Legado 60 Hz`).
- **`C` / `T` / `R`**: Calibrar suelo / toque / recentrar.
- **`W` / `K`**: Guardar perfil activo en YAML / guardar copia fechada.

---

## 5. Recorder Audiovisual Sincronizado y Telemetría de Estímulos

- **Iniciar / detener grabación:** **`V`** (o `record`, guarda en `/Volumes/HumanDev/ANDA/ANDA-V034-Recordings/session_YYYYMMDD_HHMMSS/`).
- **Marcar incidencia en vivo:** **`M`** o **`Espacio`**.
- **Funcionamiento del recorder A/V:**
  - El vídeo del visor se codifica en vivo con VideoToolbox (`h264_videotoolbox`) usando marcas temporales monotónicas reales (`CLOCK_UPTIME_RAW` / `time.monotonic_ns()`).
  - En paralelo, el motor CoreAudio captura la señal PCM real enviada al altavoz (`metronome_audio.wav`, incluyendo los cambios de BPM, volumen y encendido/apagado durante la sesión, sin depender del micrófono ambiental).
  - Al detener la grabación, ANDA alinea el inicio exacto de la pista de audio (`audio_start_mono_ns`) con el primer fotograma escrito (`first_write_mono_ns`) y multiplexa con `ffmpeg` (`-c:v copy -c:a aac`) sobre el MP4 de la sesión.
- **Archivos de registro temporal:**
  - `audio_events.jsonl`: registra cada pulso `METRONOME_BEAT` con `scheduled_mono_ns` (instante programado), `render_callback_mono_ns`, `host_time_mono_ns` y `actual_output_mono_ns` (instante real compensado por latencia de salida CoreAudio), `timing_error_ms`, `bpm`, `bpm_level`, `volume`, `assistance_modality`, `motion_state` y `estimated_cadence_spm`.
  - `events.jsonl`, `states.jsonl`, `poses.jsonl`, `meta.json` y `video_stats.json`.

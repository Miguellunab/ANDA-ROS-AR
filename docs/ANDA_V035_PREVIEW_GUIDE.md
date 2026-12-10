# Guía Rápida — ANDA V0.3.5 Preview (`development/v0.3.5-preview`)

**Perfil activo:** [`config/v035/viture_v035_profile.yaml`](file:///Volumes/HumanDev/ANDA/worktrees/v0.3.5-preview/config/v035/viture_v035_profile.yaml)  
**Lanzador ejecutable:** `/Volumes/HumanDev/ANDA/anda-v035`  
**Runtime aislado:** `/Volumes/HumanDev/ANDA/Cache/v035-runtime`  
**Grabaciones:** `/Volumes/HumanDev/ANDA/ANDA-V035-Recordings`

---

## 1. Qué integra esta base común

`development/v0.3.5-preview` reúne en una sola base ejecutable e integrable:

1. **Núcleo espacial V0.3.3/V0.3.4**: modos progresivos (`hybrid_preview`, `move_aligned`, `locked`), regla de proximidad OLED, compuerta de mirada abajo y filtro causal adaptado (~30.3 Hz).
2. **Recuperación automática de Carina VIO (`AndaAR_v030.app`)**:
   - Reseteo automático L1 (`xr_device_provider_reset_pose_carina`) y reinicio completo L2 si los callbacks IMU/estéreo se congelan.
   - Guardia de divergencia VIO (`jump`, `speed`, `ramp`) con ocultamiento inmediato de líneas (`status=1`).
   - Registro nativo completo (`--log-file` → `anda_ar_native.log`) copiado automáticamente a cada sesión grabada y mejora de foco de ventana en macOS.
3. **Estimador de rumbo robusto (`research/robust-walking-heading`, commit `f390599`)**:
   - Estimador `gait_cycle` por ventana de zancada e incertidumbre angular `sigma` (reduce vaivenes en marcha lenta).
   - Conmutación en vivo con **`[E]`** en el visor (`RUMBO: NUEVO [E]` ↔ `RUMBO: ORIGINAL [E]`) y flag CLI `--estimator nuevo|original`.
4. **Asistencia auditiva CoreAudio + Metrónomo adaptativo**:
   - Modos `adaptive` / `auto_fixed` / `fixed` (`[U]`), recalibración basal (`[Y]`), presets 80/100/120 BPM (`[N]`), volumen (`[Z]/[X]`), modalidades independientes Visual (`[I]`) y Audio (`[A]`), y muxing MP4 sincronizado.
5. **Fix de parámetros dinámicos ROS 2 (`f390599`)**:
   - `ParameterDescriptor(dynamic_typing=True)` y `ParameterValue(..., value_type=str)` para evitar fallos de arranque al usar `--audio`, `--no-audio`, `--no-visual`, `--always-show` o `--proximity`.

---

## 2. Comandos de ejecución y pruebas físicas comparables

```bash
/Volumes/HumanDev/ANDA/anda-v035 version              # Rama, commit, runtime y perfil activos
/Volumes/HumanDev/ANDA/anda-v035 build                # Compila binarios nativos + ROS 2 en Cache/v035-runtime
/Volumes/HumanDev/ANDA/anda-v035 test                 # Suite completa v0.3.5 + rumbo robusto + v0.3.4..v0.3.0
/Volumes/HumanDev/ANDA/anda-v035 verify               # Precision CoreAudio, sincronia A/V MP4 y regresion espacial
/Volumes/HumanDev/ANDA/anda-v035 run                  # Ejecucion en vivo en gafas VITURE + visor Mac
/Volumes/HumanDev/ANDA/anda-v035 record               # Grabacion completa (MP4 + audio + telemetry + anda_ar_native.log)
/Volumes/HumanDev/ANDA/anda-v035 stop                 # Cierre limpio y restauracion de pantallas
/Volumes/HumanDev/ANDA/anda-v035 package-zip          # Genera Releases/ANDA-V035-Preview.zip
```

### Comparativa A/B en marcha lenta (misma recuperación de Carina)
- Arranca con `/Volumes/HumanDev/ANDA/anda-v035 record` (inicia con estimador `nuevo` / `gait_cycle` y recuperación Carina L1/L2 activa).
- Pulsa **`[E]`** en el visor Mac en cualquier momento para alternar entre **`RUMBO: NUEVO [E]`** y **`RUMBO: ORIGINAL [E]`** sin reiniciar sesión ni perder el historial.
- Cada conmutación queda registrada en `events.jsonl` (`HEADING_ESTIMATOR`) y `states.jsonl` (`heading_estimator`).

---

## 3. Guía para integrar el trabajo en curso de Claude Code

Claude Code continúa trabajando en `research/robust-walking-heading` sobre validación de poses, recuperación automática del suelo y persistencia de calibración del usuario.

- **Merge-base común**: `development/v0.3.5-preview` integró `research/robust-walking-heading` mediante `git merge --no-ff f390599`, por lo que `git merge-base development/v0.3.5-preview research/robust-walking-heading` es exactamente `f390599` (el último commit previo a esas 3 nuevas funcionalidades).
- **Cómo integrarlo cuando Claude termine**:
  1. En `worktrees/v0.3.5-preview`: `git merge --no-ff research/robust-walking-heading` (o el SHA final de Claude).
  2. Git aplicará únicamente los commits nuevos posteriores a `f390599`, preservando `AndaAR_v030.mm` (recuperación Carina L1/L2) y `anda-v035`.
  3. **Contrato Carina ↔ Python a verificar al integrar**:
     - Cuando `AndaAR_v030.app` dispara L1/L2 o el `VIO Divergence Guard`, emite `status=1` e incrementa `gen` (`recenter_gen`) al recuperar `status=0`.
     - La validación de poses y la recuperación automática del suelo en `SpatialFloorCore` deben respetar que `status != 0` siga ocultando inmediatamente las líneas (invariante de seguridad) y rehidratar/reajustar el plano del suelo de forma coherente cuando `recenter_gen` cambie tras una recuperación VIO.
     - Si Claude añade claves nuevas a `SpatialDevConfig` o al perfil YAML, reflejarlas en `config/v035/viture_v035_profile.yaml` para que `anda-v035` las cargue por defecto.

# Guía Rápida — ANDA V0.3.6 Preview (`development/v0.3.6-preview`)

**Primera candidata estable: tag `macos-v0.3.6-rc.1` en `main`.** Todo desarrollo nuevo parte de `develop` (ver `docs/BRANCHING.md`). La rama `development/v0.3.6-preview` ya no existe: recuperar con el commit `75eae68` (ver `docs/ARCHIVE.md`).

**Perfil activo:** `config/v036/viture_v036_profile.yaml`
**Lanzador:** `/Volumes/HumanDev/ANDA/anda-v036` (enlace a `scripts/anda-v036`)
**Runtime aislado:** `Cache/v036-runtime` · **Grabaciones:** `ANDA-V036-Recordings`
**Respaldos intactos:** `anda-v035`, `anda-v034`, `anda-robust-heading` y sus ramas.

## 1. Qué reúne

| Origen | Aporte |
|---|---|
| V0.3.4/V0.3.5 (AGY) | Recuperación nativa de Carina L1/L2, Divergence Guard (`status=1`, `gen`+1), latidos UDP durante errores del SDK, log nativo, metrónomo adaptativo, grabación y telemetría |
| Rumbo robusto v1 | Estimador `gait_cycle`, tecla [E], `--estimator`, arreglo de `--audio` |
| **Nuevo en V0.3.6 (Claude)** | Monitor de salud del tracker (saltos, velocidad, deriva vertical, velocidad fantasma, pose obsoleta); seguidor de suelo que conserva la altura de calibración; recuperación sin recalibrar con puente giroscópico; reglas de rumbo tras recuperar; guardas del estimador (σ máx 20°, velocidad mínima 0.10 m/s) y confirmación 0.25 s; alturas físicas/render separadas (`--estatura`); toggle [J] y `--salud on|off` |

Documentación técnica detallada del módulo: `docs/ANDA_TRACKER_HEALTH.md`.

## 2. Cómo conviven la recuperación nativa y la guarda de Python

* La capa nativa decide **cuándo reiniciar Carina**; Python decide **qué hacer con la calibración**.
* Contrato: Python solo consume `status`, cambios de `gen` e `imu`. `status=1` (incluye los latidos del SDK) oculta líneas de inmediato; la guarda mantiene negro hasta 1.2 s de pose limpia tras `status=0`.
* Si Carina cambia de marco (`gen`+1), el suelo se recoloca como `z_ref − H` (H = altura de calibración conservada) y el rumbo se reancla (mirada o puente giroscópico). El IMU de los latidos alimenta el puente.
* La guarda actúa también cuando la capa nativa no se entera (deriva lenta, velocidad fantasma) y cubre los fallos que Divergence Guard no cubre.
* El código nativo (`.mm`) **no fue modificado** respecto a V0.3.5.

## 3. Comandos

```bash
/Volumes/HumanDev/ANDA/anda-v036 version
/Volumes/HumanDev/ANDA/anda-v036 build
/Volumes/HumanDev/ANDA/anda-v036 test
/Volumes/HumanDev/ANDA/anda-v036 record --audio --estatura 1.70
/Volumes/HumanDev/ANDA/anda-v036 record --audio --estatura 1.70 --salud off   # comparación sin guarda
/Volumes/HumanDev/ANDA/anda-v036 stop
```

En el visor: **[E]** alterna estimador de rumbo, **[J]** alterna la guarda de salud (insignia `SALUD: OK/DEGRADADO/PERDIDO/OFF`).

## 4. Qué mirar en una grabación

* `events.jsonl`: `TRACKER_DEGRADED`, `TRACKER_RECOVERED`, `FRAME_RESET_DEFERRED`, `TRACKER_HEALTH_GUARD`, `HEADING_ESTIMATOR`.
* `states.jsonl`: `tracker_health`, `tracker_health_reason`, `tracker_risk`, `floor_h_target_m`, `z_floor_m`, `tracker_guard_on`.
* `anda_ar_native.log`: niveles L1/L2 y Divergence Guard nativos.

## 5. Lista de prueba física

1. `record --audio --estatura 1.70` arranca con audio (corrección de `--audio` incluida).
2. Marcha 1–2 min con mirada natural: `SALUD: OK`, líneas estables, giros de ~90° respondidos en 1–3 s.
3. Mirada baja prolongada sobre suelo liso para provocar fallos de Carina: negro → recuperación nativa → líneas con el mismo tamaño y rumbo coherente, sin recalibrar.
4. Repetir con [J] en OFF para comparar. Marcar incidencias con [M].
5. Cruzar `anda_ar_native.log` con los eventos `TRACKER_*` para ver quién actuó primero.

## 6. Flujo de trabajo desde ahora

Ver [BRANCHING.md](BRANCHING.md): ramas `main`/`develop`/`lab/*`/`platform/hardware`, ramas temporales `agent/<agente>/<tarea>` en worktrees propios, merges `--no-ff` y `anda-v036 test` antes de integrar. Las ramas previas se recuperan según `docs/ARCHIVE.md`.

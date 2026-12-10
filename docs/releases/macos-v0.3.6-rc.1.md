# ANDA macOS v0.3.6-rc.1 · primera candidata estable

**Objetivo:** presentación del 17 de diciembre de 2026 · **Rama:** `main` · **Perfil:** `config/v036/viture_v036_profile.yaml` · **Lanzador:** `scripts/anda-v036`

## Estado de validación
* **Prueba física (2026-12-10, reportada por la dirección del proyecto):** referencias considerablemente más estables; no se logró provocar pérdida de seguimiento.
* **Suite automática (resultado registrado en `docs/results_v036_integration/`):** 81 pasan, 1 sensible a la carga que falla igual en v0.3.5 y pasa aislada.
* **Suite en el árbol de `main` tras la reorganización (2026-12-10):** `scripts/anda-v036 test` → 82 pasan, 0 fallan.
* **No verificado en esta release:** compilación nativa tras la reorganización y ejecución con gafas desde el nuevo árbol de worktrees (ver "Verificación posterior" en el CHANGELOG si se completa).
* No hay validación clínica.

## Contenido
Ver [ANDA_V036_PREVIEW_GUIDE.md](../ANDA_V036_PREVIEW_GUIDE.md) y [ANDA_TRACKER_HEALTH.md](../ANDA_TRACKER_HEALTH.md). El código es idéntico a la versión de trabajo v0.3.6-preview (`75eae68`); este tag añade README, historia, investigación, metodología y changelog.

## Ejecutar
```bash
scripts/anda-v036 build && scripts/anda-v036 test
scripts/anda-v036 record --audio --estatura 1.70
```

## Reproducir / empaquetar
```bash
git switch --detach macos-v0.3.6-rc.1
scripts/anda-v036 package-zip        # Releases/ANDA-V036-Preview.zip (git archive)
```
## Criterio para promover a `v0.3.6` estable
Segunda prueba física sin incidencias críticas con `--salud on` y `off`, y `test` verde en el worktree de `main`. Si hay cambios: `rc.2`.

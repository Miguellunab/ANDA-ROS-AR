# AGENTS.md · reglas para agentes (AGY, Codex, Claude)

1. Lee [docs/BRANCHING.md](docs/BRANCHING.md). Ramas de larga vida: `main`, `develop`, `lab/guidance`, `lab/sensing-calibration`, `lab/perception`, `platform/hardware`. No crees ramas de larga vida ni ramas por versión.
2. Trabaja siempre en **tu worktree** y en una rama temporal `agent/<agente>/<tarea>` cortada del área correspondiente. Nunca edites el worktree de otro agente ni cambies su rama.
3. Commits `tipo(área): resumen` en español, con trailer `Co-Authored-By` de tu agente. No reescribas historial; no `push --force`; no muevas ni borres tags de release; no crees tags fuera de la nomenclatura de `docs/BRANCHING.md`.
4. Antes de integrar: `scripts/anda-v036 test` (o el lanzador vigente en `develop`). Declara en el commit qué no pudiste verificar (hardware, nativo).
5. `main` solo lo mueve el responsable del release. Toda release lleva tag anotado y nota en `docs/releases/`.
6. Invariante de seguridad: sin seguimiento o sin suelo confirmado, las gafas muestran negro; nunca líneas simuladas. `spatial_dev` es solo para suelo plano y conocido.
7. Sin permiso de escritura en el remoto (`origin`), trabaja en local y deja el push pendiente: no uses otro medio para publicar.
8. Todo permanece dentro de `/Volumes/HumanDev/ANDA`. Grabaciones, caches y modelos no se versionan.

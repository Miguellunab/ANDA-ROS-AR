# AGENTS.md · reglas para agentes (AGY, Codex, Claude)

1. Lee [docs/BRANCHING.md](docs/BRANCHING.md). Ramas de larga vida: `main`, `develop`, `lab/guidance`, `lab/sensing-calibration`, `lab/perception`, `platform/hardware`. No crees ramas de larga vida ni ramas por versión.
2. Trabaja siempre en **tu worktree** y en una rama temporal `agent/<agente>/<tarea>` cortada del área correspondiente. Nunca edites el worktree de otro agente ni cambies su rama.
3. Commits `tipo(área): resumen` en español, con trailer `Co-Authored-By` de tu agente. No reescribas historial; no `push --force`; no muevas ni borres tags de release; no crees tags fuera de la nomenclatura de `docs/BRANCHING.md`.
4. Antes de integrar: `scripts/anda-v036 test` (o el lanzador vigente en `develop`). Declara en el commit qué no pudiste verificar (hardware, nativo).
5. `main` solo lo mueve el responsable del release. Toda release lleva tag anotado y nota en `docs/releases/`.
6. Invariante de seguridad: sin seguimiento o sin suelo confirmado, las gafas muestran negro; nunca líneas simuladas. `spatial_dev` es solo para suelo plano y conocido.
7. Sin permiso de escritura en el remoto (`origin`), trabaja en local y deja el push pendiente: no uses otro medio para publicar.
8. El espacio del proyecto es `~/Documentos/ANDA ROS AR` en el Fedora personal y `/Volumes/HumanDev/ANDA` en macOS. **Todos los worktrees, de cualquier agente, se crean en `<espacio>/worktrees/<agente>-<tarea>`**, nunca en `~/.codex/worktrees`, `.claude/worktrees` ni carpetas temporales:
   `git worktree add "$HOME/Documentos/ANDA ROS AR/worktrees/<agente>-<tarea>" -b agent/<agente>/<tarea> <área>`
   Se trasladan con `git worktree move`, no con `mv`. Datos, datasets, modelos y resultados van una sola vez en `<espacio>/Cache` (VIO en `Cache/vio`), fuera de Git y compartidos entre worktrees. Lee el backup del 11 de diciembre sin modificarlo.
9. Los commits llevan como autor la identidad git configurada en el repositorio (la del responsable); el agente va en el trailer `Co-Authored-By`. Si no hay identidad, pídela: no copies la de commits anteriores.


## Laboratorio VIO

- Abre [la guía reproducible](research/vio_lab/README.md) y [la bitácora de fase 0](research/vio_lab/FASE-0.md) antes de cambiar el benchmark.
- Basa el trabajo en `lab/sensing-calibration`. Usa el grabador y ChArUco de esa rama. El replay inicial funciona con Podman y sin ROS. Conserva la calibración, versiones, cobertura y presupuesto de CPU al repetir una comparación.
- `TEST_01` sirve para preparar el adaptador de entrada. Su calibración VITURE por unidad está pendiente. Mantén la integración y la validación física fuera del benchmark offline.

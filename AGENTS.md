# AGENTS.md · reglas para agentes (AGY, Codex, Claude)

Empieza por [docs/CONTINUAR.md](docs/CONTINUAR.md): estado real, qué hay en la placa y qué falta. Después, [docs/BRANCHING.md](docs/BRANCHING.md).

## Ramas y commits

1. Ramas de larga vida: `main`, `develop`, `lab/guidance`, `lab/sensing-calibration`, `lab/perception`, `platform/hardware`. No crees otras ni ramas por versión.
2. Trabaja en tu rama `agent/<agente>/<tarea>`, cortada de `develop` o del área, en `worktrees/agent-<agente>-<tarea>`. No edites el worktree de otro agente.
3. Al terminar, integra en el área, borra la rama y el worktree. No dejes trabajo sin commit.
4. Commits `tipo(área): resumen` en español, con trailer `Co-Authored-By`. No reescribas historia publicada, no uses `push --force`, no muevas tags de release.
5. `main` solo lo mueve el responsable del release. Cada release lleva tag anotado y nota en `docs/releases/`.

## Verificar

6. Antes de integrar, ejecuta las pruebas de [CONTINUAR.md](docs/CONTINUAR.md#pruebas-sin-gafas).
7. Di en el commit y en el documento qué se probó y dónde: en el Mac, en la mesa o caminando. No presentes una prueba de mesa como prueba caminando.

## Seguridad y privacidad

8. Sin seguimiento o sin suelo confirmado, las gafas muestran negro. Nunca líneas simuladas. `spatial_dev` es solo para suelo plano y conocido.
9. El repositorio es **público**. Participantes por código (P01…): nada de nombres, grabaciones, calibraciones personales, claves ni SDK de terceros.

## Placa UNO Q

10. Conexión: `ssh anda-unoq`. Pide el visto bueno del responsable antes de instalar o cambiar algo, y respalda lo que reemplaces.
11. La versión base es `cb26949`. Instalar desde `develop` la cambia.

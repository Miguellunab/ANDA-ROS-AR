# Metodología de ramas, commits, tags y releases

Vigente desde la reorganización del 2026-12-10. Objetivo: pocas ramas, historial legible, nada se pierde y tres agentes (AGY, Codex, Claude) pueden trabajar a la vez sin pisarse.

## 1. Ramas de larga vida (máximo 9; hoy 6)

| Rama | Para qué | Quién escribe | Se actualiza por |
|---|---|---|---|
| `main` | Releases. Cada commit de la rama es una versión etiquetada (`macos-…-rc.N` o estable) | Solo el responsable del release | `merge --no-ff` desde `develop` + tag |
| `develop` | Producto: base común de todo el trabajo nuevo (hoy `unoq-v0.3.0-preview` y macOS v0.3.6) | Cualquier agente, vía rama temporal | `merge --no-ff` de ramas temporales y de `lab/*` promovidos |
| `lab/guidance` | Investigación de líneas, rumbo, marcha, metrónomo, salud del tracker | Cualquiera | commits directos o ramas temporales |
| `lab/sensing-calibration` | Grabador, benchmark multisensor, calibración estéreo y ChArUco | Cualquiera | igual |
| `lab/perception` | Percepción con IA (SegFormer, datasets, optimización, fast pose) | Cualquiera | igual |
| `platform/hardware` | Raspberry Pi 4, Arduino UNO Q, utilidades VITURE/USB | Cualquiera | igual |

Una rama nueva de larga vida solo se crea si hay un **área** nueva (no una versión ni una funcionalidad) y se registra en esta tabla.

### Ramas temporales (no cuentan)
Una por tarea y por agente, siempre en su propio worktree:

```bash
git worktree add ../worktrees/<tarea> -b agent/<agente>/<tarea> <rama-area>     # agente: agy | codex | claude
# ... commits ...
git switch <rama-area> && git merge --no-ff agent/<agente>/<tarea>
git worktree remove ../worktrees/<tarea> && git branch -d agent/<agente>/<tarea>
```

Carpeta: `worktrees/agent-<agente>-<tarea>`, con el repositorio directamente dentro, sin subcarpetas ni copias en `~/.codex`.

Reglas: nunca dos agentes en el mismo worktree; nunca cambiar de rama dentro del worktree de otro; vida máxima de una rama temporal ≈ una semana.

## 2. Flujo

```
agent/*  ──► lab/*  ──(promoción: tests + resultados documentados)──►  develop  ──(release)──►  main + tag
platform/hardware ───────────────────────────────────────────────────►  develop
```

* Un experimento vive en su `lab/*`. Para promoverlo se fusiona a `develop` con `--no-ff`, se ejecuta `scripts/anda-v0XX test` y se documenta el resultado en [RESEARCH.md](RESEARCH.md).
* Después de cada release, `main` se fusiona hacia `develop` y las ramas `lab/*`/`platform/*` que lo necesiten (`git merge main`). No se hace rebase de ramas compartidas ni `push --force`.
* El historial **no se reescribe**, salvo la corrección de autoría única del 2026-12-17 (commits firmados por error con otra identidad). Cada agente debe comprobar `git config user.email` en el repo antes de commitear; en este Mac la identidad global no es la de Miguel, por eso el repo la fija en su `.git/config`.

## 3. Commits

`tipo(área): resumen en español, imperativo, ≤ 72 caracteres`

* tipos: `feat` `fix` `perf` `docs` `research` `test` `chore` `merge` `wip` · áreas: `guidance` `sensing` `calibration` `perception` `hardware` `core` `release` o la versión (`v0.3.7`).
* Cuerpo: qué y por qué; qué se verificó y **qué no** (p. ej. "sin probar con gafas").
* Cada agente firma con su trailer `Co-Authored-By:` y conserva su autor real. Los commits `wip` solo sirven para no perder trabajo y deben aclararse antes de promover.

## 4. Tags y releases

**Un tag = una versión estable o candidata importante, de una plataforma.** No se etiquetan commits intermedios, versiones de trabajo ni investigaciones; esos se recuperan por commit ([ARCHIVE.md](ARCHIVE.md)), por la historia de su rama de área y por [RESEARCH.md](RESEARCH.md).

Formato: `<plataforma>-vX.Y.Z[-rc.N|-preview]`, anotado (`git tag -a`).

| Plataforma | Prefijo | Qué es |
|---|---|---|
| macOS + VITURE | `macos-` | App nativa Apple Silicon (v0.3.x). **Línea principal** |
| Arduino UNO Q | `unoq-` | Port Linux ARM64; versión **propia e independiente** de macOS |

Sufijos: `-rc.N` candidata a estable · `-preview` pre-release aún sin criterio de estable · sin sufijo = estable. Un prefijo nuevo (p. ej. `linux-` o `windows-`) requiere añadir una fila aquí. Las versiones Linux v0.1–v0.2.x son históricas y viven en [ARCHIVE.md](ARCHIVE.md), sin tag.

Cada tag tiene: una nota en `docs/releases/<tag>.md`, una entrada en [CHANGELOG.md](../CHANGELOG.md) bajo el encabezado de su plataforma y un GitHub Release (pre-release si es `-rc`/`-preview`) con título `ANDA <Plataforma> vX.Y.Z` y esa nota. Las pruebas físicas se registran en la nota del release, no en tags.

Qué commit etiquetar: el de `main`. (Hasta `unoq-v0.1.0-preview`, los de `unoq-` salían de `platform/hardware`; ya está integrada en `develop`.)

## 5. Releases

1. Congelar en `develop`; `scripts/anda-v0XX test` y `verify`; prueba física.
2. `git switch main && git merge --no-ff develop`; añadir `docs/releases/<tag>.md` y la entrada del CHANGELOG.
3. `git tag -a macos-vX.Y.Z-rc.N -m "…"`; `scripts/anda-v0XX package-zip` genera el ZIP desde ese tag (`git archive`) en `Releases/`.
4. Tras la prueba física y la revisión, el mismo commit recibe el tag estable (`macos-vX.Y.Z`) o se corrige con `rc.N+1`.
5. Publicación: `git push origin main develop <ramas> --follow-tags` y `gh release create <tag> --notes-file docs/releases/<tag>.md [--prerelease] <zip>`. Un release **no está publicado** hasta hacerlo con una cuenta con permisos de escritura.

## 6. Versionado aditivo (se mantiene)

Cada versión nueva añade `scripts/anda-v0XX`, `config/v0XX/`, `Cache/v0XX-runtime`, `ANDA-V0XX-Recordings/`, `test_v0XX_*.py`, `verify_v0XX_*.py` y `docs/ANDA_V0XX_PREVIEW_GUIDE.md`; `test` sigue ejecutando las suites anteriores como regresión. Para ejecutar una versión antigua tal cual: `git worktree add ../worktrees/releases/<x> --detach <commit>` (commits en [ARCHIVE.md](ARCHIVE.md)).

## 7. Disco externo y respaldos

Todo vive en `/Volumes/HumanDev/ANDA`. Antes de cualquier operación destructiva (borrar ramas, rebase, limpieza de worktrees): `git bundle create Backups/<fecha>/all.bundle --all` y verificar con `git bundle verify`. El respaldo de la reorganización inicial está en `Backups/repo-reorg-20261210/`.

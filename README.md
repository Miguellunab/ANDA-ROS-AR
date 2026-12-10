# ANDA · ROS-AR

**ANDA** es un sistema de realidad aumentada para asistir la marcha: dibuja **líneas transversales verdes ancladas al suelo** en las gafas **VITURE Luma Ultra** para que la persona use referencias visuales al caminar. Desde la v0.3.4 añade un **metrónomo CoreAudio adaptativo** para el cuidado rítmico de la marcha.

> Ninguna versión de ANDA está clínicamente validada. Las métricas de este repositorio son técnicas (offline y pruebas físicas de ingeniería).
> Invariante de seguridad: si se pierde el seguimiento o no hay un suelo confirmado, las gafas muestran **negro puro**; nunca líneas inventadas.

## Versión actual

| | |
|---|---|
| **Candidata estable** | [`macos-v0.3.6-rc.1`](docs/releases/macos-v0.3.6-rc.1.md): objetivo de la presentación del 17-dic-2026 |
| Rama | `main` |
| Plataforma | macOS Apple Silicon + VITURE Luma Ultra (SDK Carina 6DoF) |
| Guía de uso | [docs/ANDA_V036_PREVIEW_GUIDE.md](docs/ANDA_V036_PREVIEW_GUIDE.md) |

## Ejecutarla

Requisitos: Mac Apple Silicon, entorno pixi/ROS 2 en `anda_env`, SDK VITURE y gafas conectadas (solo `run`/`record`).

```bash
scripts/anda-v036 build                              # binarios nativos + colcon
scripts/anda-v036 test                               # pytest (no requiere gafas)
scripts/anda-v036 record --audio --estatura 1.70     # sesión grabada con audio
scripts/anda-v036 stop                               # cierra procesos y restaura pantallas
scripts/anda-v036 --help
```

Visor: `[E]` alterna el estimador de rumbo, `[J]` la guarda de salud del tracker, `[M]` marca incidencias.

## Cómo está organizado el repositorio

```
main                     releases (solo candidatas y estables, siempre con tag de plataforma)
develop                  integración: base de todo el trabajo nuevo
lab/guidance             investigación: líneas, rumbo, marcha, audio, salud del tracker
lab/sensing-calibration  investigación: grabador, benchmark multisensor, calibración estéreo/ChArUco
lab/perception           investigación: percepción con IA (era v0.2: SegFormer, datasets, optimización)
platform/hardware        plataformas: Raspberry Pi 4, Arduino UNO Q, utilidades VITURE/USB
```

## Versiones disponibles (tags y releases)

Solo se etiquetan versiones estables y candidatas importantes, con el prefijo de su plataforma, porque cada una evoluciona a su ritmo:

| Tag | Plataforma | Estado |
|---|---|---|
| `macos-v0.3.6-rc.1` | macOS Apple Silicon + VITURE Luma Ultra | **candidata estable (actual)** |
| `unoq-v0.1.0-preview` | Arduino UNO Q (Linux ARM64) | pre-release (portado desde macOS v0.3.3) |
| `linux-v0.2.6` | Linux x86-64 / Raspberry Pi, ROS 2 en Podman | histórica (última de su generación) |
| `linux-v0.1` | Linux, ArUco | histórica (primer pipeline completo) |

Notas por release: [docs/releases/](docs/releases/). Ramas y versiones intermedias anteriores: [docs/ARCHIVE.md](docs/ARCHIVE.md).

## Documentación

| Quiero… | Leer |
|---|---|
| Entender el proyecto y su evolución | [docs/PROJECT_HISTORY.md](docs/PROJECT_HISTORY.md) |
| Ver qué investigamos y con qué resultados | [docs/RESEARCH.md](docs/RESEARCH.md) |
| Trabajar en el repo (ramas, commits, tags, agentes) | [docs/BRANCHING.md](docs/BRANCHING.md) |
| Ver cada release | [CHANGELOG.md](CHANGELOG.md) · [docs/releases/](docs/releases/) |
| Recuperar ramas/versiones antiguas | [docs/ARCHIVE.md](docs/ARCHIVE.md) |
| Entender la arquitectura | [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) |
| Índice completo | [docs/README.md](docs/README.md) |
| Reglas para agentes (AGY, Codex, Claude) | [AGENTS.md](AGENTS.md) |

## Mapa del código

* `native/anda_mac_ar/`: app Cocoa nativa (render a 60 Hz, Carina 6DoF + IMU), control de pantallas y metrónomo CoreAudio.
* `src/anda_ar_v03/`: paquete ROS 2 de la generación v0.3 (núcleo espacial sin IA, filtro de movimiento, motor de marcha, salud del tracker, rumbo robusto).
* `src/anda_ar_{camera,pose,perception,floor,occupancy,algorithm,lines,system,v02}/`: generación v0.1–v0.2 (Linux/Podman, con IA).
* `config/v03X/`: perfiles por versión (parámetros sin medir llevan `calibrated: false`).
* `scripts/anda-v03X`: lanzador de cada versión (aditivo: las anteriores siguen ejecutables).
* `research/`, `scripts/*-lab`: laboratorios y resultados reproducibles.

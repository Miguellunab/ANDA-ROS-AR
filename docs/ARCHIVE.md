# Archivo de ramas y versiones históricas

Hasta el 2026-12-10 el repositorio tuvo 39 ramas y 59 tags. Se consolidó en 6 ramas y solo los tags de release (ver [BRANCHING.md](BRANCHING.md)). **No se perdió ningún commit**: todas las puntas siguen en el historial de las ramas de área indicadas abajo, con sus hashes y autoría originales.

## Recuperar una rama o versión

```bash
git switch -c <nombre-recuperado> <commit>        # rama nueva en ese commit
git worktree add ../worktrees/releases/<x> --detach <commit>   # ejecutar esa versión tal cual
```

Respaldo adicional completo (todas las ramas y tags originales): `Backups/repo-reorg-20261210/anda-ros-ar-all.bundle` (`git clone <bundle>`).

## Ramas originales

| Rama original | Punta | Contenida en | Último commit |
|---|---|---|---|
| `anda-v0.1` | `89a7a5ff` | `main` | feat(v0.1): integrate occupancy map and world-anchored line planning |
| `anda-v0.2` | `a7f8fdf7` | `main` | feat(v0.2): implement natural visual floor anchoring without ArUco |
| `development/pi4-hardware` | `25795cd7` | `platform/hardware` | Document Raspberry Pi hardware modes, calibration and upgrade workflow |
| `development/v0.2.1` | `f0447828` | `main` | feat(v0.2.1): decouple perception, optimize tracking/rendering, and im |
| `development/v0.2.2` | `3ef3cb11` | `main` | Record V0.2.2 verification and hardware limits |
| `development/v0.2.3` | `ed7bce7e` | `main` | Document ANDA V0.2.3 validation, multi-model results, and usage |
| `development/v0.2.4` | `007148c7` | `main` | Document ANDA V0.2.4 usage, metrics, improvements, and limitations |
| `development/v0.2.4-fast-pose` | `310725e3` | `lab/perception` | Document fast pose validation and define the source archive |
| `development/v0.2.5` | `3f02e992` | `main` | v0.2.5: finalize planner, launch defaults, docs, and final benchmark r |
| `development/v0.2.6` | `febf370f` | `main` | v0.2.6: add streaming evaluator, benchmark results, and documentation |
| `development/v0.3.0` | `e76cc668` | `main` | fix(v0.3.0): polish Dev Viewer layout, BEV rendering, and CLI cleanup |
| `development/v0.3.1` | `3a0c3060` | `main` | feat(v0.3.1): add AI-free Carina 6DoF spatial core, Dev Viewer, and re |
| `development/v0.3.2-preview` | `13ec84d7` | `main` | feat(v0.3.2-preview): add synchronized full-session hybrid and side-by |
| `development/v0.3.3-preview` | `7d6f3fa7` | `main` | feat(v0.3.3-preview): decouple viewer render loop and stream live Vide |
| `development/v0.3.4-preview` | `56e71846` | `main` | feat(v0.3.4-preview): add Carina VIO L1/L2 auto-recovery, divergence g |
| `development/v0.3.5-preview` | `991dbd72` | `main` | feat(v0.3.5-preview): add unified v0.3.5 profile, anda-v035 launcher,  |
| `development/v0.3.6-preview` | `75eae68c` | `main` | docs(v0.3.6-preview): resultados de integracion y laboratorios de salu |
| `development/viture-camera-renderer` | `41b291f8` | `main` | Integrar cámara frontal y visor VITURE en ANDA V0.2.7 |
| `development/viture-hardware-bridge` | `26a9e93e` | `platform/hardware` | viture: add ANDA ECO 6DoF-only tool, dual-xHCI USB mapper, and isolati |
| `main` | `9cabe77c` | `main` | feat(floor): implement metric floor reconstruction and top-down map fo |
| `phase-2d-occupancy` | `1e0a0110` | `main` | feat(occupancy): implement dynamic occupancy and obstacle map for phas |
| `phase-2e-algorithm` | `f62fc40f` | `main` | feat(algorithm): port simulated world-anchored line planning |
| `raspberry-pi-portability` | `b450ee24` | `main` | feat: prepare ANDA V0.2 for Raspberry Pi ARM64 |
| `research-markerless-tracking` | `54676f54` | `lab/perception` | Document markerless floor tracking options for ANDA |
| `research/ai-lab` | `a7d50851` | `lab/perception` | Add visual comparisons, license audit, training strategy, and AI Lab r |
| `research/charuco-calibration-app` | `8dca0e17` | `lab/sensing-calibration` | Keep RGB closed in individual grayscale modes |
| `research/dataset-lab` | `10f27155` | `lab/perception` | Publish real-scene measurements and repeatable experiment reports |
| `research/fast-pose-provider` | `6782555c` | `lab/perception` | Package the fast pose research branch with git archive |
| `research/multi-model-perception` | `0c94a0b9` | `lab/perception` | Publish multi-model perception experiments, tuned presets, and report |
| `research/multisensor-benchmark` | `ce9eb0b5` | `lab/sensing-calibration` | research(benchmark): add offline multisensor V0.3.1 replay, signal for |
| `research/multisensor-recorder` | `8abfef42` | `lab/sensing-calibration` | Preserve recorder revision when running from a source archive |
| `research/near-proximity-lab` | `03d1642f` | `main` | research(v0.3.2-lab): add fixed-lattice OLED near-proximity rule, proj |
| `research/optimization-lab` | `34beae6a` | `lab/perception` | Publish the first V0.2.2 optimization campaign and safety findings |
| `research/progressive-heading-lab` | `a27c0789` | `main` | research(v0.3.2-lab): add progressive line renewal, experimental hybri |
| `research/replay-lab` | `1365ece3` | `lab/perception` | Document Replay Lab experiments and VITURE stream contract |
| `research/robust-walking-heading` | `05cd43c7` | `main` | docs(robust-walking-heading): salud del tracker, alturas, integracion  |
| `research/stereo-calibration-guided` | `b65f6b75` | `lab/sensing-calibration` | wip(recorder): preservar almacenamiento SQLite WAL del grabador y benc |
| `research/stereo-calibration-lab` | `7950abdc` | `lab/sensing-calibration` | test: make stereo calibration regression discoverable by pytest |
| `research/uno-q-portability` | `ceb1e3b7` | `platform/hardware` | perf(uno-q): optimize native C++/GLES2 bridge, direct runtime event lo |

## Ramas de agentes cerradas el 21-dic-2026

Al cerrar el prototipo se integraron las 35 ramas `agent/*` en su área y se borraron del remoto. Los documentos que nombran una de estas ramas hablan del commit de esta tabla.

| Rama | Punta | Contenida en | Último commit |
|---|---|---|---|
| `agent/claude/anda-go` | `3b5dc552` | `lab/guidance` | feat(hardware): anda-musica reproduce las canciones que pide el teléfono |
| `agent/claude/anda-lab` | `4efa90b6` | `lab/guidance` | wip(guidance): subida de sesiones de ANDA LAB y mejoras de lab_run/lab_replay |
| `agent/claude/anda-lab-geometria` | `773a281c` | `lab/guidance` | fix(guiado): quieto y firme conmutables en marcha desde anda-lab |
| `agent/claude/anda-lab-pruebas` | `15d02691` | `lab/guidance` | feat(guidance): sesiones de evaluación de ANDA LAB con versión fijada |
| `agent/claude/anda-lab-rapido` | `7fa053fe` | `lab/guidance` | docs(guidance): escala medida con cinta en ANDA LAB (0,967) y vista tapada junto a la pare |
| `agent/claude/anda-servicio` | `d556b275` | `lab/guidance` | feat(hardware): servicio ANDA con voz, BLE y arreglo CTA del audio |
| `agent/claude/anda-vio` | `589b7e4a` | `lab/guidance` | docs(sensing): restaura la cabecera de la tabla offline |
| `agent/claude/filtro-vibracion` | `a941408f` | `lab/guidance` | docs(guiado): prueba caminando del filtro y versión base cb26949 |
| `agent/claude/giro-suelo` | `5411397b` | `lab/guidance` | wip(guidance): giro rápido, recuperación y centrado del suelo |
| `agent/claude/prueba-estatura` | `2335a344` | `lab/guidance` | feat(guidance): prueba por estatura con marco del área proyectable |
| `agent/claude/pruebas-oficina` | `9dedf19e` | `lab/guidance` | wip(guidance): pruebas de oficina, metrónomo adaptativo y herramientas de audio |
| `agent/claude/unoq-3d-consumo` | `4bde9b5b` | `platform/hardware` | feat(hardware): medición de consumo del modo 3D y sonido del menú |
| `agent/claude/unoq-audit` | `4e4053b1` | `lab/guidance` | docs(hardware): auditoria de rendimiento de ANDA v0.3.3 en UNO Q |
| `agent/claude/unoq-calibrador` | `3243b6a0` | `platform/hardware` | feat(hardware): calibrador guiado, botón de menú y arranque desde Full SBS |
| `agent/claude/unoq-carina-lab` | `b2918d16` | `lab/guidance` | docs(unoq-lab): SDK 2.4.3, convención del callback de pose y relectura del primer E0 |
| `agent/claude/unoq-dsc` | `4a8d431f` | `platform/hardware` | feat(hardware): comandos para presentar el prototipo (2D, 3D, calibrar, voz) |
| `agent/claude/unoq-remote-diag` | `26cd9639` | `lab/guidance` | docs(unoq): medidas en la placa del diagnóstico remoto (compila con ambos SDK, wifi, coste |
| `agent/claude/unoq-spatial-fusion` | `3ef7c89d` | `lab/guidance` | feat(unoq): fusión espacial IMU + Carina para estabilizar las referencias al caminar |
| `agent/claude/unoq-stable` | `d2de4518` | `lab/guidance` | docs(unoq): estado de unoq-stable, pruebas S1–S5 y siguiente sesión |
| `agent/claude/unoq-v036` | `53c4e75e` | `platform/hardware` | docs(unoq): plan de paridad con macOS |
| `agent/claude/vio-final` | `875c2d54` | `lab/guidance` | docs(sensing): resúmenes de los barridos de la consolidación de ANDA VIO |
| `agent/claude/vio-hw` | `167f6ec4` | `lab/guidance` | docs(sensing): corrige el ahorro atribuido solo al posicionamiento |
| `agent/claude/vio-lite` | `69e7752a` | `lab/guidance` | feat(sensing): ANDA VIO Lite, estimador ligero intercambiable con v3 |
| `agent/claude/vio-unoq` | `cd9f4aeb` | `lab/guidance` | feat(sensing): ANDA VIO perfil unoq con compilación ARM64 y banco para el UNO Q |
| `agent/claude/vio-v2` | `57c8ca6f` | `lab/guidance` | feat(sensing): ANDA VIO v2 con relocalización sobre mapa local de keyframes |
| `agent/claude/vio-v3` | `c43c3740` | `lab/guidance` | feat(sensing): ANDA VIO v3 con odometría inmediata y mapa con consenso |
| `agent/codex/anclas-lite` | `ae161910` | `lab/guidance` | fix(sensing): corrige escala de Lite y agrupa IMU en el UNO Q |
| `agent/codex/anda-sbs` | `a7b0f3b7` | `platform/hardware` | wip(hardware): banco, barrido y guía DSC nativos en el host DSI |
| `agent/codex/anda-voz` | `2ddb5e71` | `platform/hardware` | fix(hardware): sincroniza la palabra visible y la pregunta de lectura |
| `agent/codex/audio-dp` | `64e35521` | `platform/hardware` | fix(hardware): corrige la alineación PCM de VITURE con S24_LE |
| `agent/codex/carina-lifecycle` | `64e8c800` | `platform/hardware` | feat(hardware): supervise Carina en un proceso independiente |
| `agent/codex/carina-sdk` | `74468247` | `platform/hardware` | feat(hardware): selecciona el SDK Carina por sesión en UNO Q |
| `agent/codex/carina-stability` | `f5c767c1` | `lab/guidance` | fix(hardware): evita reinicios prematuros de Carina en UNO Q |
| `agent/codex/unoq-v036-perf` | `6691bfc0` | `lab/guidance` | perf(hardware): aligera el runtime directo de UNO Q |
| `agent/codex/vio-fase-0` | `12a84b5a` | `lab/guidance` | research(sensing): prepara el laboratorio VIO sin ROS |

`agent/codex/carina-lifecycle` está en `platform/hardware`, pero su código **no** se llevó a `develop`: reestructura la misma app que usa la versión presentada ([detalle](ANDA_UNOQ_CARINA_LIFECYCLE.md)).

Otros puntos útiles: `cb26949`, versión base instalada en la placa para tomar datos; `0fa7c9f`, primera imagen 3D por ojo validada en el UNO Q (17-dic).

## Versiones históricas (sin tag; solo commit)

Incluye la generación Linux/Raspberry Pi (v0.1–v0.2.7, ROS 2 en Podman, lanzador `scripts/anda`), de la que solo se conservan las guías y estos commits.

| Versión | Commit | Fecha |
|---|---|---|
| v0.1 | `89a7a5ff` | 2026-12-01 |
| v0.2 | `a7f8fdf7` | 2026-12-01 |
| v0.2.1 | `f0447828` | 2026-12-01 |
| v0.2.2 | `3ef3cb11` | 2026-12-01 |
| v0.2.3 | `ed7bce7e` | 2026-12-02 |
| v0.2.4 | `007148c7` | 2026-12-02 |
| v0.2.5 | `3f02e992` | 2026-12-02 |
| v0.2.6 | `febf370f` | 2026-12-02 |
| v0.2.7 | `41b291f8` | 2026-12-08 |
| v0.3.0 | `e76cc668` | 2026-12-08 |
| v0.3.1 | `3a0c3060` | 2026-12-08 |
| v0.3.2-preview | `13ec84d7` | 2026-12-09 |
| v0.3.3-preview | `7d6f3fa7` | 2026-12-09 |
| v0.3.4-preview | `56e71846` | 2026-12-10 |
| v0.3.5-preview | `991dbd72` | 2026-12-10 |
| v0.3.6-preview | `75eae68c` | 2026-12-10 |

Las notas de cada versión están en [PROJECT_HISTORY.md](PROJECT_HISTORY.md) y en sus guías `docs/ANDA_V0*.md`. Los resultados de investigación, en [RESEARCH.md](RESEARCH.md).

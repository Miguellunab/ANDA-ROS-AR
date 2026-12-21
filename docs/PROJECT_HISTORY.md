# Historia de ANDA

ANDA nació el 2026-11-30 como un pipeline ROS 2 en Linux y evolucionó en tres generaciones hasta el sistema nativo de macOS con gafas VITURE. Solo las filas en **negrita** tienen tag de release (macOS v0.3.6-rc.1); las demás se recuperan por su commit (`git switch --detach <commit>`), ver [ARCHIVE.md](ARCHIVE.md). Las guías por versión están en `docs/`.

## Generaciones

| Generación | Plataforma | Idea central |
|---|---|---|
| **v0.1** | Linux/Fedora, ROS 2 Jazzy, Podman, cámara USB | Marcadores ArUco → pose 6DoF → suelo métrico → ocupación → líneas ancladas al mundo |
| **v0.2.x** | Linux, Raspberry Pi 4 | Anclaje natural al suelo **sin marcadores**: segmentación SegFormer-B0 (ONNX INT8), seguimiento de suelo SE(3), planificador de corredor |
| **v0.3.x** | macOS Apple Silicon + VITURE Luma Ultra | Pose Carina 6DoF de las gafas, núcleo espacial **sin IA**, render nativo 60 Hz, metrónomo, recuperación y salud del tracker |

## Versiones

| Versión | Fecha | Commit | Qué aportó | Guía |
|---|---|---|---|---|
| `v0.1` | 2026-12-01 | `89a7a5f` | Pipeline completo con ArUco, mapa de ocupación y planificador | [ANDA_V01](ANDA_V01.md) |
| `v0.2` | 2026-12-01 | `a7f8fdf` | Anclaje natural al suelo sin ArUco | [ANDA_V02](ANDA_V02.md) |
| `v0.2.1` | 2026-12-01 | `f044782` | Percepción desacoplada, tracking y render optimizados, evasión de obstáculos | [V02_1](ANDA_V02_1.md) |
| `v0.2.2` | 2026-12-01 | `3ef3cb1` | Portabilidad a Raspberry Pi (ARM64) integrada | [PORTABILITY](PORTABILITY.md) |
| `v0.2.3` | 2026-12-02 | `ed7bce7` | Percepción multimodelo, geometría SE(3), planificador de corredor continuo | [V02_3](ANDA_V02_3.md) |
| `v0.2.4` | 2026-12-02 | `007148c` | Guía cercana de marcha, persistencia de corredor | [V02_4](ANDA_V02_4.md) |
| `v0.2.5` | 2026-12-02 | `3f02e99` | Espacios abiertos, vertical real, ANDA Benchmark 01 | [V02_5](ANDA_V02_5.md) |
| `v0.2.6` | 2026-12-02 | `febf370` | Persistencia espacial, regularización de alabeo, evaluador en streaming | [V02_6](ANDA_V02_6.md) |
| `v0.2.7` | 2026-12-08 | `41b291f` | Cámara frontal y visor VITURE | [V02_7](ANDA_V02_7.md) · [viture-camera-renderer](viture-camera-renderer.md) |
| `v0.3.0` | 2026-12-08 | `e76cc66` | App nativa macOS + Dev Viewer sobre Carina | [V03_0](ANDA_V03_0.md) |
| `v0.3.1` | 2026-12-08 | `3a0c306` | **Núcleo espacial 6DoF sin IA**, líneas con identidad y deriva 0 mm | [V03_1](ANDA_V03_1.md) |
| `v0.3.2-preview` | 2026-12-09 | `13ec84d` | Vídeos híbridos sincronizados; renovación progresiva de líneas y regla de proximidad (labs integrados) | [V032](ANDA_V032_PREVIEW_GUIDE.md) |
| `v0.3.3-preview` | 2026-12-09 | `7d6f3fa` | Visor desacoplado y MP4 en vivo (VideoToolbox) | [V033](ANDA_V033_PREVIEW_GUIDE.md) |
| `v0.3.4-preview` | 2026-12-10 | `56e7184` | Recuperación Carina VIO L1/L2, Divergence Guard, **metrónomo adaptativo** | [V034](ANDA_V034_PREVIEW_GUIDE.md) |
| `v0.3.5-preview` | 2026-12-10 | `991dbd7` | Base común: v0.3.4 + rumbo robusto | [V035](ANDA_V035_PREVIEW_GUIDE.md) |
| `v0.3.6-preview` | 2026-12-10 | `75eae68` | Salud del tracker, recuperación sin recalibrar, rumbo robusto v2 | [V036](ANDA_V036_PREVIEW_GUIDE.md) · [salud](ANDA_TRACKER_HEALTH.md) |
| **`macos-v0.3.6-rc.1`** | 2026-12-10 | ver [release](releases/macos-v0.3.6-rc.1.md) | **Primera candidata estable** (misma base que v0.3.6-preview + reorganización y documentación) | [release](releases/macos-v0.3.6-rc.1.md) |

## Línea de tiempo resumida

* **30-nov → 1-dic:** fases 1A–2E (cámara, ArUco, suelo, ocupación, planificador) y v0.1/v0.2; en paralelo, laboratorios de reproducción, datasets, optimización e IA sobre v0.2.2.
* **2-dic:** v0.2.3–v0.2.6 (multimodelo, marcha cercana, espacios abiertos).
* **8-dic:** salto a macOS/VITURE (v0.2.7–v0.3.1); grabador multisensorial y benchmark offline de las cuatro capturas reales.
* **9-dic:** v0.3.2–v0.3.3 y laboratorios de transición progresiva/proximidad; calibración estéreo y ChArUco.
* **10-dic:** v0.3.4 (AGY) y rumbo robusto (Claude) → base común v0.3.5 → v0.3.6 con salud del tracker. Prueba física satisfactoria: referencias más estables y sin pérdida de seguimiento provocable → candidata a la presentación del 17-dic.

* **11 al 13-dic:** port de v0.3.6 al UNO Q, estudio de Carina y desarrollo de ANDA VIO, el seguimiento propio.
* **14 al 16-dic:** ANDA LAB en el UNO Q con VIO Lite, pruebas con participantes, audio por las gafas y filtro de vibración. Versión base `cb26949`.
* **17 al 18-dic:** servicio para la app del teléfono, guía por voz, imagen 3D por ojo y comandos para presentar.
* **21-dic:** cierre del prototipo. Ramas de agentes integradas y `unoq-v0.3.0-preview`. El trabajo sigue en enero de 2027: [CONTINUAR.md](CONTINUAR.md).

Las investigaciones que no entraron en la línea principal están en [RESEARCH.md](RESEARCH.md); sus ramas originales se recuperan según [ARCHIVE.md](ARCHIVE.md).

## Equipo y autoría

Autores en el historial: **Miguel Angel Lopez Jaramillo** (dirección del proyecto) y los agentes **Codex**, **AGY/Antigravity** y **Claude**. El reparto histórico de fases 1A–1B está en [history/COORDINATION_fases_1A_1B.md](history/COORDINATION_fases_1A_1B.md). El 2026-12-17 se corrigió la autoría: los commits que un agente firmó por error con la identidad de otra cuenta se reasignaron a Miguel (los hashes cambiaron; no cambió el contenido ni las fechas).

## Plataformas

macOS (línea principal, `macos-v…`), Arduino UNO Q (`unoq-v…`, portado el 2026-12-09 desde macOS v0.3.3; versión propia) y Linux (v0.1–v0.2, histórica y sin tags). Ver [BRANCHING.md](BRANCHING.md#4-tags-y-releases).

# Changelog

Formato basado en *Keep a Changelog*; versionado `<plataforma>-vX.Y.Z[-rc.N|-preview]`. Historia completa en [docs/PROJECT_HISTORY.md](docs/PROJECT_HISTORY.md).

## [Sin publicar]

# macOS (`macos-v…`)

## [0.3.6-rc.1] · 2026-12-10 · primera candidata estable
Base: v0.3.6-preview (`75eae68`). Prueba física satisfactoria reportada por el equipo: referencias notablemente más estables y sin pérdida de seguimiento provocable.
### Añadido
* Monitor de salud del tracker, recuperación sin recalibrar con puente giroscópico, alturas física/render separadas (`--estatura`), toggle `[J]`/`--salud`.
* Rumbo robusto v2 (estimador por zancada con σ, guardas, confirmación 0.25 s).
### Organización
* Repositorio reorganizado en 6 ramas por área, tags de release por plataforma y [docs/ARCHIVE.md](docs/ARCHIVE.md); documentación de metodología. Sin cambios de código respecto a `v0.3.6-preview`.
Ver [nota de release](docs/releases/macos-v0.3.6-rc.1.md).

## Versiones de trabajo previas (sin tag; commits en [ARCHIVE.md](docs/ARCHIVE.md))

### 0.3.5-preview · 2026-12-10
Base común: Carina VIO L1/L2 + metrónomo adaptativo (v0.3.4) + rumbo robusto.
### 0.3.4-preview · 2026-12-10
Recuperación nativa de Carina, Divergence Guard, metrónomo CoreAudio adaptativo, grabación y telemetría.
### 0.3.3-preview · 2026-12-09
Visor desacoplado y MP4 en vivo con VideoToolbox.
### 0.3.2-preview · 2026-12-09
Vídeos híbridos sincronizados; renovación progresiva de líneas y regla de proximidad.
### 0.3.1 · 2026-12-08
Núcleo espacial 6DoF sin IA, líneas con identidad, Dev Viewer, benchmark VITURE.
### 0.3.0 · 2026-12-08
App nativa macOS y Dev Viewer sobre Carina.
### 0.2.7 … [0.2.1] · 2026-12-01 … 2026-12-08
Serie v0.2.x (anclaje natural sin marcadores, multimodelo, marcha cercana, espacios abiertos, visor VITURE). Detalle en la tabla de historia.
### 0.2 / 0.1 · 2026-12-01
Anclaje sin ArUco / pipeline ArUco completo.

# Arduino UNO Q (`unoq-v…`)

## [0.1.0-preview] · 2026-12-09 · pre-release
Port de macOS v0.3.3 a Linux ARM64: render GLES2, bucle directo, visor web, app GTK y diagnóstico de deriva VIO. Rama `platform/hardware`. Sin validación física registrada en este repositorio. Ver [nota](docs/releases/unoq-v0.1.0-preview.md).

# Linux (`linux-v…`, generación histórica)

## [0.2.6] · 2026-12-02
Última versión de la generación Linux: anclaje sin marcadores, persistencia espacial, regularización de alabeo. Ver [nota](docs/releases/linux-v0.2.6.md).
## [0.1] · 2026-12-01
Primer pipeline completo con ArUco. Ver [docs/ANDA_V01.md](docs/ANDA_V01.md).

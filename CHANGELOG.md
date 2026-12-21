# Changelog

Formato basado en *Keep a Changelog*; versionado `<plataforma>-vX.Y.Z[-rc.N|-preview]`. Historia completa en [docs/PROJECT_HISTORY.md](docs/PROJECT_HISTORY.md).

## ANDA LAB geometría (UNO Q, 2026-12-15, candidata sin probar con gafas, `agent/claude/anda-lab-geometria`)

- El suelo ya no se hunde al mirar abajo: las líneas avanzan con la persona 4 cm por metro en vez de 18 (reproducción de las sesiones llanas del 14-dic).
- Primera fila más cerca del borde al bajar la vista (hueco mediano 22 → 12 cm) sin mover nunca líneas visibles.
- Menos giros falsos de la pista (41 → 15) usando la cabeza como aval de la marcha; los vistazos cortos en pausa ya no la arrastran.
- Separación entre líneas de 42 a 33 cm, pensada para pasos cortos y ajustable en marcha (`anda-lab separacion CM`).
- Un interruptor por mejora (`anda-lab mejora NOMBRE on|off`), `start --original` y `anda-lab volver`. Detalle y límites en `docs/ANDA_LAB_GEOMETRIA.md`.

## ANDA LAB: sesiones de evaluación (2026-12-14, `agent/claude/anda-lab-pruebas`)

- `scripts/anda-prueba` (solo Mac): participante por código, altura de ojos, nombre y duración; parada automática en la placa, comprobación de la versión exacta y del espacio, respaldo y restauración. No cambia nada instalado en la placa.
- Referencia de las pruebas: `79472a3` (código instalado `d2ee535`; después solo hay documentación). Huellas en `research/anda_lab/referencia/`. Guía: `docs/ANDA_LAB_PRUEBAS.md`.

## ANDA LAB rápido (UNO Q, 2026-12-14 tarde, experimental, `agent/claude/anda-lab-rapido`)

- Líneas a los ~4,6 s en vez de 14,6 s: espera de 2 s tras la primera pose válida y prueba de gafas puestas en bloques de 1 s (umbral 0,14°, medido en las grabaciones del 14-dic).
- Menos vibración: el motor reparte la corrección visual de giro en 50 ms (`smooth_rot_ms`, ya existente).
- Escrituras a disco fuera de los hilos de pose, render, lectura del motor y bucle del núcleo (apagones de ~1,2 s con el motor válido).
- Render con la pose tomada al dibujar y predicción ajustable en marcha (`anda-lab prediccion MS`). Detalle en `docs/ANDA_LAB.md`.

## ANDA LAB (UNO Q, 2026-12-14, sin validar en marcha)

- Marcha con líneas sobre ANDA VIO Lite, armado al estar quieto, grabación sincronizada y reproducible, mando desde el Mac.
- Corrige la compilación sin SDK y descarta la escena al perder seguimiento. Guía en `docs/ANDA_LAB.md`.
- Corrige que las líneas no aparecieran nunca estando quieto: el anclaje exigía girar 20° o moverse 15 cm como prueba de llevar puestas las gafas; ahora usa el micro-movimiento de la cabeza. `recentrar` fuerza el anclaje, `start` avisa `ANCLADO` y el informe dice por qué no hubo líneas.
- Nombres de sesión con fecha, participante y prueba; subida a Google Drive al terminar, verificada con `rclone check` antes de borrar de la placa, con reintento (`anda-lab subir`).

## [Sin publicar]

### UNO Q · diagnóstico remoto (`agent/claude/unoq-remote-diag`)
* Emisor ligero en `anda_ar_linux` (`--diag`) y estación Mac `tools/remote_diag/anda-diag` (panel, grabación sincronizada, `replay`, `report`, `inspect`): cámaras RGB/estéreo originales, poses cruda/fusionada/render, IMU, escena, rendimiento y eventos; fuentes activables en caliente, pre-roll/ráfaga al perder el seguimiento. Ver `docs/ANDA_UNOQ_REMOTE_DIAG.md`.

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

## [0.3.0-preview] · 2026-12-21 · pre-release · cierre del prototipo
Integra las ramas de agentes en `develop` y `main`. Solo tiene pruebas automáticas; el conjunto no se ha instalado en la placa.
### Añadido
* ANDA VIO Lite como seguimiento propio y ANDA LAB: geometría del suelo, filtro de vibración, sesiones con participantes.
* Servicio de la app por BLE con metrónomo, música, guía por voz y resumen de marcha.
* Imagen por ojo (3D), calibrador guiado y comandos para presentar.
* Mejoras apagadas por defecto: `giro`, `recuperacion`, `centrado`.
Ver [nota de release](docs/releases/unoq-v0.3.0-preview.md).

## [0.2.0-preview] · 2026-12-10 · nunca publicada
Base: macOS v0.3.6-rc.1 (`main` `cf30e4c`). Rama `platform/hardware`.
### Añadido
* Núcleo v0.3.6 en el runtime directo: rumbo robusto, salud del tracker con recuperación sin recalibrar, alturas por estatura (`--estatura`, `--estimator`, `--salud`).
* Puente nativo Linux: guardia de divergencia VIO, recuperación Carina Nivel 1/2, latido `status=1` ante errores del SDK, recentrado solo con tracking, log nativo (`--log-file`).
* `scripts/anda-unoq`: perfil v036, `version`, `update` desde GitHub, `test` completo y `verify` de equivalencia con macOS (`config/uno_q/v036_mac_baseline.json`).
* Auditoría de rendimiento de v0.3.3 en UNO Q ([docs](docs/UNOQ_PERFORMANCE_AUDIT.md)).
### Cambiado
* Audio y cámara RGB desactivados por ahora (flags de audio aceptados e ignorados).
### Verificación
* 101 pruebas en el Mac; equivalencia sintética con macOS. **Sin prueba física ni compilación con SDK registradas** al crear esta nota.
Ver [nota de release](docs/releases/unoq-v0.2.0-preview.md).

## [0.1.0-preview] · 2026-12-09 · pre-release
Port de macOS v0.3.3 a Linux ARM64: render GLES2, bucle directo, visor web, app GTK y diagnóstico de deriva VIO. Rama `platform/hardware`. Sin validación física registrada en este repositorio. Ver [nota](docs/releases/unoq-v0.1.0-preview.md).

# Linux (v0.1–v0.2.x, histórica, sin tags)

Ver [docs/ARCHIVE.md](docs/ARCHIVE.md) y [docs/PROJECT_HISTORY.md](docs/PROJECT_HISTORY.md).

# ANDA UNO Q v0.2.0-preview · base macOS v0.3.6-rc.1

**Plataforma:** Arduino UNO Q (Linux ARM64) · **Rama:** `platform/hardware` · **Lanzador:** `scripts/anda-unoq` · **Perfil:** `config/v036/viture_v036_profile.yaml`
**Estado:** pre-release preparada para las primeras caminatas de prueba. Sin validación física todavía (ver "Qué falta verificar").

Esta versión sustituye al port de v0.3.3 (`unoq-v0.1.0-preview`, guía histórica en [ANDA_UNO_Q_GUIDE.md](ANDA_UNO_Q_GUIDE.md)). Conserva el núcleo espacial y la recuperación de macOS v0.3.6-rc.1; el audio y la cámara RGB quedan desactivados.

## 1. Qué contiene

| Componente | Origen | Estado en UNO Q |
| --- | --- | --- |
| Núcleo espacial (`spatial_core`, `motion_filter`, filtro causal 30,3 Hz, proximidad OLED, mirada abajo) | macOS v0.3.6 | Idéntico (mismo Python) |
| Rumbo robusto por ciclo de marcha (`heading_estimator`, `[E]` en Mac → `--estimator`) | macOS v0.3.6 | Activo por defecto (`gait_cycle`) |
| Salud del tracker + recuperación sin recalibrar (`tracker_health`, `--salud`) | macOS v0.3.6 | Activo por defecto |
| Alturas física/render por estatura (`--estatura`) | macOS v0.3.6 | Soportado |
| Guardia de divergencia VIO + recuperación Carina Nivel 1/2 + latido `status=1` ante errores SDK | macOS v0.3.6 (`.mm`) | Portado a `anda_ar_linux.cpp` |
| Log nativo con marcas de tiempo y log del SDK (`--log-file`) | macOS v0.3.6 | Portado |
| Render GLES2 (Adreno 702 / freedreno), runtime directo sin ROS 2, monitor de rendimiento | port UNO Q v0.1.0 | Conservado |
| Metrónomo / audio | macOS v0.3.4+ | **Desactivado** (flags aceptados e ignorados) |
| Cámara RGB frontal | v0.3.x | **Desactivada** en `--eco` (`rgb_rx_hz = 0`) |

Invariante de seguridad (igual que macOS): sin tracking o sin suelo confirmado las gafas muestran negro. Verificado con una prueba automática (`test_sin_tracking_no_hay_lineas_invariante_de_seguridad`).

## 2. Ejecutar (en el UNO Q)

```bash
cd ~/ANDA-UNOQ                                   # clon de platform/hardware
scripts/anda-unoq build                          # compila anda_ar_linux con el SDK de VITURE
scripts/anda-unoq test                           # suite completa pytest
scripts/anda-unoq verify                         # equivalencia sintetica con macOS v0.3.6
scripts/anda-unoq run --estatura 1.70            # ECO directo (sin RGB, sin visor)
scripts/anda-unoq record --estatura 1.70         # igual, grabando sesion ligera (JSONL) en ~/anda-recordings
scripts/anda-unoq stop
```

Opciones útiles: `--estimator nuevo|original`, `--salud on|off`, `--hybrid|--stable|--locked`, `--no-proximity`, `--always-show`, `--pin-cpus`, `--log-file RUTA`, `--duration S`. Cambios en vivo desde otra terminal: `scripts/anda-unoq set mode stable`, `set recenter`, `set reset-vio`, etc. (ver `--help`).

Sesión ligera (`record`): `poses.jsonl`, `states.jsonl`, `events.jsonl`, `meta.json` y `native.log` (con los eventos de recuperación y divergencia). No se graba vídeo. Se analiza luego en el Mac:

```bash
rsync -a arduino@<IP>:anda-recordings/session_XXXX/ ~/ANDA/ANDA-UNOQ-Recordings/session_XXXX/
```

## 3. Actualizar desde GitHub

Primera vez (la placa necesita 200 MB libres):

```bash
git clone --branch platform/hardware https://github.com/Miguellunab/ANDA-ROS-AR.git ~/ANDA-UNOQ
cd ~/ANDA-UNOQ && ./scripts/setup_uno_q.sh && scripts/anda-unoq build
```

Después: `cd ~/ANDA-UNOQ && scripts/anda-unoq update` (avance rápido de `platform/hardware`, recompila y muestra la versión). Si hay cambios locales sin confirmar, se niega a actualizar. `scripts/anda-unoq version` muestra rama, commit y perfil.

> El árbol antiguo `~/ANDA-ROS-AR` (rama `research/uno-q-portability`) contiene trabajo sin confirmar de Antigravity; su copia está en `Backups/unoq-wip-20261210/`. No se toca.

## 4. Verificación sin gafas

* `scripts/anda-unoq test`: toda la suite (v0.3.0 a v0.3.6 + portabilidad). En el Mac: **101 pasan** (95 de la fusión + 6 de UNO Q).
* `scripts/anda-unoq verify`: ejecuta `verify_unoq_v036`, una secuencia determinista de 841 pasos (marcha, pérdida con pose congelada, relock en marco nuevo, recuperación) y la compara con la huella generada en macOS (`config/uno_q/v036_mac_baseline.json`): estados, eventos y geometría deben coincidir dentro de tolerancia.
* Prueba nativa sintética (`--mock --headless`) dentro de `test_uno_q_v036.py`: compila el puente sin SDK ni SDL y comprueba paquetes UDP y log.

## 5. Qué falta verificar (hardware)

1. Compilación con el SDK de VITURE en la placa y arranque con gafas (`build`, `run`).
2. Guardia de divergencia y recuperación L1/L2 con gafas reales (provocar pérdida tapando las cámaras; revisar `native.log`).
3. Coste de CPU de v0.3.6 en el UNO Q (la auditoría de v0.3.3 estimó ≈ 260 % de 400 % en ECO; ver [UNOQ_PERFORMANCE_AUDIT.md](UNOQ_PERFORMANCE_AUDIT.md)).
4. Comparar con macOS el rumbo y la altura de líneas caminando.

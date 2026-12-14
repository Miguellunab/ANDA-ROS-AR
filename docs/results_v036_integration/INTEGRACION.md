# Resultados de integración V0.3.6 (2026-12-10)

* Base: `development/v0.3.5-preview` @ `991dbd7` (AGY) + `research/robust-walking-heading` @ `05cd43c` (Claude).
* Merge `--no-ff` sin conflictos (`3878849`); el código nativo `.mm` no cambió.
* Suite vía `anda-v036 test`: **81 pasan, 1 falla** (`test_live_mp4_audio_mux_sync_and_bpm_change_performance`). Esa prueba falla igual en la base v0.3.5 sin mis cambios (`anda-v035 test`: 63 pasan, 1 falla) y **pasa aislada** (`-k live_mp4_audio_mux`): es sensible a la carga/orden dentro de la suite, no a la integración.
* Un test de v0.3.5 (`test_v035_integrated_tracking_loss_recovery_and_estimator_toggle`) se adaptó: tras un relock de Carina las líneas vuelven tras ~1.2 s de pose limpia (histéresis de la guarda de salud) en vez de inmediatamente.
* Nuevas pruebas: `test_v036_integration.py` (perfil, lanzador, secuencia de recuperación nativa con latidos `status=1` + relock `gen+1`, convivencia estimador/guarda) y `test_tracker_health.py`.
* Laboratorios re-ejecutados sobre V0.3.6: ver `results.md` (falsas alarmas 0 en sesiones limpias, inyección de fallos y rumbo tras reinicio de marco).
* No verificado: compilación nativa (`anda-v036 build`) y ejecución con gafas; requieren la prueba física.

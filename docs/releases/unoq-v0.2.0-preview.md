# ANDA UNO Q v0.2.0-preview · nunca publicada

> Sin tag ni release. Su contenido está en [unoq-v0.3.0-preview](unoq-v0.3.0-preview.md).

**Plataforma:** Arduino UNO Q (Linux ARM64) · **Rama:** `platform/hardware` · **Base:** macOS `macos-v0.3.6-rc.1` · **Guía:** [ANDA_UNOQ_V036_GUIDE.md](../ANDA_UNOQ_V036_GUIDE.md)

Lleva a la placa el comportamiento de v0.3.6-rc.1: rumbo robusto, salud del tracker, recuperación Carina L1/L2 con guardia de divergencia y alturas por estatura. Audio y RGB desactivados.

## Estado de validación
* **Automática (Mac):** `scripts/anda-unoq test` → 101 pasan; `verify` equivalente a la huella de macOS.
* **No verificado en esta nota:** compilación con SDK en el UNO Q, ejecución con gafas, rendimiento de v0.3.6 en la placa. Se registrarán aquí tras la primera caminata.
* Referencia de rendimiento previa (v0.3.3): [UNOQ_PERFORMANCE_AUDIT.md](../UNOQ_PERFORMANCE_AUDIT.md).

## Ejecutar
```bash
git clone --branch platform/hardware https://github.com/Miguellunab/ANDA-ROS-AR.git ~/ANDA-UNOQ
cd ~/ANDA-UNOQ && ./scripts/setup_uno_q.sh && scripts/anda-unoq build && scripts/anda-unoq test
scripts/anda-unoq record --estatura 1.70
```

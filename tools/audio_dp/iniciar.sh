#!/bin/bash
# Entrada interactiva. Solo solicita sudo si el servicio de arranque falló.
set -euo pipefail
cd "$(dirname "$0")"
if ! grep -q ArduinoImolaHPH /proc/asound/cards; then
    if systemctl --user is-active --quiet anda-lab || pgrep -x 'anda_ar_linux|anda_viture_hw|anda_engine|modetest|aplay'; then
        echo "Placa ocupada" >&2
        exit 1
    fi
    if systemctl is-failed --quiet unoq-adsp-audio.service; then
        echo "Falta la salida del DSP. Reintentando el servicio de audio."
        sudo systemctl restart unoq-adsp-audio.service
    else
        echo "Espera a que termine el arranque y comprueba unoq-adsp-audio.service" >&2
        exit 1
    fi
fi
grep -q ArduinoImolaHPH /proc/asound/cards || exit 1
grep -aq VITURE /sys/class/drm/card0-DP-1/edid || { echo "Conecta las VITURE"; exit 1; }
exec ./lite.sh "${1:-300}" "${2:-100}"

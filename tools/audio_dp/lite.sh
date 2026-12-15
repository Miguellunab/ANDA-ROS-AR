#!/bin/bash
# Prueba en primer plano, sin subida ni grabación de cámara.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
LAB="$HOME/ANDA-LAB"
APP="$LAB/app"
source "$LAB/lab.env"
export XDG_RUNTIME_DIR=${XDG_RUNTIME_DIR:-/run/user/$(id -u)}
export PYTHONPATH="$APP/src/anda_ar_v03:$APP/src/anda_ar_v02:$APP/src/anda_ar_lines:$APP/src/anda_ar_perception"
export PYTHONDONTWRITEBYTECODE=1
if systemctl --user is-active --quiet anda-lab || pgrep -x 'anda_ar_linux|anda_viture_hw|anda_engine|modetest|aplay'; then
    echo "Placa ocupada" >&2
    exit 1
fi
seconds=${1:-60}
[[ $seconds =~ ^[1-9][0-9]{0,3}$ ]] && ((seconds <= 3600)) || exit 2
bpm=${2:-100}
run=$(mktemp -d /tmp/anda-lite-audio.XXXXXX)
echo "$run"
export ANDA_AUDIO_HOME="$here"
"$PYTHON_BIN" -m anda_ar_v03.lab_run --no-record --run-dir "$run" \
    --native "$here/native.sh" --tap "$LAB/bin/anda_tap" --engine "$ENGINE" \
    --config "$CONFIG" --eye-height "$OJOS" >"$run/lab.log" 2>&1 &
lab=$!
cleanup() {
    if [[ -n ${sound:-} ]]; then kill -TERM "$sound" 2>/dev/null || true; fi
    kill -INT "$lab" 2>/dev/null || true
    wait "$lab" || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM HUP
# Esperar a que SDL tome DRM master antes de consultar con modetest.
sleep 7
for i in {1..25}; do
    kill -0 "$lab" || { tail "$run"/{lab.log,app.out}; exit 1; }
    if modetest -M msm -p | grep -F '1920 2008 2052 2200 1080 1084 1089 1125 148500'; then
        break
    fi
    sleep 1
done
modetest -M msm -p | grep -F '1920 2008 2052 2200 1080 1084 1089 1125 148500' || exit 1
python3 "$here/anda_audio.py" metro --bpm "$bpm" --seconds "$seconds" >"$run/pcm.log" &
sound=$!
while kill -0 "$sound" 2>/dev/null; do
    kill -0 "$lab" || exit 1
    sleep 1
done
wait "$sound"
sound=
tail -1 "$run/pcm.log"

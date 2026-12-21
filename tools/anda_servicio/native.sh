#!/bin/bash
# App de las gafas con el modo de vídeo que permite audio y el volumen al máximo, en una sola apertura de las gafas.
set -eu
export ANDA_DP_PREVIOUS_PRELOAD="${LD_PRELOAD:-}"
export LD_PRELOAD="$HOME/anda-servicio/cta.so${LD_PRELOAD:+:$LD_PRELOAD}"
exec "$HOME/ANDA-LAB/bin/anda_ar_linux" "$@" --volume 8

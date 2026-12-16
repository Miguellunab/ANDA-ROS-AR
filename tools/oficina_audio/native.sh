#!/bin/bash
# Lanza la app nativa de ANDA LAB con el modo de vídeo C (1080p60 a medida) que permite audio por DP.
set -eu
export ANDA_DP_PREVIOUS_PRELOAD="${LD_PRELOAD:-}"
export LD_PRELOAD="$HOME/anda-oficina-audio/cta.so${LD_PRELOAD:+:$LD_PRELOAD}"
exec "$HOME/ANDA-LAB/bin/anda_ar_linux" "$@"

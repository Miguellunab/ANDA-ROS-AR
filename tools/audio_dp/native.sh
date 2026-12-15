#!/bin/bash
set -eu
export ANDA_DP_PREVIOUS_PRELOAD="${LD_PRELOAD:-}"
export LD_PRELOAD="${ANDA_AUDIO_HOME:?}/cta.so${LD_PRELOAD:+:$LD_PRELOAD}"
exec "$HOME/ANDA-LAB/bin/anda_ar_linux" "$@"

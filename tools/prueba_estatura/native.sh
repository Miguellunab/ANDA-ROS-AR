#!/bin/bash
# App nativa con el marco del área proyectable. native-mudo.sh es esta misma sin el modo de vídeo con audio.
set -eu
aqui="$HOME/anda-estatura"
case "$(basename "$0")" in
  native-mudo.sh) ;;
  *) export ANDA_DP_PREVIOUS_PRELOAD="${LD_PRELOAD:-}"
     export LD_PRELOAD="$HOME/anda-oficina-audio/cta.so${LD_PRELOAD:+:$LD_PRELOAD}" ;;
esac
exec "$aqui/bin/anda_ar_linux" "$@" --frame

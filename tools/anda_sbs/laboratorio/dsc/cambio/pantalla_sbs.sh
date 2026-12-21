#!/bin/bash
# La app de ANDA instalada, sin cambios, entregando sus polígonos en lugar de abrir la pantalla.
export LD_PRELOAD="$(dirname "$(readlink -f "$0")")/libpantalla.so"
exec "$HOME/ANDA-LAB/bin/anda_ar_linux" "$@" --volume 8

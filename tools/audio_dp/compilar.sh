#!/bin/bash
# Ejecutar en UNO Q, dentro de una carpeta de usuario independiente.
set -euo pipefail
cd "$(dirname "$0")"
[ "$(uname -m)" = aarch64 ]
[ -r /usr/include/drm/drm.h ]
tmp=$(mktemp ./cta.XXXXXX)
trap 'rm -f "$tmp"' EXIT
gcc -O2 -Wall -Wextra -Werror -shared -fPIC cta.c -o "$tmp" -ldl -Wl,--no-as-needed -l:libdrm.so.2
mv "$tmp" cta.so
python3 -B -m unittest test_audio

#!/bin/bash
set -eu
cd "$(dirname "$0")"
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
python3 -B locuciones.py "$tmp"
ssh anda-unoq 'set -e; test -d anda-calibrador/base; mkdir -p anda-voz/audio; cd anda-voz; cp -r ../anda-calibrador/{base,libdscr.so} .'
scp -q ../../calibrar.py anda-unoq:anda-voz/base/
scp -q ../calibrador.py ../../laboratorio/dsc/cambio/cambio.py carina.cpp diagnostico.py asistente.py test_voz.py ../test_calibrador.py lectura.py probar anda-unoq:anda-voz/
scp -q "$tmp"/*.pcm anda-unoq:anda-voz/audio/
ssh anda-unoq 'set -e; cd anda-voz; s=~/VITURE_XR_Glasses_SDK_for_Linux_arm64
g++ -O2 -std=c++17 carina.cpp -I$s/include -L$s/aarch64 -Wl,-rpath,$s/aarch64 -lglasses -o carina_vivo
chmod +x probar; ./probar --help'

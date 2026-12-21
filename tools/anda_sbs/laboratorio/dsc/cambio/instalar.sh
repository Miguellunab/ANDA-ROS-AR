#!/bin/bash
# En la placa, dentro de ~/anda-menu-prueba. Usa una copia de los módulos ya validados (base/).
set -eu
cd "$(dirname "$0")"
gcc -O3 -mcpu=cortex-a53 -shared -fPIC rapido/dscr.c rapido/imagen.c presentador.c -I. -o libdscr.so.nueva -lpthread -lm -l:libdrm.so.2
mv libdscr.so.nueva libdscr.so
gcc -O2 -Wall -shared -fPIC -fno-builtin pantalla_falsa.c -o libpantalla.so
SDK=$(ls -d ~/VITURE_XR_Glasses_SDK_for_Linux_arm64)
INC="$SDK/include"
L="$SDK/aarch64"
g++ -O2 -std=c++17 carina_vivo.cpp -I"$INC" -L"$L" -Wl,-rpath,"$L" -lglasses -o carina_vivo

#!/bin/bash
# Desde el Mac: ./instalar.sh  → ~/anda-calibrador en la placa. No toca ANDA ni el vídeo.
set -eu
cd "$(dirname "$0")"
D=../laboratorio/dsc
ssh anda-unoq 'mkdir -p ~/anda-calibrador/base'
scp -q calibrador.py calibrar cuadro.c $D/cambio/{cambio.py,carina_vivo.cpp,instalar.sh} $D/rapido/{dscr.c,dscr.h,imagen.c} anda-unoq:anda-calibrador/
ssh anda-unoq 'set -e; cd ~/anda-calibrador; mkdir -p rapido; mv dscr.c dscr.h imagen.c rapido/; chmod +x calibrar
cp -r ~/anda-dsc-native/run.claude/{banco,medir,puente,sink,prueba,recuperar,limite,kms}.py ~/anda-dsc-native/run.claude/{modo,nativo} base/
bash instalar.sh; rm instalar.sh
gcc -O3 -mcpu=cortex-a53 -shared -fPIC -Irapido rapido/dscr.c rapido/imagen.c cuadro.c -o libdscr.so -lpthread'
scp -q ../calibrar.py anda-unoq:anda-calibrador/base/

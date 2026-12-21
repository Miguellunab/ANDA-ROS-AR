#!/bin/bash
# Desde el Mac. No reemplaza instalaciones existentes.
set -euo pipefail
cd "$(dirname "$0")"
case "${1:-ram}" in
    ram) dest=$(ssh anda-unoq 'mktemp -d /tmp/anda-dp.XXXXXX') ;;
    guardar) dest=$(ssh anda-unoq 'umask 077; mkdir ~/anda-audio-dp && realpath ~/anda-audio-dp') ;;
    *) exit 2 ;;
esac
[[ "$dest" =~ ^(/tmp/anda-dp\.[A-Za-z0-9]+|/home/arduino/anda-audio-dp)$ ]] || exit 1
echo "$dest"
scp -q anda_audio.py barras.py cta.c compilar.sh iniciar.sh lite.sh native.sh test_audio.py README.md "anda-unoq:$dest/"
ssh anda-unoq "cd '$dest' && bash compilar.sh"

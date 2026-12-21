#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
dest=$(ssh anda-unoq 'umask 077; mkdir ~/anda-audio-dp24 && realpath ~/anda-audio-dp24')
[[ "$dest" == /home/arduino/anda-audio-dp24 ]] || exit 1
scp -q ../audio_dp/{cta.c,compilar.sh,iniciar.sh,lite.sh,native.sh,barras.py} \
    anda_audio.py escuchar.py volumen.py test_audio.py README.md "anda-unoq:$dest/"
ssh anda-unoq "cd '$dest' && bash compilar.sh && du -sh ."

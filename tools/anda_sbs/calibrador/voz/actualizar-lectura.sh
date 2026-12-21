#!/bin/bash
# Actualiza solo la lectura del asistente ya instalado. No abre el SDK ni cambia el vídeo.
set -euo pipefail
cd "$(dirname "$0")"
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
ssh -o ConnectTimeout=5 anda-unoq 'test -d anda-voz/audio'
python3 -B locuciones.py "$tmp"
cp asistente.py lectura.py test_voz.py README.md "$tmp/"
cd "$tmp"
shasum leer_*.pcm *.py README.md > sumas
tar -cf - leer_*.pcm *.py README.md sumas | ssh -o ServerAliveInterval=5 -o ServerAliveCountMax=3 anda-unoq '
set -eu
cd anda-voz
d=$(mktemp -d .lectura.XXXXXX)
tar -xf - -C "$d"
(
    cd "$d"
    sha1sum -c sumas
    ln -s ../base base
    ln -s ../libdscr.so libdscr.so
    cp ../calibrador.py ../cambio.py .
    python3 -B test_voz.py
)
mv "$d"/leer_*.pcm audio/
mv "$d"/{lectura.py,asistente.py,test_voz.py,README.md} .
rm -f "$d"/{sumas,base,libdscr.so,calibrador.py,cambio.py}
rmdir "$d"
python3 -B asistente.py --help >/dev/null
echo "Lectura actualizada para la próxima sesión."'

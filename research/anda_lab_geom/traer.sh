#!/bin/bash
# Copia una sesión de la placa al Mac, compara las sumas de todos los archivos y solo entonces la borra de la placa.
set -euo pipefail
N="$1"; D=/Volumes/HumanDev/ANDA/Results/anda-lab-geometria-20261215/fisicas/sesiones; mkdir -p "$D"
[[ "$N" =~ ^2026-12-[0-9]{2}_[0-9-]+_[A-Za-z0-9_-]+$ ]] || { echo "nombre raro: $N" >&2; exit 1; }
S="ssh -o BatchMode=yes anda-unoq"
$S "cd ~/ANDA-LAB/sesiones && tar cf - '$N'" | tar xf - -C "$D"
$S "cd ~/ANDA-LAB/sesiones && find '$N' -type f -exec sha256sum {} +" | (cd "$D" && shasum -a 256 -c --quiet -) 
[ "$($S "find ~/ANDA-LAB/sesiones/'$N' -type f | wc -l")" -eq "$(find "$D/$N" -type f | wc -l)" ]
$S "rm -r ~/ANDA-LAB/sesiones/'$N'; df -h ~ | tail -1"; echo "copiada y verificada: $D/$N"

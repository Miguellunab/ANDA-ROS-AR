#!/bin/bash
# Banco de regresión: reproduce sensores_1.bin de cada sesión por el motor de la placa con variantes de argumentos.
# uso: banco.sh NOMBRE "ARGS EXTRA" sesion1 sesion2 ...
set -euo pipefail
name="$1"; extra="$2"; shift 2
S=/Volumes/HumanDev/ANDA/Results/anda-lab-20261214/sesiones
O=/Volumes/HumanDev/ANDA/Results/anda-lab-20261214/banco
for s in "$@"; do
  d=$(ls -d $S/*"$s"* | head -1)
  out="$O/${name}__$(basename "$d").jsonl"
  [ -s "$out" ] && continue
  cat "$d/sensores_1.bin" | ssh -o BatchMode=yes anda-unoq "cd ~/ANDA-LAB && source lab.env && export PYTHONPATH=\$PWD/app/src/anda_ar_v03 && \$PYTHON_BIN -m anda_ar_v03.lab_replay stream /dev/stdin | \$ENGINE \$CONFIG backend=1 reloc=1 reloc_v3=1 keep_map=1 mask=1 reloc_rinf=30 sync=1 lite_noise=5 $extra 2>/dev/null" > "$out.tmp"
  mv "$out.tmp" "$out"; echo "$name $(basename "$d") $(wc -l < "$out")"
done

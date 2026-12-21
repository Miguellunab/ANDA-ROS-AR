#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
h=${1:-1080}
case "$h" in 1080) code=50;; 1200) code=66;; *) exit 2;; esac
[[ -x visor && -x modo-mac ]] || bash compilar-mac.sh
before=$(./visor) || { echo "Conecta las VITURE al Mac en modo extendido."; exit 1; }
case "$before" in
"1920 1080") back=49;;
"1920 1200") back=65;;
"3840 $h") back=49;;
*) echo "Resolución inicial inesperada $before"; exit 1;;
esac
esperar() {
  for i in {1..30}; do
    if [[ $(./visor || true) == "$1" ]]; then return 0; fi
    sleep .4
  done
  return 1
}
restaurar() {
  trap '' INT TERM HUP
  ./modo-mac "$back" >mac-2d.log 2>&1 || true
  if (( back >= 65 )); then size="1920 1200"; else size="1920 1080"; fi
  if esperar "$size" && ./visor extend; then
    echo "2D $size"
  else
    echo "Verifica 2D con el botón físico" >&2
    exit 1
  fi
}
ssh -o BatchMode=yes anda-unoq 'test -x anda-sbs/calibrar.py'
trap restaurar EXIT
trap 'exit 130' INT TERM HUP
if [[ "$before" != "3840 $h" ]]; then
  ./modo-mac "$code" >mac-sdk.log 2>&1 || true
  previous=$(awk '/^SDK [0-9]+$/ {print $2}' mac-sdk.log)
  case "$previous" in
    49|51|52|65|67|68) back=$previous;;
  esac
fi
esperar "3840 $h" || { echo "Sin Full SBS en el Mac"; exit 1; }
./visor extend
sleep 1
echo "VITURE 3840 × $h. Consola SSH del UNO Q"
ssh -T -o ServerAliveInterval=5 -o ServerAliveCountMax=3 anda-unoq "cd anda-sbs && ./calibrar.py mac $h" | ./visor "$h"

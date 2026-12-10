#!/usr/bin/env bash
# Auditoria de rendimiento de ANDA en el UNO Q (solo mide; no modifica el repo).
# Ejecutar EN la placa:  tools/unoq-audit/run_audit.sh [escenario ...]
# Escenarios: idle eco eco_pin dev mock   (por defecto: idle eco dev)
# Requiere gafas conectadas (salvo 'mock'). Salida: ~/anda-audit/run_<hora>/
set -u
REPO="${ANDA_REPO:-$HOME/ANDA-ROS-AR}"; L="$REPO/scripts/anda-unoq"
HERE="$(cd "$(dirname "$0")" && pwd)"
OUT="$HOME/anda-audit/run_$(date +%H%M%S)"; mkdir -p "$OUT"; echo "$OUT" > "$HOME/anda-audit/last_run"
scen() { # nombre duracion flags...
  n=$1; d=$2; shift 2
  echo "[$(date +%T)] $n" >> "$OUT/progress"
  "$L" stop >/dev/null 2>&1; sleep 3
  ( "$L" run "$@" --duration $((d+12)) > "$OUT/$n.run.log" 2>&1 ) &
  sleep 10
  python3 "$HERE/sampler.py" "$d" "$OUT/$n.jsonl" &
  "$L" perf --duration "$d" --out "$OUT/$n.perf.json" > "$OUT/$n.perf.log" 2>&1
  wait; "$L" stop >/dev/null 2>&1; sleep 4
}
[ $# -eq 0 ] && set -- idle eco dev
for s in "$@"; do
  case $s in
    idle)    "$L" stop >/dev/null 2>&1; python3 "$HERE/sampler.py" 30 "$OUT/idle.jsonl" ;;
    eco)     scen eco_direct 60 --eco --direct ;;
    eco_pin) scen eco_direct_pin 45 --eco --direct --pin-cpus ;;
    dev)     scen dev_direct 40 --dev --direct ;;
    mock)    scen eco_mock_headless 35 --eco --direct --mock --headless ;;
  esac
done
echo DONE >> "$OUT/progress"; echo "Resultados: $OUT   (analizar: python3 $HERE/analyze.py $OUT/*.jsonl)"

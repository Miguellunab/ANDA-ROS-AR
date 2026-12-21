#!/bin/sh
# ANDA VIO en vivo con las VITURE: puente RAW -> motor. Salida JSON por líneas (pose a ritmo de IMU).
#   ./run_live.sh CONFIG_DIR /ruta/libglasses.so 0xPID [clave=valor ...] > poses.jsonl
# Variables: PROFILE=lite (por defecto) | openvins ; DOF=0|1 (modo Carina, ver carina_check.sh) ;
#            RECORD=archivo.stream (guarda también el RAW, ~12 MB/s) ; CORES=2,3 (núcleos del motor).
set -eu
CFG=$1 SDK=$2 PID=$3
shift 3
d=$(dirname "$(readlink -f "$0")")
map="reloc=1 reloc_v3=1 keep_map=1 mask=1 reloc_rinf=30"
case ${PROFILE:-lite} in
  lite) flags="backend=1 $map" ;;
  openvins) flags="$map" ;;
  *) echo "PROFILE desconocido" >&2; exit 2 ;;
esac
pin=""
[ -n "${CORES:-2,3}" ] && pin="taskset -c ${CORES:-2,3}"
if [ -n "${RECORD:-}" ]; then
  "$d/bin/anda_viture" --sdk "$SDK" --pid "$PID" --dof "${DOF:-1}" | tee "$RECORD" | $pin "$d/anda_engine" "$CFG/estimator_config.yaml" $flags "$@"
else
  "$d/bin/anda_viture" --sdk "$SDK" --pid "$PID" --dof "${DOF:-1}" | $pin "$d/anda_engine" "$CFG/estimator_config.yaml" $flags "$@"
fi

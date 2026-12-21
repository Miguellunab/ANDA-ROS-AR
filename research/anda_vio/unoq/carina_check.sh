#!/bin/sh
# ¿Se puede apagar el VIO interno de Carina (hilo MsckfVio) sin perder IMU ni estéreo RAW?
#   ./carina_check.sh /ruta/libglasses.so 0xPID [SEGUNDOS=20]
# Prueba los modos de set_dof_type_carina (1 = 6DoF, 0 = 3DoF) con el puente RAW, sin pedir poses.
# Para cada modo: graba el flujo, mide CPU por hilo del proceso y comprueba ritmos con anda_calib info.
# Cerrar ANDA y cualquier otro proceso que use las gafas antes (el SDK admite un solo dueño).
set -u
SDK=$1 PID=$2 S=${3:-20}
d=$(dirname "$(readlink -f "$0")")
out=${OUT:-$HOME/carina-check-$(date +%Y%m%d-%H%M%S)}
mkdir -p "$out"
for dof in 1 0; do
  echo "== dof=$dof (1 = 6DoF, 0 = 3DoF)"
  "$d/bin/anda_viture" --sdk "$SDK" --pid "$PID" --dof $dof --seconds "$S" >"$out/dof$dof.stream" 2>"$out/dof$dof.log" &
  b=$!
  sleep 4
  python3 "$d/mide_cpu.py" $b --seconds $((S - 8)) >"$out/dof$dof.cpu.json" 2>&1
  wait $b
  echo "   puente: $(tail -1 "$out/dof$dof.log")"
  "$d/anda_calib" info "$out/dof$dof.stream" >"$out/dof$dof.info.json" 2>&1
  python3 - "$out" $dof <<'PY'
import json, sys
out, dof = sys.argv[1], sys.argv[2]
try:
    cpu = json.load(open(f"{out}/dof{dof}.cpu.json"))
    info = json.load(open(f"{out}/dof{dof}.info.json"))
except Exception as e:
    print("   sin datos:", e); sys.exit()
msckf = sum(v for k, v in cpu["threads"].items() if k.startswith("MsckfVio"))
print(f"   IMU {info['imu_hz']} Hz, estéreo {info['frame_hz']} Hz ({info['frames']} pares), MsckfVio {msckf:.1f} %, proceso {cpu['cpu_pct_total']} %")
print("   hilos:", ", ".join(f"{k} {v}" for k, v in list(cpu["threads"].items())[:6]))
PY
done
cat <<EOF2
Resultados en $out. Lectura:
  A) dof=0 con estéreo ~20 Hz, IMU presente y MsckfVio ~0 %  -> usar dof=0 + ANDA VIO Lite (caso ideal).
  B) dof=0 sin estéreo (0 pares)                               -> el estéreo RAW exige 6DoF: Carina sigue activa (ver alternativas en la guía).
  C) MsckfVio alto en ambos modos                              -> el VIO interno no se apaga desde la API pública (ver alternativas).
EOF2

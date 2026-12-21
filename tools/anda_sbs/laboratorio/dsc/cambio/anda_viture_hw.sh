#!/bin/bash
# En la placa: lo que lanza `anda-presentar` desde el Mac.  2d [CM] | menu [PERFIL] | todo [PERFIL] [CM] | voz [PERFIL] | calibrar [PERFIL] | perfiles
# El nombre del archivo importa: mientras este proceso vive, el servicio de la app ve las gafas ocupadas y no abre otra sesión encima.
set -uo pipefail
AQUI="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"; PERFILES=~/anda-perfiles
trap : HUP INT TERM      # si se cierra la ventana, esperar a que el programa devuelva las gafas a 2D
estado() { python3 ~/anda-servicio/orden.py estado 2>/dev/null | tail -1; }
libre() { case "$(estado)" in *INICIANDO*|*ANCLANDO*|*CAMINANDO*|*GUARDANDO*) echo "Hay una sesión de la app en marcha: detenla primero."; exit 1 ;; esac; }
nombre() { [ -z "$1" ] || [[ "$1" =~ ^[A-Za-z0-9_-]{1,40}$ ]] || { echo "El nombre solo puede llevar letras sin tilde, números y guiones."; exit 1; }; }
que="${1:-}"; [ $# -eq 0 ] || shift
case "$que" in
  preparar2d)            # gafas en 2D a 60 Hz; si ya están, no toca nada
    libre; cd "$AQUI/base" || exit 1
    python3 -B - <<'P'
import fcntl, sys
from pathlib import Path
candados = []
for d in ('anda-menu-prueba', 'anda-calibrador', 'anda-voz'):
    f = Path.home()/d/'.lock'
    if f.parent.exists():
        candados.append(f.open('w'))
        try: fcntl.flock(candados[-1], fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError: sys.exit('Las gafas están en uso: cierra el menú 3D o el calibrador con q.')
import kms
if not kms.connected(): sys.exit('No detecto las gafas. Revisa el cable.')
from recuperar import verificado
if not verificado():
    print('Devolviendo las gafas a 2D, hasta medio minuto...', flush=True)
    from medir import volver
    try: volver()
    except RuntimeError as e: sys.exit(str(e))
P
    ;;
  menu) libre; nombre "${1:-}"; python3 -B "$AQUI/programa.py" --solo-menu "$@" ;;
  todo) libre; nombre "${1:-}"; python3 -B "$AQUI/programa.py" "$@" ;;
  calibrar) libre; nombre "${1:-}"; if [ -n "${1:-}" ] && [ ! -f "$PERFILES/$1.json" ]; then echo "Perfil nuevo: al guardar con g, escribe «$1»."; shift; fi; ~/anda-calibrador/calibrar "$@" ;;
  voz)
    libre; n="${1:-}"; nombre "$n"; marca="$(mktemp)"; base=()
    if [ -n "$n" ] && [ -f "$PERFILES/$n.json" ]; then base=("$n"); echo "Empieza desde el perfil de $n."; else echo "Empieza desde cero."; fi
    ~/anda-voz/probar "${base[@]}"; rc=$?
    nuevo="$(find "$PERFILES" -maxdepth 1 -name 'voz_*.json' -newer "$marca" | sort | tail -1)"; rm -f "$marca"
    if [ -n "$nuevo" ] && [ -n "$n" ]; then python3 -B "$AQUI/poner_perfil.py" "$nuevo" "$n"; fi
    exit $rc ;;
  perfiles) for f in "$PERFILES"/*.json; do [ -f "$f" ] && basename "$f" .json; done; echo "Último usado: $(cat "$PERFILES/activo" 2>/dev/null)" ;;
  *) sed -n 2p "$0"; exit 2 ;;
esac

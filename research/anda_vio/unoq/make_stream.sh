#!/bin/sh
# Flujo grabado (stream.h) + configuración del perfil unoq a partir de una secuencia TUM-VI:
#   unoq/make_stream.sh DATASET SEGUNDOS SALIDA     -> SALIDA/{stream.bin,config/}
# ~10 MB por segundo. Se reproduce en la placa con unoq_bench.py (sin decodificar PNG).
set -eu
here=$(cd "$(dirname "$0")/.." && pwd)
mkdir -p "$3"
img=localhost/anda-vio:unoq
podman image exists $img || podman build -q -f "$here/unoq/Containerfile.x86" -t $img "$here"
if [ ! -d "$3/config" ]; then
  ANDA_VIO_IMAGE=$img PYTHONPATH="$here" "${PYTHON:-python3}" -c 'import sys,run,pathlib; run.prepare_config("tumvi", run.UNOQ, pathlib.Path(sys.argv[1]).resolve())' "$3/config"
fi
podman run --rm --network none --security-opt label=disable --userns keep-id --log-driver none \
  -v "$(cd "$1" && pwd):/dataset:ro" $img /opt/build/anda_sim /dataset speed=1000 duration="$2" >"$3/stream.bin" </dev/null
ls -l "$3/stream.bin"

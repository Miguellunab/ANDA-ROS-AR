#!/bin/bash
# Compilación ARM64 reproducible del motor para el UNO Q. En el anfitrión (Podman):
#   unoq/build.sh [DATASET_TUM_VI]
# Con dataset: PGO (compilación instrumentada, 40 s de recorrido bajo qemu, recompilación). Sin él: sin PGO.
# Salida: $ANDA_UNOQ_OUT/anda-vio-unoq.tar.gz (por defecto Cache/vio/unoq). Las cifras de qemu no miden rendimiento.
set -euo pipefail
here=$(cd "$(dirname "$0")/.." && pwd)
out=${ANDA_UNOQ_OUT:-"$HOME/Documentos/ANDA ROS AR/Cache/vio/unoq"}
mkdir -p "$out/work" "$out/train"
podman build -q -f "$here/unoq/Containerfile.arm64" -t localhost/anda-vio:arm64-toolchain "$here/unoq"
rev=$(git -C "$here" describe --always --dirty 2>/dev/null || echo '?')
run() { podman run --rm --network none --security-opt label=disable --userns keep-id --log-driver none \
  -e JOBS="${JOBS:-4}" -e SOURCE_REV="$rev" -e PGO="$pgo" -v "$here:/anda:ro" -v "$out/work:/work" -v "$out/train:/train:ro" \
  localhost/anda-vio:arm64-toolchain bash /anda/unoq/cross_build.sh "$@"; }
if [ $# -ge 1 ]; then
  pgo=si
  [ -s "$out/train/stream.bin" ] || PYTHON="${PYTHON:-python3}" "$here/unoq/make_stream.sh" "$1" 40 "$out/train"
  run deps gen train use pack
else
  pgo=no
  run deps plain pack
fi

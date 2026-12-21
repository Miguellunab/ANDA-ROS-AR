#!/bin/bash
# Sólo compilación en Linux ARM64. Sin instalación, carga ni acceso a DRM.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
src=$(realpath "${1:?Directorio que contiene drivers/gpu/drm}")
release=7.2.11-arduino1+
[[ $(uname -m) == aarch64 && $(uname -r) == "$release" ]] || exit 1
build=$(mktemp -d /tmp/anda-msm.XXXXXXXX)
echo "Directorio de compilación $build"
mkdir -p "$build/drivers/gpu/drm" "$build/include/trace"
cp -R "$src/drivers/gpu/drm/"{msm,drm_crtc_internal.h} "$build/drivers/gpu/drm/"
msm="$build/drivers/gpu/drm/msm"
python3 "$here/parche.py" "$msm"
make -C "${KDIR:-/lib/modules/$release/build}" M="$msm" KCFLAGS="-g0 -I$build/include/trace" -j2 modules
bash "$here/test_host.sh" "$msm"
modinfo -F vermagic "$msm/msm.ko"
sha256sum "$msm/msm.ko"

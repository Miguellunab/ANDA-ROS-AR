#!/bin/bash
# En UNO Q, con las dos carpetas de ensayos ya instaladas y el modelo C en ref/.
set -eu
cd "$(dirname "$0")"
mkdir -p backup
cp ../anda-sbs-lab/{prueba.py,limite.py,recuperar.py,kms.py,calibrar.py,modo} .
stamp=$(date +%Y%m%d-%H%M%S)
mkdir "backup/$stamp"
cp /sys/class/drm/card0-DP-1/edid "backup/$stamp/2d.edid"
modetest -M msm -a -c -p >"backup/$stamp/modetest.txt"
cp "$(/usr/sbin/modinfo -n anx7625)" "backup/$stamp/"
cat /proc/sys/kernel/random/boot_id >"backup/$stamp/boot_id"
make -C ref/source -j2

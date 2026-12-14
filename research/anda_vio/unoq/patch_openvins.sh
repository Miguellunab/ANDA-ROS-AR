#!/bin/sh
# Parches de rendimiento sobre OpenVINS 6948812. No cambian la estimación. Uso: patch_openvins.sh /opt/openvins
set -eu
f="$1/ov_msckf/src/core/VioManager.cpp"
# retriangulate_active_tracks solo alimenta la visualización ROS (dibuja cada cuadro y retriangula todas las pistas):
# ~3 % del motor tirado en cada actualización.
grep -q '^ *retriangulate_active_tracks(message);$' "$f"
sed -i '/^ *retriangulate_active_tracks(message);$/d' "$f"

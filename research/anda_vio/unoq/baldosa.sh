#!/bin/bash
# Experimento solo para esta unidad. No modifica el perfil base.
set -eu
cd "$HOME/ANDA-anclas-lite"
export ANDA_LITE_CFG="$PWD/cfg82"
test -r "$ANDA_LITE_CFG/estimator_config.yaml"
exec ./ancla_lite.sh 40 1.2

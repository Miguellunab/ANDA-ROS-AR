#!/bin/bash
# Diagnóstico de 45 s. Copia privada en RAM, sin alterar el motor o la instalación.
set -euo pipefail
umask 077
cd "$HOME/ANDA-anclas-lite"
V="$HOME/ANDA-UNOQ-vio"
[ "$(df -Pk /tmp | awk 'END {print $4}')" -gt 460000 ] || exit 2
if pgrep -x anda_ar_linux >/dev/null || pgrep -x anda_viture_hw >/dev/null; then exit 1; fi
D=$(mktemp -d /tmp/anda-par.XXXXXX)
echo "$D"
cat > "$D/engine" <<'ENGINE'
#!/bin/bash
set -eo pipefail
tee "$(dirname "$0")/raw.stream" | "$HOME/ANDA-UNOQ-vio/anda-vio-unoq/anda_engine" "$@"
ENGINE
chmod 700 "$D/engine"
bin/anda_ar_linux --duration 45 --cache-dir "$D/cache" --log-file "$D/app.log" \
  --pose-source lite --lite-engine "$D/engine" --lite-config "${ANDA_LITE_CFG:-$V/cfg}/estimator_config.yaml" \
  --lite-log "$D/poses.jsonl" --lite-tuned --lite-batch5 --diag-anchor --eye-height 1.2 > "$D/app.out" 2>&1
tail -1 "$D/poses.jsonl"

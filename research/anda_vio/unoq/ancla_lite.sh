#!/bin/bash
# Solo diagnóstico en suelo plano conocido. La app original, su caché y sus logs se conservan.
set -eu
cd "$HOME/ANDA-anclas-lite"
V="$HOME/ANDA-UNOQ-vio"
D=$(mktemp -d "$PWD/run.XXXXXX")
echo "$D"
bin/anda_ar_linux --duration "${1:-45}" --cache-dir "$D/cache" --log-file "$D/app.log" \
  --pose-source lite --lite-engine "$V/anda-vio-unoq/anda_engine" \
  --lite-config "${ANDA_LITE_CFG:-$V/cfg}/estimator_config.yaml" --lite-log "$D/poses.jsonl" \
  --lite-tuned --lite-batch5 --diag-anchor --eye-height "${2:-1.2}" >"$D/app.out" 2>&1 &
app=$!
sleep 10
engine=$(pgrep -P "$app" -f anda_engine)
meter="$V/anda-vio-unoq/mide_hilos.py"
python3 "$meter" "$app" "$((${1:-45}-15))" >"$D/cpu-app" &
m=$!
python3 "$meter" "$engine" "$((${1:-45}-15))" >"$D/cpu-engine"
wait "$m"
wait "$app"
cat "$D/cpu-app" "$D/cpu-engine"
tail -1 "$D/poses.jsonl"
grep 'Session Summary' "$D/app.out" || true

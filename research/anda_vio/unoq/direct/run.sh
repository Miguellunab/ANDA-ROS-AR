#!/bin/bash
set -eu
for arg in "$@"; do
  if [[ "$arg" == --mock ]]; then
    set -- "$@" --headless
    break
  fi
done
D="$HOME/ANDA-anclas-lite"
export ANDA_UNOQ_RUNTIME="$D/runtime" ANDA_UNOQ_NATIVE_DIR="$D/direct"
if pgrep -x anda_ar_linux >/dev/null || pgrep -f '[a]nda_ar_v03.direct_runtime' >/dev/null; then
  echo 'Ya hay una sesión activa' >&2
  exit 1
fi
test -x "$ANDA_UNOQ_NATIVE_DIR/anda_ar_linux" && test -x "$D/bin/anda_ar_linux" || exit 2
cd "$D"
exec "$HOME/ANDA-UNOQ/scripts/anda-unoq" run --direct --eco --no-replace "$@"

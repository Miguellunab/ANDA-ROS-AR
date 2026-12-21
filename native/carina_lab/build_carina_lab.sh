#!/usr/bin/env bash
# Compila carina_probe (laboratorio Carina UNO Q). Uso: build_carina_lab.sh [--no-sdk] [--out-dir DIR]
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$SCRIPT_DIR/../.." && pwd)"
[[ -f "$REPO_DIR/.anda_unoq.env" ]] && source "$REPO_DIR/.anda_unoq.env"
OUT_DIR="${ANDA_UNOQ_NATIVE_DIR:-$REPO_DIR/.runtime/native}"
NO_SDK=0
while [[ $# -gt 0 ]]; do
  case "$1" in
    --no-sdk) NO_SDK=1; shift ;;
    --out-dir) OUT_DIR="$2"; shift 2 ;;
    *) echo "opcion desconocida: $1" >&2; exit 2 ;;
  esac
done
mkdir -p "$OUT_DIR"
CXX="${CXX:-g++}"; command -v "$CXX" >/dev/null || CXX=clang++
FLAGS=(-std=c++17 -O2 -Wall -Wextra -pthread -I"$SCRIPT_DIR")
LIBS=(-pthread)
if [[ "$NO_SDK" -eq 1 ]]; then
  FLAGS+=(-DANDA_NO_VITURE_SDK=1)
else
  SDK="${VITURE_SDK_DIR:?VITURE_SDK_DIR no definido}"
  LIBDIR="$SDK/aarch64"; [[ -f "$LIBDIR/libglasses.so" ]] || LIBDIR="$(dirname "$(find "$SDK" -maxdepth 4 -name libglasses.so | head -1)")"
  FLAGS+=(-I"$SDK/include")
  # RPATH (no RUNPATH): tambien resuelve las dependencias de libglasses (2.4.3 trae su propia libusb)
  LIBS+=(-L"$LIBDIR" -lglasses -Wl,--disable-new-dtags -Wl,-rpath,"$LIBDIR")
fi
"$CXX" "${FLAGS[@]}" "$SCRIPT_DIR/carina_probe.cpp" "${LIBS[@]}" -o "$OUT_DIR/carina_probe"
echo "Build OK: $OUT_DIR/carina_probe"

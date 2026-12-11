#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$SCRIPT_DIR/../.." && pwd)"
SRC_FILE="$SCRIPT_DIR/src/anda_ar_linux.cpp"

if [[ -f "$REPO_DIR/.anda_unoq.env" ]]; then
  # shellcheck disable=SC1091
  source "$REPO_DIR/.anda_unoq.env"
fi

OUT_DIR="${ANDA_UNOQ_NATIVE_DIR:-$REPO_DIR/.runtime/native}"
NO_SDK=0
NO_SDL=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --no-sdk) NO_SDK=1; shift ;;
    --no-sdl) NO_SDL=1; shift ;;
    --out-dir) OUT_DIR="${2:?--out-dir requires path}"; shift 2 ;;
    *) echo "Unknown option: $1" >&2; exit 2 ;;
  esac
done

mkdir -p "$OUT_DIR"

CXX="${CXX:-g++}"
if ! command -v "$CXX" >/dev/null 2>&1; then
  if command -v clang++ >/dev/null 2>&1; then
    CXX="clang++"
  else
    echo "ERROR: C++ compiler (g++ or clang++) not found." >&2
    exit 1
  fi
fi

BASE_FLAGS=(-std=c++17 -O2 -Wall -Wextra -pthread)
CXXFLAGS=("${BASE_FLAGS[@]}")
LDFLAGS=(-pthread)

if [[ "$NO_SDL" -eq 1 ]]; then
  CXXFLAGS+=(-DANDA_NO_SDL=1)
else
  if command -v pkg-config >/dev/null 2>&1 && pkg-config --exists sdl2; then
    read -r -a SDL_CFLAGS <<< "$(pkg-config --cflags sdl2)"
    read -r -a SDL_LIBS <<< "$(pkg-config --libs sdl2)"
    CXXFLAGS+=("${SDL_CFLAGS[@]}")
    LDFLAGS+=("${SDL_LIBS[@]}")
  else
    LDFLAGS+=(-lSDL2)
  fi
  if command -v pkg-config >/dev/null 2>&1 && pkg-config --exists glesv2; then
    read -r -a GLES_CFLAGS <<< "$(pkg-config --cflags glesv2)"
    read -r -a GLES_LIBS <<< "$(pkg-config --libs glesv2)"
    CXXFLAGS+=("${GLES_CFLAGS[@]}")
    LDFLAGS+=("${GLES_LIBS[@]}")
  else
    LDFLAGS+=(-lGLESv2)
  fi
fi

find_sdk_inc() {
  local base="$1"
  for cand in "$base/include" "$base"; do
    if [[ -f "$cand/viture_glasses_provider.h" ]]; then
      printf '%s\n' "$cand"
      return 0
    fi
  done
  return 1
}

find_sdk_lib() {
  local base="$1"
  for cand in "$base/aarch64" "$base/lib/aarch64" "$base/lib/arm64" "$base/lib" "$base"; do
    if [[ -f "$cand/libglasses.so" ]]; then
      printf '%s\n' "$cand"
      return 0
    fi
  done
  local found
  found="$(find "$base" -maxdepth 4 -name "libglasses.so" 2>/dev/null | head -n 1 || true)"
  if [[ -n "$found" ]]; then
    dirname "$found"
    return 0
  fi
  return 1
}

if [[ "$NO_SDK" -eq 0 ]]; then
  SDK_DIR="${VITURE_SDK_DIR:-}"
  if [[ -z "$SDK_DIR" || ! -d "$SDK_DIR" ]]; then
    echo "ERROR: VITURE_SDK_DIR is not set or does not exist. Run ./scripts/setup_uno_q.sh --viture-sdk <path> or build with --no-sdk." >&2
    exit 1
  fi
  SDK_INC="$(find_sdk_inc "$SDK_DIR" || true)"
  SDK_LIB="$(find_sdk_lib "$SDK_DIR" || true)"
  if [[ -z "$SDK_INC" || -z "$SDK_LIB" ]]; then
    echo "ERROR: Could not locate viture_glasses_provider.h or libglasses.so inside $SDK_DIR" >&2
    exit 1
  fi
  # RPATH also resolves dependencies of libglasses, including 2.4.3's libusb.
  echo "Building anda_carina_owner -> $OUT_DIR/anda_carina_owner ($CXX)..."
  "$CXX" "${BASE_FLAGS[@]}" -I"$SDK_INC" "$SCRIPT_DIR/src/carina_owner.cpp" \
    -L"$SDK_LIB" -lglasses -Wl,--disable-new-dtags -Wl,-rpath,"$SDK_LIB" -o "$OUT_DIR/anda_carina_owner"
else
  rm -f "$OUT_DIR/anda_carina_owner"
fi

echo "Building anda_ar_linux -> $OUT_DIR/anda_ar_linux ($CXX)..."
"$CXX" "${CXXFLAGS[@]}" "$SRC_FILE" "$SCRIPT_DIR/src/carina_process.cpp" "${LDFLAGS[@]}" -o "$OUT_DIR/anda_ar_linux"
echo "Build OK: $OUT_DIR/anda_ar_linux"

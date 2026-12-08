#!/usr/bin/env bash
set -euo pipefail
src="$(cd "$(dirname "$0")" && pwd -P)"
sdk="${VITURE_SDK_DIR:-/Volumes/HumanDev/ANDA ROS 2/VITURE_XR_Glasses_SDK_for_MacOS_arm64}"
runtime="${1:?directorio runtime}"
app="$runtime/ANDA Recorder.app"
if [[ ! -f "$sdk/include/viture_device_carina.h" || ! -f "$sdk/aarch64/libglasses.dylib" ]]; then
  echo "SDK VITURE macOS arm64 no encontrado. Configura VITURE_SDK_DIR." >&2
  exit 1
fi
mkdir -p "$runtime"
export TMPDIR="$runtime"
stage="$(mktemp -d "$runtime/build.XXXXXX")"
trap 'rm -rf "$stage"' EXIT
bundle="$stage/ANDA Recorder.app"
mkdir -p "$bundle/Contents/MacOS"
clang++ -std=c++17 -arch arm64 -O2 -Wall -Wextra -fobjc-arc \
  -I"$sdk/include" "$src/capture.mm" -L"$sdk/aarch64" -lglasses -lsqlite3 \
  -Wl,-rpath,"$sdk/aarch64" -framework Cocoa -framework AVFoundation -framework IOKit \
  -o "$bundle/Contents/MacOS/anda-sensor-recorder"
cp "$src/Info.plist" "$bundle/Contents/Info.plist"
codesign --force --sign - --identifier com.humanbionics.anda.recorder "$bundle"
mkdir -p "$app"
# Keep the installed path stable for macOS camera permissions.
mv -f "$bundle/Contents/Info.plist" "$app/Info.plist.installing"
mkdir -p "$app/Contents/MacOS" "$app/Contents/_CodeSignature"
mv -f "$bundle/Contents/MacOS/anda-sensor-recorder" "$app/Contents/MacOS/"
mv -f "$bundle/Contents/_CodeSignature/CodeResources" "$app/Contents/_CodeSignature/"
mv -f "$app/Info.plist.installing" "$app/Contents/Info.plist"
codesign --verify --strict "$app"

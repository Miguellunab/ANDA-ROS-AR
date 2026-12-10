#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SRC_DIR="$SCRIPT_DIR/src"
OUT_DIR="${ANDA_V030_NATIVE_DIR:-/Volumes/HumanDev/anda_env/v030_native}"
SDK_DIR="${VITURE_SDK_DIR:-/Volumes/HumanDev/ANDA ROS 2/VITURE_XR_Glasses_SDK_for_MacOS_arm64}"

if [[ ! -d "$SDK_DIR/include" || ! -d "$SDK_DIR/aarch64" ]]; then
  echo "ERROR: VITURE SDK not found at $SDK_DIR" >&2
  exit 1
fi

mkdir -p "$OUT_DIR"

echo "Building anda_display_ctrl -> $OUT_DIR..."
clang++ -std=c++17 -O2 -Wall -Wextra \
  "$SRC_DIR/display_ctrl.mm" \
  -framework CoreGraphics -framework CoreFoundation \
  -o "$OUT_DIR/anda_display_ctrl"

echo "Building anda_audio_metronome -> $OUT_DIR..."
clang++ -std=c++17 -O2 -Wall -Wextra \
  "$SRC_DIR/anda_audio_metronome.cpp" \
  -framework CoreAudio -framework AudioToolbox -framework CoreFoundation \
  -o "$OUT_DIR/anda_audio_metronome"

echo "Building anda_ar_v030 -> $OUT_DIR..."
clang++ -std=c++17 -O2 -Wall -Wextra -fobjc-arc \
  -I"$SDK_DIR/include" \
  "$SRC_DIR/anda_ar_v030.mm" \
  -L"$SDK_DIR/aarch64" -lglasses \
  -Wl,-rpath,"$SDK_DIR/aarch64" \
  -framework Cocoa -framework CoreGraphics -framework IOKit -framework CoreFoundation -framework AVFoundation \
  -o "$OUT_DIR/anda_ar_v030"

echo "Packaging and signing AndaAR_v030.app bundle..."
APP_DIR="$OUT_DIR/AndaAR_v030.app"
rm -rf "$APP_DIR"
mkdir -p "$APP_DIR/Contents/MacOS"
COPYFILE_DISABLE=1 cp "$OUT_DIR/anda_ar_v030" "$APP_DIR/Contents/MacOS/AndaAR"
cat > "$APP_DIR/Contents/Info.plist" << 'PLIST'
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
    <key>CFBundleExecutable</key>
    <string>AndaAR</string>
    <key>CFBundleIdentifier</key>
    <string>com.humanbionics.anda-ar</string>
    <key>CFBundleName</key>
    <string>AndaAR_v030</string>
    <key>CFBundleVersion</key>
    <string>0.3.0</string>
    <key>CFBundleShortVersionString</key>
    <string>0.3.0</string>
    <key>CFBundlePackageType</key>
    <string>APPL</string>
    <key>LSMinimumSystemVersion</key>
    <string>14.0</string>
    <key>NSCameraUsageDescription</key>
    <string>ANDA V0.3.0 uses the VITURE front RGB camera for visual perception and gait assistance.</string>
    <key>NSHighResolutionCapable</key>
    <true/>
</dict>
</plist>
PLIST

xattr -cr "$APP_DIR"
codesign --force --sign - --identifier com.humanbionics.anda-ar "$APP_DIR"

echo "Native V0.3.0 build complete:"
ls -lh "$OUT_DIR/anda_display_ctrl" "$OUT_DIR/anda_audio_metronome" "$OUT_DIR/anda_ar_v030"

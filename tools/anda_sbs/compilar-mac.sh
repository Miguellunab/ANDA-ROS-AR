#!/bin/bash
set -eu
cd "$(dirname "$0")"
sdk="${VITURE_SDK_DIR:-/Volumes/HumanDev/ANDA ROS 2/VITURE_XR_Glasses_SDK_for_MacOS_arm64}"
clang++ -O2 -std=c++17 -I"$sdk/include" modo.cpp -L"$sdk/aarch64" -Wl,-rpath,"$sdk/aarch64" -lglasses -o modo-mac
clang++ -O2 -std=c++17 -fobjc-arc visor.mm -framework Cocoa -o visor

#!/bin/bash
set -eu
cd "$(dirname "$0")"
cp ../anda-sbs/{calibrar.py,modo.cpp,kms.py,compilar.sh} .
bash compilar.sh
sdk="$HOME/VITURE_XR_Glasses_SDK_for_Linux_arm64"
g++ -O2 -Wall -std=c++17 -I"$sdk/include" carina.cpp -L"$sdk/aarch64" -Wl,-rpath,"$sdk/aarch64" -lglasses -o carina

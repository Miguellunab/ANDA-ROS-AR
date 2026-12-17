#!/bin/bash
# Compila localmente. No instala paquetes, no modifica el kernel, no carga módulos.
set -eu
cd "$(dirname "$0")"
mkdir -p evdi-test
cd evdi-test
k=$(uname -r)
apt-get download "linux-headers-$k"
dpkg-deb -x linux-headers-"$k"_*.deb unpack
curl --max-time 60 -fsSL https://codeload.github.com/DisplayLink/evdi/tar.gz/refs/tags/v1.15.1 -o evdi.tar.gz
echo 'b120df303d14be09062157aab17a8598746c0caf2e076ff3388b4091186cf2d9  evdi.tar.gz' | sha256sum -c -
tar xzf evdi.tar.gz
make -j2 -C "$PWD/unpack/usr/src/linux-headers-$k" M="$PWD/evdi-1.15.1/module" modules
/usr/sbin/modinfo -F vermagic evdi-1.15.1/module/evdi.ko

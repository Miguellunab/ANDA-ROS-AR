#!/bin/sh
# Prueba del puente con la librería falsa (en la imagen x86): unoq/test/viture.sh
# Contexto research/anda_vio; usa localhost/anda-vio:litedev.
here=$(cd "$(dirname "$0")/../.." && pwd)
podman run --rm --network none --security-opt label=disable --log-driver none -v "$here:/anda:ro" localhost/anda-vio:litedev sh -ec '
  cd /tmp
  g++ -std=c++17 -O2 -shared -fPIC /anda/unoq/test/mock_glasses.cpp -o mock.so -pthread
  g++ -std=c++17 -O2 /anda/unoq/viture_bridge.cpp -o anda_viture -ldl -pthread
  ./anda_viture --sdk ./mock.so --pid 1 --seconds 2 >s.stream
  /opt/build/anda_engine - <s.stream | grep "\"k\":\"end\""
  ./anda_viture --replay s.stream | /opt/build/anda_engine - | grep "\"k\":\"end\""'

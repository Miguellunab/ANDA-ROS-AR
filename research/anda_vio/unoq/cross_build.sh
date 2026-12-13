#!/bin/bash
# Corre DENTRO de la imagen de Containerfile.arm64. /anda = research/anda_vio (ro), /work = caché de compilación.
# Fases: deps (OpenCV mínimo), gen (instrumentada), train (perfil bajo qemu), use (final), pack.
set -euo pipefail
J=${JOBS:-4}
CPU="-mcpu=cortex-a53"
T=-DCMAKE_TOOLCHAIN_FILE=/anda/unoq/toolchain.cmake
OCV=/work/opencv-install
B=/work/build
PROF=/work/pgo

deps() {
  [ -f $OCV/.done ] && return
  cmake -S /src/opencv -B /work/opencv-build -G Ninja $T -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=$OCV \
    -DCMAKE_C_FLAGS="$CPU" -DCMAKE_CXX_FLAGS="$CPU" -DBUILD_SHARED_LIBS=ON \
    -DBUILD_LIST=core,imgproc,imgcodecs,video,calib3d,features2d,flann,highgui -DWITH_ADE=OFF -DOPENCV_DOWNLOAD_PATH=/work/opencv-cache \
    -DBUILD_TESTS=OFF -DBUILD_PERF_TESTS=OFF -DBUILD_EXAMPLES=OFF -DBUILD_opencv_apps=OFF -DOPENCV_GENERATE_PKGCONFIG=OFF \
    -DWITH_GTK=OFF -DWITH_QT=OFF -DWITH_FFMPEG=OFF -DWITH_GSTREAMER=OFF -DWITH_V4L=OFF -DWITH_OPENCL=OFF -DWITH_IPP=OFF \
    -DWITH_TBB=OFF -DWITH_OPENMP=OFF -DWITH_PTHREADS_PF=OFF -DWITH_EIGEN=OFF -DWITH_LAPACK=OFF -DWITH_PROTOBUF=OFF \
    -DWITH_JPEG=OFF -DWITH_TIFF=OFF -DWITH_WEBP=OFF -DWITH_OPENEXR=OFF -DWITH_JASPER=OFF -DWITH_OPENJPEG=OFF \
    -DBUILD_ZLIB=OFF -DBUILD_PNG=OFF -DCV_ENABLE_INTRINSICS=ON >/work/opencv-cmake.log
  cmake --build /work/opencv-build --parallel $J >/dev/null
  cmake --install /work/opencv-build >/dev/null
  touch $OCV/.done
}

build() { # $1 = flags PGO
  local flags="$CPU -fno-plt -fno-semantic-interposition -flto=auto $1"
  rm -rf $B && mkdir -p /work/src && rm -rf /work/src/openvins && cp -a /src/openvins /work/src/openvins
  local cm=/work/src/openvins/ov_msckf/CMakeLists.txt
  sed -i 's/-g3/-g0/g' $cm
  cp /anda/{stream.h,lite_vio.h,relocal.h,engine.cpp,sim.cpp} /work/src/
  for t in engine sim; do
    echo "add_executable(anda_$t /work/src/$t.cpp)" >>$cm
    echo "target_link_libraries(anda_$t ov_msckf_lib)" >>$cm
  done
  CXXFLAGS="$flags" CFLAGS="$flags" LDFLAGS="-flto=auto $1" cmake -S /work/src/openvins/ov_msckf -B $B -G Ninja $T \
    -DCMAKE_BUILD_TYPE=Release -DENABLE_ROS=OFF -DENABLE_ARUCO_TAGS=OFF -DCMAKE_PREFIX_PATH=$OCV >/work/openvins-cmake.log
  cmake --build $B --target anda_engine anda_sim --parallel $J >/work/openvins-build.log || { tail -30 /work/openvins-build.log; exit 1; }
}

run() { # ejecuta un binario ARM64 en qemu con las bibliotecas de la caché
  qemu-aarch64 -E LD_LIBRARY_PATH=$B:$OCV/lib:/usr/lib/aarch64-linux-gnu "$@"
}

train() { # /train/stream.bin + /train/config: recorrido grabado (PGO y prueba bajo emulación). Lite y OpenVINS.
  local map="reloc=1 reloc_v3=1 keep_map=1 mask=1 reloc_rinf=30"
  run $B/anda_engine /train/config/estimator_config.yaml sync=1 backend=1 $map </train/stream.bin >/work/qemu-engine-lite.jsonl
  grep '"k":"end"' /work/qemu-engine-lite.jsonl | cut -c1-300
  run $B/anda_engine /train/config/estimator_config.yaml sync=1 $map </train/stream.bin >/work/qemu-engine.jsonl
  grep '"k":"end"' /work/qemu-engine.jsonl | cut -c1-300
}

pack() {
  local P=/work/anda-vio-unoq
  rm -rf $P && mkdir -p $P/bin $P/lib
  cp $B/anda_engine $B/anda_sim $P/bin/
  aarch64-linux-gnu-g++ -std=c++17 -O3 $CPU /anda/unoq/viture_bridge.cpp -o $P/bin/anda_viture -ldl -pthread
  aarch64-linux-gnu-g++ -std=c++17 -O2 $CPU -I/usr/include/eigen3 -I$OCV/include/opencv4 /anda/unoq/anda_calib.cpp -o $P/bin/anda_calib \
    -L$OCV/lib -lopencv_calib3d -lopencv_video -lopencv_features2d -lopencv_flann -lopencv_imgproc -lopencv_core
  # cierre de dependencias (incluido el cargador): el paquete no depende de las bibliotecas de la placa
  local queue=("$P/bin/anda_engine" "$P/bin/anda_sim" "$P/bin/anda_calib") f n src
  while ((${#queue[@]})); do
    f=${queue[0]}; queue=("${queue[@]:1}")
    for n in $(aarch64-linux-gnu-readelf -d "$f" | sed -n 's/.*(NEEDED).*\[\(.*\)\]/\1/p'); do
      [ -e "$P/lib/$n" ] && continue
      src=$(find $B $OCV/lib /usr/lib/aarch64-linux-gnu /lib/aarch64-linux-gnu -maxdepth 3 -name "$n" -print -quit)
      [ -n "$src" ] || { echo "falta $n" >&2; exit 1; }
      cp -L "$src" "$P/lib/$n"; queue+=("$P/lib/$n")
    done
  done
  cp -L /lib/ld-linux-aarch64.so.1 $P/lib/
  cp /anda/unoq/{unoq_bench.py,mide_cpu.py,rig_to_kalibr.py,loop_check.py,run_live.sh,carina_check.sh,LEEME.md} $P/
  cp -r /anda/unoq/config_viture $P/
  for b in anda_engine anda_sim anda_calib; do
    printf '#!/bin/sh\nd=$(dirname "$(readlink -f "$0")")\nexec "$d/lib/ld-linux-aarch64.so.1" --library-path "$d/lib" "$d/bin/%s" "$@"\n' $b >$P/$b
    chmod +x $P/$b
  done
  { echo "fuente=${SOURCE_REV:-?} pgo=${PGO:-?}"; aarch64-linux-gnu-g++ --version | head -1
    (cd $P && sha256sum bin/* lib/*); dpkg-query -W -f '${Package}:${Architecture}=${Version}\n'; } >$P/MANIFEST.txt
  tar -C /work --sort=name --owner=0 --group=0 --numeric-owner --mtime=@0 -cf - anda-vio-unoq | gzip -n >/work/anda-vio-unoq.tar.gz
  ls -la /work/anda-vio-unoq.tar.gz; file $P/bin/anda_engine | cut -c1-120
}

for step in "$@"; do
  echo "== $step $(date +%T)"
  case $step in
    deps) deps ;;
    gen) rm -rf $PROF; build "-fprofile-generate -fprofile-dir=$PROF -fprofile-update=atomic" ;;
    train) train ;;
    use) build "-fprofile-use -fprofile-dir=$PROF -fprofile-partial-training -Wno-missing-profile" ;;
    plain) build "" ;;
    pack) pack ;;
  esac
done

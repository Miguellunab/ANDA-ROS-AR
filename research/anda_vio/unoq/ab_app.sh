#!/bin/bash
# ab_app.sh carina|lite SEGUNDOS [args de anda_ar_linux...]: lanza la app y mide la CPU de la app y del motor.
mode=$1 S=$2; shift 2
V=${VIO:-$HOME/ANDA-UNOQ-vio}   # native/ (app compilada), anda-vio-unoq/ (paquete) y cfg/ (calibración)
here=$(dirname "$(readlink -f "$0")")
mkdir -p /tmp/anda-vio
extra=()
[ $mode = lite ] && extra=(--pose-source lite --lite-engine $V/anda-vio-unoq/anda_engine --lite-config $V/cfg/estimator_config.yaml --lite-log /tmp/anda-vio/lite.jsonl)
$V/native/anda_ar_linux --duration $S --cache-dir /tmp/anda-vio/cache --log-file /tmp/anda-vio/app_$mode.log "${extra[@]}" "$@" >/tmp/anda-vio/app_$mode.out 2>&1 &
APP=$!
sleep 12
python3 $here/mide_hilos.py $APP $((S-16)) > /tmp/anda-vio/cpu_app_$mode.txt &
T=$!
E=$(pgrep -n -f "anda-vio-unoq/bin/anda_engine")
[ $mode = lite ] && [ -n "$E" ] && python3 $here/mide_hilos.py $E $((S-16)) > /tmp/anda-vio/cpu_engine_$mode.txt
wait $T; wait $APP; echo "rc=$?"
echo "-- app"; cat /tmp/anda-vio/cpu_app_$mode.txt
[ $mode = lite ] && { echo "-- motor"; cat /tmp/anda-vio/cpu_engine_$mode.txt; }
grep -iE "error|ANDA VIO|First Carina|Summary|warn|Divergence|mundo" /tmp/anda-vio/app_$mode.out | cut -c1-260 | tail -14
cat /sys/class/thermal/thermal_zone*/temp | sort -n | tail -1

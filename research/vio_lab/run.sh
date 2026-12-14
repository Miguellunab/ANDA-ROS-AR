#!/usr/bin/env bash
set -euo pipefail

if [[ $# != 4 || ! ${VIO_CPUS:-2} =~ ^[1-9][0-9]*$ ]]; then
    echo "Uso: VIO_CPUS=2 $0 {basalt|openvins} {tumvi|euroc} DATASET DIRECTORIO_NUEVO" >&2
    exit 2
fi

case "$2" in
    tumvi) basalt_profile=tumvi_512; openvins_profile=tum_vi ;;
    euroc) basalt_profile=euroc; openvins_profile=euroc_mav ;;
    *) echo "Perfil desconocido: $2" >&2; exit 2 ;;
esac

threads=${VIO_CPUS:-2}
dataset=$(realpath -e -- "$3")
for sensor in cam0 cam1 imu0; do
    test -s "$dataset/mav0/$sensor/data.csv"
done
case "$1" in
    basalt)
        command=(/opt/basalt/bin/basalt_vio --show-gui 0 --dataset-type euroc --dataset-path /dataset
            --cam-calib "/opt/basalt/data/${basalt_profile}_ds_calib.json"
            --config-path "/opt/basalt/data/${basalt_profile}_config.json"
            --num-threads "$threads" --use-imu 1 --save-trajectory euroc --save-groundtruth 0)
        ;;
    openvins)
        command=(/opt/build/openvins_replay "/opt/openvins/config/$openvins_profile/estimator_config.yaml"
            /dataset /out/trajectory.csv "$threads")
        ;;
    *) echo "Algoritmo desconocido: $1" >&2; exit 2 ;;
esac

image=$(podman image inspect "localhost/anda-$1:fase0" --format '{{.Id}}')
mkdir -- "$4"
output=$(realpath -e -- "$4")
{
    printf 'image=%s\nalgorithm=%s\nprofile=%s\ndataset=%s\ncpus=%s\n' "$image" "$1" "$2" "$dataset" "$threads"
    printf 'command='
    printf ' %q' "${command[@]}"
    printf '\n'
    uname -srmo
    lscpu | awk -F: '/^Model name:/ {print}'
    podman --version
    sha256sum "$dataset"/mav0/{cam0,cam1,imu0}/data.csv
} > "$output/run.txt"

# With Fedora SELinux, avoid relabeling the mounted dataset.
podman run --rm --network none --read-only --cap-drop ALL --security-opt no-new-privileges \
    --security-opt label=disable --userns keep-id --cpus "$threads" \
    -e OPENBLAS_NUM_THREADS=1 -e OMP_NUM_THREADS=1 -e LC_ALL=C \
    -v "$dataset:/dataset:ro" -v "$output:/out:rw" -w /out "$image" \
    /usr/bin/time -f 'wall_s=%e\nuser_s=%U\nsystem_s=%S\npeak_rss_kib=%M' -o /out/time.txt \
    "${command[@]}" > "$output/log.txt" 2>&1
test -s "$output/trajectory.csv"

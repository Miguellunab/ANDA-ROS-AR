#!/usr/bin/env bash
set -euo pipefail

if [[ $# != 2 ]]; then
    echo "Uso: $0 {tumvi|euroc} DIRECTORIO_CACHE" >&2
    exit 2
fi
mkdir -p "$2"/{downloads,datasets}
cache=$(realpath -- "$2")
cd "$cache/downloads"

case "$1" in
    tumvi)
        seq=dataset-room1_512_16
        archive=$seq.tar
        if [[ ! -f $archive ]]; then
            curl -fsSL --retry 3 --continue-at - -o "$archive.partial" \
                "https://cvg.cit.tum.de/tumvi/exported/euroc/512_16/$archive"
            echo "51d2b8d93ee4ada47ec0b2d10115dcf8  $archive.partial" | md5sum -c -
            mv "$archive.partial" "$archive"
        fi
        ;;
    euroc)
        seq=MH_01_easy
        archive=$seq.zip
        if [[ ! -f $archive ]]; then
            # shortcut: fixed ZIP64 member in ETH's published archive, re-index if ETH republishes it.
            curl -fsSL --retry 3 --max-filesize 1571131855 -r 8572438037-10143569891 \
                -o "$archive.deflate" \
                'https://www.research-collection.ethz.ch/server/api/core/bitstreams/7b2419c1-62b5-4714-b7f8-485e5fe3e5fe/content'
            python3 - "$archive" <<'PY'
import pathlib
import sys
import zlib

archive = pathlib.Path(sys.argv[1])
member = archive.with_suffix(".zip.deflate")
partial = archive.with_suffix(".zip.partial")
decoder = zlib.decompressobj(-15)
crc = 0
with member.open("rb") as source, partial.open("wb") as output:
    while block := source.read(1024 * 1024):
        data = decoder.decompress(block)
        crc = zlib.crc32(data, crc)
        output.write(data)
    if not decoder.eof or decoder.unused_data or output.tell() != 1571292346 or crc != 0xA1C54DD7:
        raise SystemExit("El miembro ASL no coincide con el índice ZIP64 de ETH")
partial.replace(archive)
member.unlink()
PY
        fi
        ;;
    *) echo "Dataset desconocido: $1" >&2; exit 2 ;;
esac
destination=$cache/datasets/$seq
if [[ ! -d $destination ]]; then
    staging=$(mktemp -d "$cache/datasets/.extraction.XXXXXX")
    trap 'rm -rf -- "$staging"' EXIT
    if [[ $1 == tumvi ]]; then
        tar -xf "$archive" -C "$staging" --strip-components=1
    else
        unzip -q "$archive" -d "$staging"
    fi
    test -s "$staging/mav0/cam0/data.csv"
    test -s "$staging/mav0/cam1/data.csv"
    test -s "$staging/mav0/imu0/data.csv"
    mv -T -- "$staging" "$destination"
fi
sha256sum "$archive"
printf '%s\n' "$destination"

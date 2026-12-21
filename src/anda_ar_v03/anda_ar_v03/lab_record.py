"""Grabador de sensores de ANDA LAB: IMU exacta y estéreo en JPEG, con los tiempos originales.

Lee la FIFO de ``anda_tap`` (protocolo de ``research/anda_vio/stream.h``) y escribe el mismo protocolo, salvo que
cada paquete 'F' pasa a ser 'J': ancho, alto, bytes izquierda, bytes derecha (uint32) y los dos JPEG.
``lab_replay`` lo devuelve al formato del motor.
"""

from __future__ import annotations

import argparse
import os
import signal
import struct
from typing import BinaryIO, Iterator, Tuple

import cv2
import numpy as np

HEADER = struct.Struct("<c3xIqq")  # tipo, longitud, t_ns (sensor), sent_ns (CLOCK_MONOTONIC)
MB = 1 << 20


def read_packets(fp: BinaryIO) -> Iterator[Tuple[bytes, int, int, bytes]]:
    """Paquetes completos; una cola truncada (corte de energía) se descarta."""
    while True:
        head = fp.read(HEADER.size)
        if len(head) < HEADER.size:
            return
        kind, size, t_ns, sent_ns = HEADER.unpack(head)
        if size > 8 * MB:
            return
        body = fp.read(size)
        if len(body) < size:
            return
        yield kind, t_ns, sent_ns, body


def pack(kind: bytes, t_ns: int, sent_ns: int, body: bytes) -> bytes:
    return HEADER.pack(kind, len(body), t_ns, sent_ns) + body


def compress_frame(body: bytes, quality: int) -> bytes:
    w, h = struct.unpack_from("<II", body)
    left = np.frombuffer(body, np.uint8, w * h, 8).reshape(h, w)
    right = np.frombuffer(body, np.uint8, w * h, 8 + w * h).reshape(h, w)
    params = [int(cv2.IMWRITE_JPEG_QUALITY), quality]
    jl = cv2.imencode(".jpg", left, params)[1].tobytes()
    jr = cv2.imencode(".jpg", right, params)[1].tobytes()
    return struct.pack("<IIII", w, h, len(jl), len(jr)) + jl + jr


def free_bytes(path: str) -> int:
    st = os.statvfs(path)
    return st.f_bavail * st.f_frsize


def record(src: BinaryIO, out_path: str, quality: int = 75, stop_images_mb: int = 150,
           stop_all_mb: int = 60) -> dict:
    """Devuelve contadores. Al quedar poco disco deja de guardar imágenes y después todo (sin dejar de leer)."""
    stats = {"imu": 0, "frames": 0, "frames_skipped_disk": 0}
    folder = os.path.dirname(os.path.abspath(out_path))
    images, everything = True, True
    n = 0
    with open(out_path, "wb", buffering=256 * 1024) as out:
        for kind, t_ns, sent_ns, body in read_packets(src):
            if n % 500 == 0:
                free = free_bytes(folder)
                images, everything = free > stop_images_mb * MB, free > stop_all_mb * MB
            n += 1
            if kind == b"F":
                if images and everything:
                    out.write(pack(b"J", t_ns, sent_ns, compress_frame(body, quality)))
                    stats["frames"] += 1
                else:
                    stats["frames_skipped_disk"] += 1
            elif everything:
                out.write(pack(kind, t_ns, sent_ns, body))
                stats["imu"] += kind == b"I"
    return stats


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("fifo")
    ap.add_argument("out")
    ap.add_argument("--quality", type=int, default=75)
    args = ap.parse_args()
    cv2.setNumThreads(1)
    # SIGTERM/SIGINT: cerrar el archivo antes de salir.
    def _stop(*_a):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, _stop)
    signal.signal(signal.SIGINT, _stop)
    try:
        with open(args.fifo, "rb") as src:
            print(record(src, args.out, args.quality), flush=True)
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

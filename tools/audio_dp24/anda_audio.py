#!/usr/bin/env python3
"""Estímulos nativos para UNO Q 7.2.11-arduino1+ con ANX7625 en E6.0=1."""
import argparse
import math
import os
from pathlib import Path
import signal
import subprocess as sp
import sys
import time
from array import array

RATE = 48000
CARD = "ArduinoImolaHPH"
FRAME = 8  # S24_LE, 24 bits en un contenedor de 32 por canal
MAX = (1 << 23) - 1
EXT = bytes([0] * 128 + [255] * 128)


def from_s32(data):
    """Descartar los 8 bits bajos y extender el signo, también en negativos."""
    if len(data) % FRAME:
        raise ValueError("Trama incompleta")
    out = bytearray(len(data))
    out[0::4], out[1::4], out[2::4] = data[1::4], data[2::4], data[3::4]
    out[3::4] = data[3::4].translate(EXT)
    return out


def pack(values):
    pcm = array("i")
    if pcm.itemsize != 4:
        raise RuntimeError("Se requieren enteros de 32 bits")
    for v in values:
        n = round(MAX * max(-1.0, min(1.0, v)))
        pcm.extend((n, n))
    if sys.byteorder != "little":
        pcm.byteswap()
    return pcm.tobytes()


def beat(style, level, hz=None):
    # Frecuencia, ataque, caída, segundo parcial y amplitud.
    base, attack, decay, ratio, mix = {
        "madera": (392, 0.004, 0.047, 2.72, 0.14),
        "gota": (523.25, 0.007, 0.059, 1.5, 0.13),
        "pulso": (330, 0.009, 0.043, 2.0, 0.11),
    }[style]
    f = hz or base

    def sample(i):
        t = i / RATE
        envelope = math.sin(math.pi / 2 * min(1, t / attack, (10559 - i) / 960)) ** 2
        phase = 2 * math.pi * f * t
        return (
            level
            * envelope
            * (
                (1 - mix) * math.exp(-t / decay) * math.sin(phase)
                + mix * math.exp(-t / 0.022) * math.sin(phase * ratio)
            )
        )

    return pack(sample(i) for i in range(10560))


def blocks(args):
    total = round(args.seconds * RATE)
    if args.mode == "archivo":
        # PCM s32 a escala completa desde ffmpeg, conversión exacta a S24_LE.
        cmd = [
            "ffmpeg",
            "-nostdin",
            "-v",
            "error",
            "-stream_loop",
            "-1",
            "-i",
            str(args.file),
            "-vn",
            "-ac",
            "2",
            "-ar",
            "48000",
            "-af",
            f"volume={args.level}",
            "-t",
            str(args.seconds),
            "-f",
            "s32le",
            "pipe:1",
        ]
        with sp.Popen(cmd, stdout=sp.PIPE) as proc:
            try:
                while total:
                    raw = proc.stdout.read(min(total, 4800) * FRAME)
                    if not raw:
                        raise RuntimeError("Archivo incompleto")
                    total -= len(raw) // FRAME
                    yield from_s32(raw)
            finally:
                if proc.poll() is None:
                    proc.terminate()
        return
    if args.mode == "tono":
        freq = args.hz or 660
        cycle = pack(
            args.level * math.sin(2 * math.pi * freq * i / RATE) for i in range(RATE)
        )
        edge = min(480, total // 2)

        def ramp(i):
            return (
                args.level
                * math.sin(2 * math.pi * freq * i / RATE)
                * math.sin(math.pi / 2 * min(i, total - 1 - i) / edge) ** 2
            )

        yield pack(ramp(i) for i in range(edge))
        pos = edge
        while pos < total - edge:
            offset = pos % RATE
            count = min(RATE - offset, total - edge - pos)
            yield cycle[offset * FRAME : (offset + count) * FRAME]
            pos += count
        yield pack(ramp(i) for i in range(total - edge, total))
        return
    click = beat(args.style, args.level, args.hz)
    fadein = (
        [beat(args.style, args.level * gain, args.hz) for gain in (0.3, 0.52, 0.75)]
        if os.getenv("ANDA_RAMPA", "1") == "1"
        else []
    )
    pos = k = 0
    while pos < total:
        k += 1
        end = min(total, round(k * 60 * RATE / args.bpm))
        size = (end - pos) * FRAME
        pulse = fadein[k - 1] if k <= len(fadein) else click
        yield pulse[:size] + bytes(max(0, size - len(pulse)))
        pos = end


def main():
    p = argparse.ArgumentParser()
    p.add_argument("mode", choices=["metro", "tono", "archivo"])
    p.add_argument("--seconds", type=float, default=30)
    p.add_argument("--hz", type=int)
    p.add_argument("--bpm", type=float, default=100)
    p.add_argument(
        "--style",
        choices=["madera", "gota", "pulso"],
        default=os.getenv("ANDA_TIMBRE", "madera"),
    )
    p.add_argument("--level", type=float, default=None)
    p.add_argument("--file", type=Path)
    p.add_argument("--raw", action="store_true")
    args = p.parse_args()
    if args.level is None:
        args.level = float(
            os.getenv("ANDA_NIVEL", "0.68" if args.mode == "metro" else "0.19")
        )
    if args.style not in ("madera", "gota", "pulso"):
        p.error("Timbre desconocido")
    if not (
        0.01 <= args.seconds <= 7200
        and 30 <= args.bpm <= 240
        and 0 <= args.level <= 1
        and (
            args.hz is None
            or 20 <= args.hz <= (6000 if args.mode == "metro" else 20000)
        )
    ):
        p.error("Parámetros fuera de rango")
    if args.mode == "archivo" and not (args.file and args.file.is_file()):
        p.error("Falta --file con una pista local")
    if args.raw:
        for block in blocks(args):
            sys.stdout.buffer.write(block)
        return
    mixer = sp.check_output(["amixer", "-c", CARD, "scontents"], text=True)
    routes = [
        s.split("'")[1]
        for s in mixer.split("Simple mixer control ")[1:]
        if "Mixer MultiMedia1'" in s and "[on]" in s
    ]
    if routes != ["SEC_MI2S_RX Audio Mixer MultiMedia1"]:
        sys.exit(f"Ruta inesperada {routes}")
    if not any(
        b"VITURE" in f.read_bytes()
        for f in Path("/sys/class/drm").glob("card*-DP-*/edid")
    ):
        sys.exit("Falta EDID VITURE")
    status = Path("/proc/asound") / CARD / "pcm0p/sub0/status"

    def stop(*_):
        raise SystemExit(1)

    for sig in (signal.SIGHUP, signal.SIGTERM):
        signal.signal(sig, stop)
    start = time.monotonic()
    with sp.Popen(
        [
            "aplay",
            "-q",
            "-D",
            "hw:" + CARD + ",0",
            "-t",
            "raw",
            "-f",
            "S24_LE",
            "-c2",
            "-r48000",
            "-F20000",
            "-B100000",
        ],
        stdin=sp.PIPE,
    ) as pcm:
        try:
            last = 0
            for block in blocks(args):
                for off in range(0, len(block), 38400):
                    pcm.stdin.write(block[off : off + 38400])
                    now = time.monotonic()
                    if now - last >= 0.45:
                        print(
                            round(now - start, 4),
                            " ".join(status.read_text().split()),
                            flush=True,
                        )
                        last = now
            pcm.stdin.close()
            if pcm.wait(timeout=4):
                sys.exit("Error ALSA")
        finally:
            if pcm.poll() is None:
                pcm.kill()
    print("fin", time.monotonic() - start, flush=True)


if __name__ == "__main__":
    main()

"""Genera un WAV del metrónomo tal como habría sonado en una sesión grabada (para oírlo en el Mac, sin placa).
  escuchar_sesion.py SESION SALIDA.wav [--bpm-inicial 50]
"""
from __future__ import annotations
import argparse, array, os, sys, wave
from pathlib import Path
sys.path[:0] = [str(Path(__file__).resolve().parent), str(Path(__file__).resolve().parents[2] / "src/anda_ar_v03")]
from replay_sesion import replay  # noqa: E402
from reproductor import Planificador, pulsos, cargar_audio, RATE  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser(); ap.add_argument("sesion"); ap.add_argument("salida"); ap.add_argument("--bpm-inicial", type=float, default=50.0)
    a = ap.parse_args()
    r = replay(Path(a.sesion), a.bpm_inicial); linea = r["linea"]
    audio = cargar_audio(); plan = Planificador(a.bpm_inicial, 6.0)
    reloj = [0.0]; idx = [0]
    def recibir():
        while idx[0] + 1 < len(linea) and linea[idx[0] + 1][0] <= reloj[0]:
            idx[0] += 1
        plan.fijar(linea[idx[0]][1])
    pcm = array.array("i")
    for b in pulsos(plan, audio, recibir=recibir, seconds=r["dur_s"]):
        pcm.frombytes(b); reloj[0] += len(b) / audio.FRAME / RATE
    pcm = array.array("i", [v << 8 for v in pcm])
    with wave.open(a.salida, "wb") as w:
        w.setnchannels(2); w.setsampwidth(4); w.setframerate(RATE); w.writeframes(pcm.tobytes())
    print(f"{a.salida}: {r['dur_s']} s, BPM {a.bpm_inicial} -> {r['bpm_final']} (cambios: {len(r['cambios'])})")
    return 0

if __name__ == "__main__":
    raise SystemExit(main())

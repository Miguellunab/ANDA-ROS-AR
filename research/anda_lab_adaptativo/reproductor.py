#!/usr/bin/env python3
"""Reproductor de metrónomo con BPM cambiante, SOLO PARA PRUEBA (no sustituye a anda_audio.py ni a metronomo).

Reutiliza el timbre validado (``beat``/``pack`` de anda_audio.py, S24_LE, Madera) y su salida ALSA. El BPM se
decide al comienzo de cada pulso, así que un cambio nunca corta ni pisa un pulso (el pulso termina en silencio:
su envolvente llega a 0), y el periodo se acumula en muestras: la fase es continua. Las órdenes llegan por UDP
local (texto ``bpm 63.5``). Límite de rampa: ``--rampa`` BPM por segundo (por defecto 6) para que el primer
salto hasta la cadencia del paciente sea gradual.
  reproductor.py --bpm 50 --puerto 50071 [--raw | --log FILE] [--seconds 3600]
Variables: ANDA_AUDIO_PY = ruta de anda_audio.py (por defecto ~/anda-oficina-audio/anda_audio.py).
"""
from __future__ import annotations
import argparse, importlib.util, json, os, socket, subprocess as sp, sys, time
from pathlib import Path

RATE = 48000
BPM_MIN, BPM_MAX = 30.0, 140.0


class Planificador:
    """Calcula la longitud de cada pulso (en muestras) con el BPM que haya al empezar, con rampa limitada."""

    def __init__(self, bpm: float, rampa_bpm_s: float = 6.0) -> None:
        self.bpm = float(bpm); self.objetivo = float(bpm); self.rampa = float(rampa_bpm_s)
        self._frac = 0.0                       # resto fraccionario de muestras (fase continua)

    def fijar(self, bpm: float) -> None:
        if bpm == bpm:                          # no NaN
            self.objetivo = max(BPM_MIN, min(BPM_MAX, float(bpm)))

    def siguiente(self) -> int:
        """Muestras del próximo pulso. La rampa se aplica por pulso, sobre el periodo que acaba de sonar."""
        paso = self.rampa * 60.0 / max(self.bpm, 1.0)          # BPM que puede cambiar en este periodo
        d = max(-paso, min(paso, self.objetivo - self.bpm))
        self.bpm += d
        exacto = 60.0 * RATE / self.bpm + self._frac
        n = int(exacto); self._frac = exacto - n
        return n


def cargar_audio():
    ruta = Path(os.getenv("ANDA_AUDIO_PY", str(Path.home() / "anda-oficina-audio/anda_audio.py")))
    spec = importlib.util.spec_from_file_location("anda_audio_base", ruta)
    mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
    return mod


def pulsos(plan: Planificador, audio, style="madera", level=0.68, recibir=lambda: None, seconds=3600.0, log=None):
    click = audio.beat(style, level)
    rampa = [audio.beat(style, level * g) for g in (0.3, 0.52, 0.75)]
    tot = round(seconds * RATE); pos = k = 0
    while pos < tot:
        recibir()
        n = plan.siguiente(); k += 1
        pulse = rampa[k - 1] if k <= 3 else click
        size = n * audio.FRAME
        if log:
            log({"k": k, "t_s": round(pos / RATE, 3), "bpm": round(plan.bpm, 2), "objetivo": round(plan.objetivo, 2)})
        yield pulse[:size] + bytes(max(0, size - len(pulse)))
        pos += n


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--bpm", type=float, default=50.0); ap.add_argument("--puerto", type=int, default=50071)
    ap.add_argument("--rampa", type=float, default=6.0); ap.add_argument("--seconds", type=float, default=3600.0)
    ap.add_argument("--style", default="madera"); ap.add_argument("--log"); ap.add_argument("--raw", action="store_true")
    a = ap.parse_args(argv)
    if not (BPM_MIN <= a.bpm <= BPM_MAX):
        ap.error("BPM fuera de rango")
    audio = cargar_audio()
    plan = Planificador(a.bpm, a.rampa)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); sock.bind(("127.0.0.1", a.puerto)); sock.setblocking(False)
    logf = open(a.log, "w", buffering=1) if a.log else None

    def recibir():
        while True:
            try:
                m = sock.recv(64).decode("ascii", "ignore").split()
            except BlockingIOError:
                return
            if len(m) == 2 and m[0] == "bpm":
                try:
                    plan.fijar(float(m[1]))
                except ValueError:
                    pass

    reg = (lambda d: logf.write(json.dumps(d) + "\n")) if logf else None
    gen = pulsos(plan, audio, a.style, recibir=recibir, seconds=a.seconds, log=reg)
    if a.raw:
        for b in gen:
            sys.stdout.buffer.write(b)
        return 0
    cmd = ["aplay", "-q", "-D", "hw:" + audio.CARD + ",0", "-t", "raw", "-f", "S24_LE", "-c2", "-r48000", "-F20000", "-B100000"]
    with sp.Popen(cmd, stdin=sp.PIPE) as pcm:
        try:
            for b in gen:
                for off in range(0, len(b), 38400):
                    pcm.stdin.write(b[off:off + 38400])
            pcm.stdin.close(); pcm.wait(timeout=4)
        finally:
            if pcm.poll() is None:
                pcm.kill()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

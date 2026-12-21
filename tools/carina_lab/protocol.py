#!/usr/bin/env python3
"""Guion de una ejecucion del laboratorio Carina en el UNO Q.

Lanza el comando de la etapa, muestrea el sistema a 1 Hz (CPU por hilo con reloj monotono), marca las fases del
protocolo en ``markers.jsonl`` y anuncia cada fase con una linea ``CUE <fase> | <instruccion>`` en stdout (el
lanzador del Mac la convierte en voz con ``say``).  Al terminar envia SIGINT al comando y escribe ``run.json``.

Uso: protocol.py --out DIR --stage E0 --script estandar [--warmup-max 25] -- comando args...
"""
from __future__ import annotations

import argparse
import glob
import json
import os
import signal
import subprocess
import sys
import threading
import time

SCRIPTS = {
    # (fase, segundos, instruccion hablada)
    "estandar": [
        ("soporte", 15, "Gafas quietas sobre el soporte. No las toques."),
        ("ponerse", 10, "Ponte las gafas y quedate de pie, mirando al suelo delante."),
        ("de_pie", 10, "Quieto de pie, mirando al suelo."),
        ("giros", 15, "Gira la cabeza despacio a izquierda y derecha, sin mover los pies."),
        ("marcha", 30, "Camina en linea recta a ritmo normal. Da la vuelta al llegar al final."),
        ("parada", 10, "Para y quedate quieto mirando al suelo."),
    ],
    "marcha": [
        ("de_pie", 10, "Con las gafas puestas, quieto de pie mirando al suelo."),
        ("marcha", 45, "Camina en linea recta a ritmo normal. Da la vuelta al llegar al final."),
        ("parada", 10, "Para y quedate quieto mirando al suelo."),
    ],
    "pausas": [
        ("de_pie", 8, "Con las gafas puestas, quieto de pie mirando al suelo."),
        ("marcha", 25, "Camina por el pasillo y gira normal al llegar al final."),
        ("quieto", 20, "Para. Quedate completamente quieto mirando al suelo."),
        ("marcha2", 20, "Camina otra vez por el pasillo y gira normal."),
        ("quieto2", 20, "Para. Quedate completamente quieto mirando al suelo."),
    ],
    "perdida_quieto": [
        ("de_pie", 8, "Con las gafas puestas, quieto de pie mirando al suelo."),
        ("marcha", 10, "Camina por el pasillo."),
        ("tapar", 4, "Sin parar de caminar, tapa las dos camaras con la mano."),
        ("destapar", 8, "Destapa y sigue caminando."),
        ("quieto", 15, "Para. Quedate completamente quieto mirando al suelo."),
        ("marcha2", 10, "Camina otra vez."),
        ("tapar2", 4, "Sin parar, tapa las camaras con la mano."),
        ("destapar2", 6, "Destapa y sigue caminando."),
        ("quieto2", 15, "Para. Quedate completamente quieto mirando al suelo."),
    ],
    "demo": [
        ("de_pie", 8, "Con las gafas puestas, quieto de pie mirando al suelo."),
        ("marcha", 30, "Camina y gira normal. Si las lineas desaparecen, quedate quieto hasta que vuelvan y sigue."),
        ("tapar", 3, "Tapa las camaras con la mano dos segundos y destapalas."),
        ("marcha2", 40, "Sigue caminando. Si las lineas desaparecen, quedate quieto hasta que vuelvan."),
        ("parada", 8, "Para y quedate quieto mirando al suelo."),
    ],
    "quieto": [
        ("soporte", 60, "Gafas quietas sobre el soporte, apuntando a una zona con textura. No las toques."),
    ],
    "recuperacion": [
        ("soporte", 90, "Gafas quietas sobre el soporte. El sistema se reiniciara solo varias veces."),
    ],
    "oclusion": [
        ("soporte", 10, "Gafas quietas sobre el soporte."),
        ("tapar", 5, "Tapa las dos camaras con la mano."),
        ("destapar", 15, "Destapa las camaras y no muevas las gafas."),
        ("tapar2", 5, "Tapa otra vez las camaras."),
        ("destapar2", 20, "Destapa y espera."),
    ],
}

MATCH = ("anda_ar_linux", "direct_runtime", "carina_probe", "anda_ar_v03")


def rd(p, d=None):
    try:
        with open(p) as fh:
            return fh.read().strip()
    except Exception:
        return d


class Sampler(threading.Thread):
    """Muestreo 1 Hz: CPU por nucleo y por hilo de los procesos del laboratorio, frecuencia, temperatura, USB."""

    def __init__(self, out_path: str):
        super().__init__(daemon=True)
        self.out = open(out_path, "w")
        self.stop_ev = threading.Event()
        self.hz = os.sysconf("SC_CLK_TCK")
        self.zones = {os.path.basename(z): rd(z + "/type") for z in glob.glob("/sys/class/thermal/thermal_zone*")}

    @staticmethod
    def cpu():
        r = {}
        for line in open("/proc/stat"):
            if line.startswith("cpu") and line[3].isdigit():
                f = line.split()
                v = list(map(int, f[1:9]))
                r[f[0]] = (sum(v), v[3] + v[4])
        return r

    def procs(self):
        r = {}
        me = str(os.getpid())
        for p in glob.glob("/proc/[0-9]*"):
            pid = os.path.basename(p)
            if pid == me:
                continue
            c = (rd(p + "/cmdline", "") or "").replace("\0", " ")
            if not any(m in c for m in MATCH) or "protocol.py" in c:
                continue
            th = {}
            for t in glob.glob(p + "/task/*"):
                s = rd(t + "/stat")
                if not s:
                    continue
                n = s[s.index("(") + 1:s.rindex(")")]
                f = s[s.rindex(")") + 2:].split()
                th[os.path.basename(t) + ":" + n] = (int(f[11]) + int(f[12]), int(f[36]))
            r[pid] = {"cmd": c[:90], "threads": th}
        return r

    def run(self):
        prev, pp = self.cpu(), self.procs()
        while not self.stop_ev.wait(1.0):
            cur, cp = self.cpu(), self.procs()
            s = {"mono_ns": time.monotonic_ns()}
            s["core_pct"] = [round(100 * (1 - (cur[k][1] - prev[k][1]) / max(1, cur[k][0] - prev[k][0])), 1) for k in sorted(cur)]
            s["core_mhz"] = [int(rd(f"/sys/devices/system/cpu/cpu{i}/cpufreq/scaling_cur_freq", 0) or 0) // 1000 for i in range(os.cpu_count() or 4)]
            s["temp_max"] = max([int(rd(f"/sys/class/thermal/{z}/temp", 0) or 0) / 1000 for z in self.zones] or [0])
            s["gpu_mhz"] = int(rd("/sys/class/devfreq/5900000.gpu/cur_freq", 0) or 0) // 1000000
            mi = {l.split(":")[0]: int(l.split()[1]) for l in open("/proc/meminfo")}
            s["mem_avail_mb"] = mi["MemAvailable"] // 1024
            s["viture_usb"] = int(any(rd(d + "/idVendor") == "35ca" for d in glob.glob("/sys/bus/usb/devices/*")))
            pr = {}
            for pid, d in cp.items():
                old = pp.get(pid, {}).get("threads", {})
                thr = {}
                for k, v in d["threads"].items():
                    dv = v[0] - old.get(k, (v[0], 0))[0]
                    if dv > 0:
                        thr[k] = [round(100 * dv / self.hz, 1), v[1]]
                pr[pid] = {"cmd": d["cmd"], "thr": thr}
            s["procs"] = pr
            self.out.write(json.dumps(s) + "\n")
            self.out.flush()
            prev, pp = cur, cp


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--stage", required=True)
    ap.add_argument("--script", default="estandar", choices=sorted(SCRIPTS))
    ap.add_argument("--warmup-max", type=float, default=25.0, help="espera maxima a la primera pose estable (s)")
    ap.add_argument("--ready-pattern", default="", help="texto del log que indica pose estable")
    ap.add_argument("--ready-file", default="", help="fichero donde buscar --ready-pattern")
    ap.add_argument("--note", default="")
    ap.add_argument("--sdk", default="", help="version del SDK de Carina usada (se guarda en run.json)")
    ap.add_argument("--signal-leader", action="store_true",
                    help="SIGINT solo al lanzador (que detiene a sus hijos), no a todo el grupo")
    ap.add_argument("cmd", nargs=argparse.REMAINDER)
    a = ap.parse_args()
    cmd = a.cmd[1:] if a.cmd and a.cmd[0] == "--" else a.cmd
    os.makedirs(a.out, exist_ok=True)
    markers = open(os.path.join(a.out, "markers.jsonl"), "w")

    def mark(phase, text=""):
        markers.write(json.dumps({"mono_ns": time.monotonic_ns(), "phase": phase, "text": text}) + "\n")
        markers.flush()
        print(f"CUE {phase} | {text}", flush=True)

    sampler = Sampler(os.path.join(a.out, "system.jsonl"))
    sampler.start()
    t_launch = time.monotonic_ns()
    log = open(os.path.join(a.out, "stage_stdout.log"), "w")
    proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    meta = {"stage": a.stage, "script": a.script, "sdk_version": a.sdk, "cmd": cmd, "note": a.note, "launch_mono_ns": t_launch,
            "host": os.uname().nodename, "start_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())}
    rc = None
    try:
        mark("arranque", "Arrancando. Deja las gafas quietas sobre el soporte.")
        # espera a la primera pose estable (o a que pase warmup-max)
        t0 = time.monotonic()
        ready = not a.ready_pattern
        while time.monotonic() - t0 < a.warmup_max:
            if proc.poll() is not None:
                break
            if a.ready_pattern and a.ready_file and os.path.exists(a.ready_file):
                if a.ready_pattern in (rd(a.ready_file, "") or ""):
                    ready = True
                    break
            if not a.ready_pattern and time.monotonic() - t0 > 6.0:
                break
            time.sleep(0.2)
        meta["ready"] = ready
        meta["ready_after_s"] = round(time.monotonic() - t0, 2)
        if proc.poll() is None:
            for phase, dur, text in SCRIPTS[a.script]:
                mark(phase, text)
                t_end = time.monotonic() + dur
                while time.monotonic() < t_end and proc.poll() is None:
                    time.sleep(0.1)
                if proc.poll() is not None:
                    break
        mark("fin", "Fin de la prueba. Deja las gafas sobre el soporte.")
    except KeyboardInterrupt:
        mark("fin", "interrumpido")
        meta["interrupted"] = True
    finally:
        if proc.poll() is None:
            try:
                if a.signal_leader:
                    proc.send_signal(signal.SIGINT)
                else:
                    os.killpg(proc.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            for _ in range(80):
                if proc.poll() is not None:
                    break
                time.sleep(0.1)
            if proc.poll() is None:
                meta["needed_sigterm"] = True
                os.killpg(proc.pid, signal.SIGTERM)
                try:
                    proc.wait(5)
                except subprocess.TimeoutExpired:
                    meta["needed_sigkill"] = True
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
        rc = proc.returncode
        sampler.stop_ev.set()
        sampler.join(2)
        meta["exit_code"] = rc
        meta["end_utc"] = time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())
        with open(os.path.join(a.out, "run.json"), "w") as fh:
            json.dump(meta, fh, indent=1)
        print(f"RESULT rc={rc} out={a.out}", flush=True)
    return 0 if rc in (0, 130, -2) else 1


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
"""CPU por hilo de un proceso en marcha (solo biblioteca estándar). Sirve igual para Carina y para ANDA VIO.
  mide_cpu.py anda_ar_linux [--seconds 60]     # mirar el hilo MsckfVio
  mide_cpu.py anda_engine
100 % = un núcleo A53 entero."""
import argparse
import json
import os
import time
from pathlib import Path

HZ = os.sysconf("SC_CLK_TCK")


def find(name):
    if name.isdigit():
        return int(name)
    for p in Path("/proc").glob("[0-9]*"):
        try:
            argv = p.joinpath("cmdline").read_bytes().split(b"\0")
        except OSError:
            continue
        if int(p.name) != os.getpid() and any(Path(a.decode(errors="ignore")).name == name for a in argv[:4] if a):
            if b"mide_cpu" not in b" ".join(argv):
                return int(p.name)
    raise SystemExit(f"No hay ningún proceso {name}")


def threads(pid):
    out = {}
    for t in Path(f"/proc/{pid}/task").glob("*"):
        try:
            text = t.joinpath("stat").read_text()
        except OSError:
            continue
        head, rest = text.rsplit(")", 1)
        f = rest.split()
        out[t.name] = (head.split("(", 1)[1], (int(f[11]) + int(f[12])) / HZ)
    return out


def board():
    def read(path):
        try:
            return float(Path(path).read_text())
        except (OSError, ValueError):
            return None
    mhz = [v / 1000 for i in range(8) if (v := read(f"/sys/devices/system/cpu/cpu{i}/cpufreq/scaling_cur_freq"))]
    temp = [v / 1000 for p in Path("/sys/class/thermal").glob("thermal_zone*/temp") if (v := read(p)) is not None]
    return (sum(mhz) / len(mhz) if mhz else None), (max(temp) if temp else None)


def rss_mib(pid):
    for line in Path(f"/proc/{pid}/status").read_text().splitlines():
        if line.startswith("VmRSS"):
            return int(line.split()[1]) / 1024


class Sampler:
    """Acumula % de núcleo por hilo entre el primer y el último sample()."""
    def __init__(self, pid):
        self.pid, self.first, self.last, self.rss, self.mhz, self.temp = pid, {}, {}, [], [], []

    def sample(self):
        now = time.monotonic()
        for tid, (name, cpu) in threads(self.pid).items():
            self.first.setdefault(tid, (now, cpu))
            self.last[tid] = (now, cpu, name)
        try:
            self.rss.append(rss_mib(self.pid) or 0)
        except OSError:
            pass
        mhz, temp = board()
        self.mhz += [mhz] if mhz else []
        self.temp += [temp] if temp else []

    def result(self):
        span = max((v[0] for v in self.last.values()), default=0) - min((v[0] for v in self.first.values()), default=0)
        per = {f"{name}:{tid}": round(100 * (cpu - self.first[tid][1]) / span, 1) for tid, (_, cpu, name) in self.last.items()} if span else {}
        return {"seconds": round(span, 1), "cpu_pct_total": round(sum(per.values()), 1),
                "threads": dict(sorted(per.items(), key=lambda kv: -kv[1])[:10]),
                "rss_mib_max": round(max(self.rss, default=0)), "mhz_min": min(self.mhz, default=None),
                "temp_c_max": max(self.temp, default=None)}


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    cli.add_argument("process", help="nombre del ejecutable o PID")
    cli.add_argument("--seconds", type=float, default=60)
    a = cli.parse_args()
    s = Sampler(find(a.process))
    end = time.monotonic() + a.seconds
    while True:
        try:
            s.sample()
        except OSError:
            break
        if time.monotonic() >= end:
            break
        time.sleep(1)
    print(json.dumps(s.result(), indent=1))

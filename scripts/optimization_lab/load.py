"""Muestrea el host externo al contenedor mientras dura la campaña."""

import os
from pathlib import Path
import subprocess
import time

from optimization_lab.common import read_json, write_json


def sample():
    ticks = list(map(int, Path("/proc/stat").read_text().splitlines()[0].split()[1:9]))
    pressure = Path("/proc/pressure/cpu")
    psi = float(pressure.read_text().split()[1].partition("=")[2]) if pressure.exists() else None
    status = subprocess.check_output(["podman", "ps", "--no-trunc", "--format", "{{.ID}} {{.Names}}"], text=True)
    foreign = dict(line.split(maxsplit=1) for line in status.splitlines() if line)
    foreign = {key: value for key, value in foreign.items() if not value.startswith(f"anda-opt-{os.getpid()}")}
    tasks = {}
    for proc in Path("/proc").iterdir():
        if not proc.name.isdecimal():
            continue
        try:
            name, _, fields = (proc / "stat").read_text().rpartition(")")
            command = (proc / "cmdline").read_bytes().lower()
            cgroup = (proc / "cgroup").read_text() if foreign else ""
            if ("antigravity" in name.lower() or b"antigravity" in command or b"anda-ai-lab" in command
                    or any(container in cgroup for container in foreign)):
                fields = fields.split()
                tasks[(proc.name, fields[19])] = int(fields[11]) + int(fields[12])
        except (OSError, IndexError, ValueError, UnicodeError):
            continue
    return time.time(), sum(ticks), sum(ticks[3:5]), psi, foreign, tasks


def measured(command, target):
    previous = sample()
    samples = []
    try:
        with subprocess.Popen(command) as child:
            while True:
                try:
                    code = child.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    code = None
                current = sample()
                ts, total, idle, psi, external, tasks = current
                elapsed = ts - previous[0]
                if elapsed >= 0.4 and total > previous[1]:
                    used = sum(max(0, value - previous[5].get(key, value)) for key, value in tasks.items())
                    samples.append({
                        "epoch_s": round(ts, 3), "interval_s": round(elapsed, 3),
                        "host_busy_pct": round(100 * (1 - (idle - previous[2]) / (total - previous[1])), 2),
                        "cpu_psi_avg10_pct": psi,
                        "external_cpu_cores": round(used / os.sysconf("SC_CLK_TCK") / elapsed, 3),
                        "other_containers": sorted(external.values()),
                    })
                previous = current
                if code is not None:
                    break
    finally:
        observed = any(row["external_cpu_cores"] >= 0.20 for row in samples)
        others = any(row["other_containers"] for row in samples)
        requested = read_json(target / "request.json")["requested_load"]
        pressure_high = any((row["cpu_psi_avg10_pct"] or 0) >= 10 for row in samples)
        if observed:
            condition = "concurrent_observed"
        elif requested == "isolated" and samples and not others and not pressure_high:
            condition = "isolated_observed"
        else:
            condition = "shared_or_unverified"
        write_json(target / "host_load.json", {"condition": condition, "samples": samples})
    if code:
        raise subprocess.CalledProcessError(code, command)

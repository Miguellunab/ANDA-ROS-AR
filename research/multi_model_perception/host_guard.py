"""Coordinación de carga de CPU y registro de entorno para respetar Optimization Lab de Codex."""

from __future__ import annotations

import json
import os
from pathlib import Path
import subprocess
import threading
import time
from typing import Any, Dict, List, Optional, Tuple


def _read_cpu_snapshot() -> Tuple[int, int, float]:
    fields = Path("/proc/stat").read_text(encoding="utf-8").splitlines()[0].split()
    ticks = list(map(int, fields[1:9]))
    total = sum(ticks)
    idle = ticks[3] + ticks[4]
    psi_path = Path("/proc/pressure/cpu")
    psi_avg10 = 0.0
    if psi_path.is_file():
        for part in psi_path.read_text(encoding="utf-8").splitlines()[0].split():
            if part.startswith("avg10="):
                psi_avg10 = float(part.partition("=")[2])
                break
    return total, idle, psi_avg10


def _read_mem_available_mb() -> float:
    for line in Path("/proc/meminfo").read_text(encoding="utf-8").splitlines():
        if line.startswith("MemAvailable:"):
            kb = int(line.split()[1])
            return round(kb / 1024.0, 1)
    return 0.0


def active_podman_containers() -> List[Dict[str, str]]:
    try:
        res = subprocess.run(
            ["podman", "ps", "--format", "{{.ID}}\t{{.Names}}\t{{.Image}}"],
            capture_output=True,
            text=True,
            timeout=5,
        )
    except (OSError, subprocess.SubprocessError):
        return []
    out: List[Dict[str, str]] = []
    for line in res.stdout.splitlines():
        parts = line.split("\t")
        if len(parts) == 3:
            out.append({"id": parts[0], "name": parts[1], "image": parts[2]})
    return out


def measure_host_busy_pct(sample_window_s: float = 0.6) -> Dict[str, Any]:
    t0, i0, _ = _read_cpu_snapshot()
    time.sleep(sample_window_s)
    t1, i1, psi1 = _read_cpu_snapshot()
    delta_t = max(1, t1 - t0)
    busy_pct = 100.0 * (1.0 - (i1 - i0) / float(delta_t))
    return {
        "host_busy_pct": round(max(0.0, min(100.0, busy_pct)), 1),
        "cpu_psi_avg10_pct": round(psi1, 2),
        "mem_available_mb": _read_mem_available_mb(),
        "active_containers": active_podman_containers(),
    }


def wait_for_quiet_host(
    max_wait_s: float = 120.0,
    max_busy_pct: float = 65.0,
    poll_interval_s: float = 8.0,
    ignore_container_prefixes: Tuple[str, ...] = ("anda-mmp-",),
) -> Dict[str, Any]:
    """Espera brevemente si hay carga alta externa o contenedores activos ajenos."""
    deadline = time.monotonic() + max_wait_s
    waited_s = 0.0
    t_start = time.monotonic()
    last = measure_host_busy_pct(0.6)

    while time.monotonic() < deadline:
        external = [
            c
            for c in last["active_containers"]
            if not any(c["name"].startswith(pfx) for pfx in ignore_container_prefixes)
        ]
        if last["host_busy_pct"] <= max_busy_pct and not external:
            break
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            break
        sleep_s = min(poll_interval_s, remaining)
        time.sleep(sleep_s)
        waited_s = round(time.monotonic() - t_start, 2)
        last = measure_host_busy_pct(0.6)

    last["waited_s"] = waited_s
    return last


class HostLoadMonitor:
    """Muestreador en segundo plano de carga de CPU/RAM/PSI durante una ejecución."""

    def __init__(self, interval_s: float = 2.0, own_container_prefix: str = "anda-mmp-") -> None:
        self.interval_s = float(interval_s)
        self.own_container_prefix = own_container_prefix
        self.samples: List[Dict[str, Any]] = []
        self.external_containers_seen: Dict[str, str] = {}
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._pre_check: Optional[Dict[str, Any]] = None

    def start(self, pre_check: Optional[Dict[str, Any]] = None) -> None:
        self._pre_check = pre_check
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _loop(self) -> None:
        prev = _read_cpu_snapshot()
        t_prev = time.monotonic()
        while not self._stop.wait(self.interval_s):
            curr = _read_cpu_snapshot()
            now = time.monotonic()
            dt = max(0.001, now - t_prev)
            d_total = curr[0] - prev[0]
            busy = 100.0 * (1.0 - (curr[1] - prev[1]) / float(d_total)) if d_total > 0 else 0.0
            containers = active_podman_containers()
            ext = [c for c in containers if not c["name"].startswith(self.own_container_prefix)]
            for c in ext:
                self.external_containers_seen[c["id"]] = f"{c['name']} ({c['image']})"
            self.samples.append(
                {
                    "elapsed_s": round(dt, 2),
                    "host_busy_pct": round(max(0.0, min(100.0, busy)), 1),
                    "cpu_psi_avg10_pct": round(curr[2], 2),
                    "mem_available_mb": _read_mem_available_mb(),
                    "external_containers_count": len(ext),
                }
            )
            prev = curr
            t_prev = now

    def stop_and_write(self, out_path: Path) -> Dict[str, Any]:
        self._stop.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=3.0)
        summary = {
            "pre_check": self._pre_check,
            "sample_count": len(self.samples),
            "external_containers_seen": sorted(self.external_containers_seen.values()),
            "peak_host_busy_pct": max((s["host_busy_pct"] for s in self.samples), default=None),
            "mean_host_busy_pct": (
                round(sum(s["host_busy_pct"] for s in self.samples) / len(self.samples), 1)
                if self.samples
                else None
            ),
            "peak_cpu_psi_avg10_pct": max((s["cpu_psi_avg10_pct"] for s in self.samples), default=None),
            "min_mem_available_mb": min((s["mem_available_mb"] for s in self.samples), default=None),
            "samples": self.samples,
        }
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
        return summary

"""Módulo auxiliar temporal para el banco. Mantiene msm y anx7625 cargados."""
from pathlib import Path
import subprocess

MODULE = Path(__file__).resolve().parent / "temporal/anda_dsi_lab.ko"
PARAM = Path("/sys/module/anda_dsi_lab/parameters/active")


def load(request):
    subprocess.run(["sudo", "-n", "/usr/sbin/insmod", str(MODULE),
                    f"request={request}"], check=True, timeout=3)


def unload():
    if PARAM.exists():
        subprocess.run(["sudo", "-n", "/usr/sbin/rmmod", "anda_dsi_lab"],
                       check=True, timeout=3)


def check(expected):
    value = int(subprocess.check_output(["sudo", "-n", "cat", str(PARAM)], timeout=2))
    if value != expected:
        raise RuntimeError(f"DSI activo inesperado {value:#x}")


def baseline():
    if PARAM.exists() or Path("/sys/module/msm/parameters/anda_dsc_arm").exists():
        raise RuntimeError("Ya existe un módulo de ensayo")
    try:
        load(0)
        check(0)
    finally:
        unload()


def interrupts():
    lines = Path('/proc/interrupts').read_text().splitlines()
    cpus = len(lines[0].split())
    line = next(x for x in lines if x.rstrip().endswith('dsi_isr'))
    return sum(map(int, line.split()[1:1+cpus]))

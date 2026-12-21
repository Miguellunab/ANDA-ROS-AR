"""Control de una sola transición DSI en el módulo experimental."""
from contextlib import contextmanager
from pathlib import Path
import subprocess
from .paquetes import control

PARAM = Path("/sys/module/msm/parameters")


def arm(request):
    subprocess.run(["sudo", "-n", "tee", str(PARAM / "anda_dsc_arm")],
                   input=f"{request}\n".encode(), stdout=subprocess.DEVNULL,
                   check=True, timeout=2)


def check(expected):
    actual = int(subprocess.check_output(
        ["sudo", "-n", "cat", str(PARAM / "anda_dsc_active")], timeout=2))
    if actual != expected:
        raise RuntimeError(f"DSI inesperado {actual:#010x}, esperado {expected:#010x}")


@contextmanager
def transition(ratio, packets):
    expected = control(ratio, packets)
    check(0)
    try:
        arm(10 * ratio + packets)
        yield
        check(expected)
    finally:
        arm(0)

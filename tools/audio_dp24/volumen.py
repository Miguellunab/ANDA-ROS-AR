"""Consultar o ajustar el volumen antes de iniciar una sesión."""

import argparse
import ctypes as c
from pathlib import Path
import subprocess
import tempfile
import time


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("nivel", nargs="?", type=int, choices=range(9))
    args = parser.parse_args()
    if (
        subprocess.call(
            ["pgrep", "-x", "anda_ar_linux|anda_viture_hw|aplay|modetest|anda_engine"]
        )
        != 1
    ):
        raise SystemExit("Cierra la sesión activa antes de ajustar el volumen")
    if not subprocess.check_output(["lsusb", "-d", "35ca:1104"]):
        raise SystemExit("Se requieren las Luma Ultra")
    sdk = Path.home() / "VITURE_XR_Glasses_SDK_for_Linux_arm64/aarch64/libglasses.so"
    lib = c.CDLL(str(sdk))
    lib.xr_device_provider_create.restype = c.c_void_p
    h = c.c_void_p(lib.xr_device_provider_create(0x1104))
    if not h.value:
        raise SystemExit("El SDK no abrió el dispositivo")

    def op(name, *params):
        return getattr(lib, "xr_device_provider_" + name)(h, *params)

    def check(name, *params):
        result = op(name, *params)
        if result != 0:
            raise SystemExit(f"{name} devolvió {result}")

    with tempfile.TemporaryDirectory(dir="/tmp") as cache:
        try:
            check("initialize", None, cache.encode())
            try:
                check("start")
                try:
                    time.sleep(0.6)
                    current = op("get_volume_level")
                    if not 0 <= current <= 8:
                        raise SystemExit("No se pudo comprobar el nivel actual")
                    print(f"Volumen inicial {current}/8", flush=True)
                    if args.nivel is not None:
                        check("set_volume_level", args.nivel)
                        time.sleep(0.3)
                        final = op("get_volume_level")
                        print(f"Volumen leído {final}/8", flush=True)
                        if final != args.nivel:
                            raise SystemExit("No se confirmó el cambio")
                finally:
                    op("stop")
            finally:
                op("shutdown")
        finally:
            op("destroy")


if __name__ == "__main__":
    main()

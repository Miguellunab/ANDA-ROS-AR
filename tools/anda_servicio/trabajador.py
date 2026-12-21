"""Proceso de una sola sesión con todo ANDA ya importado. Espera una línea JSON por la entrada y entonces arranca.

No abre gafas, puertos ni archivos hasta recibirla. Si la entrada se cierra, termina. El código de líneas es el de ANDA-LAB, sin cambios.
"""
import json
import os
from pathlib import Path
import sys


def main():
    from anda_ar_v03 import lab_run, lab_upload
    print(json.dumps({"listo": True}), flush=True)
    try:
        linea = sys.stdin.readline()
    except KeyboardInterrupt:        # el servicio se apaga sin haberlo usado
        return 0
    if not linea.strip():
        return 0
    o = json.loads(linea)
    run = lab_upload.new_session(Path(o["sesiones"]), o["perfil"], o["prueba"], [Path(p) for p in o["configs"]], o["datos"])
    print(json.dumps({"run": str(run)}), flush=True)
    log = os.open(run / "lab.log", os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o644)
    os.dup2(log, 1)
    os.dup2(log, 2)
    return lab_run.main(["--run-dir", str(run), *o["args"]])


if __name__ == "__main__":
    raise SystemExit(main())

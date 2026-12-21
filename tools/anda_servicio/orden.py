#!/usr/bin/env python3
"""Hace de app desde la propia placa, con los mismos mensajes que irán por BLE.

  orden.py iniciar ESTATURA_CM [PERFIL] | parar | recentrar | estado | ver
"""
import os
from pathlib import Path
import socket
import sys
import tempfile
import time

import protocolo as P


def main(a):
    if not a or a[0] not in ("iniciar", "parar", "recentrar", "estado", "ver"):
        sys.exit(__doc__)
    s = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    with tempfile.TemporaryDirectory() as d:
        s.bind(d + "/c")
        s.settimeout(3)
        s.connect(str(Path(os.environ.get("XDG_RUNTIME_DIR") or f"/run/user/{os.getuid()}") / "anda-servicio.sock"))

        def pedir(trama):
            s.send(trama)
            return s.recv(64)
        if a[0] == "ver":
            previo, t0 = None, time.monotonic()
            while True:
                e = P.leer(pedir(bytes((P.ESTADO,))))
                if e["estado"] != previo or e["error"] != "OK":
                    print(f"{time.monotonic() - t0:7.2f} s  {e}", flush=True)
                    previo = e["estado"]
                time.sleep(0.1)
        if a[0] == "iniciar":
            trama = P.iniciar(int(a[1]), a[2] if len(a) > 2 else "")
        else:
            trama = bytes(({"parar": P.PARAR, "recentrar": P.RECENTRAR, "estado": P.ESTADO}[a[0]],))
        r = pedir(trama)
        print(f"-> {trama.hex(' ')}\n<- {r.hex(' ')}  {P.leer(r)}")


if __name__ == "__main__":
    main(sys.argv[1:])

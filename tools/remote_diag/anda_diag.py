#!/usr/bin/env python3
"""Estacion remota de diagnostico de ANDA (Mac) para la UNO Q.

  live    conecta con la placa, muestra el panel web y graba la sesion (una por conexion)
  replay  reproduce una sesion grabada en el mismo panel
  report  informe de perdidas de seguimiento de una sesion (con hojas de contacto de imagenes)
  inspect resumen y comprobaciones de integridad de una sesion

Ejemplos:  tools/remote_diag/anda-diag live --host anda-unoq --name E4f_marcha
           tools/remote_diag/anda-diag report ANDA-UNOQ-Diag/session_20261212_101500_E4f_marcha
"""
from __future__ import annotations

import argparse
import json
import os
import signal
import subprocess
import sys
import threading
import time
import webbrowser
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import hub as hubmod  # noqa: E402
import wire  # noqa: E402

PROFILES = {
    # fuentes -> lo que pide el Mac al conectar (la placa solo emite lo activo)
    "completo": {"sources": ["pose", "imu", "stereo", "rgb", "scene", "perf", "events"], "stereo_div": 3, "rgb_div": 1},
    "ligero": {"sources": ["pose", "scene", "perf", "events"], "stereo_div": 6, "rgb_div": 3},
    "imagenes": {"sources": ["pose", "stereo", "rgb", "scene", "perf", "events"], "stereo_div": 2, "rgb_div": 1},
    "telemetria": {"sources": ["pose", "imu", "scene", "perf", "events"]},
}


def resolve_host(host: str) -> str:
    """Acepta IP, nombre DNS o un alias de ~/.ssh/config (anda-unoq)."""
    try:
        out = subprocess.run(["ssh", "-G", host], capture_output=True, text=True, timeout=5).stdout
        for line in out.splitlines():
            if line.startswith("hostname "):
                return line.split(None, 1)[1].strip()
    except Exception:
        pass
    return host


def cmd_live(a):
    host = resolve_host(a.host)
    prof = dict(PROFILES[a.profile])
    if a.sources:
        prof["sources"] = a.sources.split(",")
    for k in ("stereo_div", "rgb_div"):
        v = getattr(a, k)
        if v:
            prof[k] = v
    if a.eyes:
        prof["stereo_mask"] = {"l": 1, "r": 2, "lr": 3}[a.eyes]
    h = hubmod.Hub(host, a.port, base=Path(a.out), name=a.name, autorec=not a.no_rec, profile=prof,
                   log=lambda s: print(s, flush=True))
    h.start()
    from server import Server
    srv = Server(h, "127.0.0.1", a.web_port)
    srv.start()
    print(f"panel: {srv.url}   placa: {host}:{a.port}   perfil: {a.profile} {prof}")
    if not a.no_open:
        webbrowser.open(srv.url)
    _wait(h, srv)


def cmd_replay(a):
    h = hubmod.Hub("replay", 0, base=Path(a.out), autorec=False)
    h.running.set()
    from server import Server
    srv = Server(h, "127.0.0.1", a.web_port)
    srv.start()
    r = hubmod.Replay(h, Path(a.session), a.speed)
    r.start()
    print(f"reproduccion: {a.session}   panel: {srv.url}")
    if not a.no_open:
        webbrowser.open(srv.url)
    _wait(h, srv, until=r.done)


def _wait(h, srv, until: threading.Event = None):
    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    while not stop.is_set():
        if until is not None and until.is_set():
            time.sleep(2)  # deja ver el final
            until = None
        time.sleep(0.3)
    print("cerrando...", flush=True)
    h.stop()
    srv.stop()


def cmd_report(a):
    import report
    sys.exit(report.main(a))


def cmd_inspect(a):
    import report
    sys.exit(report.inspect(Path(a.session), strict=a.strict))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sp = ap.add_subparsers(dest="cmd", required=True)
    base = os.environ.get("ANDA_DIAG_DIR", str(hubmod.DEFAULT_BASE))
    p = sp.add_parser("live")
    p.add_argument("--host", default=os.environ.get("UNOQ_HOST", "anda-unoq"))
    p.add_argument("--port", type=int, default=50060)
    p.add_argument("--name", default="")
    p.add_argument("--out", default=base)
    p.add_argument("--profile", choices=list(PROFILES), default="completo")
    p.add_argument("--sources", help="lista separada por comas: pose,imu,stereo,rgb,scene,perf,events,posecb")
    p.add_argument("--stereo-div", dest="stereo_div", type=int)
    p.add_argument("--rgb-div", dest="rgb_div", type=int)
    p.add_argument("--eyes", choices=["l", "r", "lr"])
    p.add_argument("--web-port", type=int, default=8765)
    p.add_argument("--no-open", action="store_true")
    p.add_argument("--no-rec", action="store_true", help="no graba al conectar (el boton Grabar sigue disponible)")
    p.set_defaults(fn=cmd_live)
    p = sp.add_parser("replay")
    p.add_argument("session")
    p.add_argument("--speed", type=float, default=1.0, help="0 = lo mas rapido posible")
    p.add_argument("--out", default=base)
    p.add_argument("--web-port", type=int, default=8766)
    p.add_argument("--no-open", action="store_true")
    p.set_defaults(fn=cmd_replay)
    p = sp.add_parser("report")
    p.add_argument("session")
    p.add_argument("--pre", type=float, default=3.0, help="segundos de contexto antes de cada perdida")
    p.add_argument("--post", type=float, default=3.0)
    p.add_argument("--no-sheets", action="store_true")
    p.set_defaults(fn=cmd_report)
    p = sp.add_parser("inspect")
    p.add_argument("session")
    p.add_argument("--strict", action="store_true")
    p.set_defaults(fn=cmd_inspect)
    a = ap.parse_args(argv)
    a.fn(a)


if __name__ == "__main__":
    main()

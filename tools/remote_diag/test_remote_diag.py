"""Pruebas del diagnostico remoto: protocolo, emisor C++ real (selftest), grabador, informe y reproduccion.
Ejecutar:  tools/remote_diag/anda-diag test      (o python -m pytest tools/remote_diag)
No necesitan placa ni gafas: el emisor sintetico usa la misma cabecera que el binario de la UNO Q."""
import json
import os
import socket
import subprocess
import sys
import time
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import hub as hubmod  # noqa: E402
import report  # noqa: E402
import wire  # noqa: E402

REPO = HERE.parents[1]
CACHE = Path(os.environ.get("ANDA_DIAG_CACHE", "/Volumes/HumanDev/ANDA/Cache/remote-diag"))


def free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p if p < 65000 else 50123


@pytest.fixture(scope="module")
def selftest_bin(tmp_path_factory):
    out = tmp_path_factory.mktemp("bin") / "diag_selftest"
    r = subprocess.run(["g++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror", "-pthread",
                        str(REPO / "native/remote_diag/diag_selftest.cpp"), "-o", str(out)], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    return out


def run_session(selftest_bin, tmp_path, secs=9, profile=None, name="t", jpg=True):
    port = free_port()
    jp = tmp_path / "t.jpg"
    if jpg:
        import cv2
        import numpy as np
        rng = np.random.default_rng(1)
        cv2.imwrite(str(jp), (rng.random((240, 320, 3)) * 255).astype("uint8"))
    proc = subprocess.Popen([str(selftest_bin), str(port), str(secs)] + ([str(jp)] if jpg else []),
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    time.sleep(0.4)
    h = hubmod.Hub("127.0.0.1", port, base=tmp_path / "diag", name=name, autorec=True,
                   profile=profile or {"sources": ["pose", "imu", "stereo", "rgb", "scene", "perf", "events"], "stereo_div": 3},
                   log=lambda s: None)
    (tmp_path / "diag").mkdir(exist_ok=True)
    h.start()
    return h, proc


def finish(h, proc, wait=None):
    if wait:
        time.sleep(wait)
    d = h.state.rec.dir if h.state.rec else None
    h.stop()
    proc.wait(timeout=20)
    return d


def test_pose_layout_matches_cpp(tmp_path):
    src = tmp_path / "l.cpp"
    src.write_text('#include "%s"\n#include <cstddef>\nint main(){using namespace anda_diag;'
                   'printf("%%zu %%zu %%zu %%zu %%zu %%zu",sizeof(PoseRec),offsetof(PoseRec,raw),offsetof(PoseRec,fus_mode),'
                   'offsetof(PoseRec,speed_mps),offsetof(PoseRec,imu_count),sizeof(StereoSub));}' %
                   (REPO / "native/viture_bridge/include/anda_remote_diag.hpp"))
    exe = tmp_path / "l"
    assert subprocess.run(["g++", "-std=c++17", "-pthread", str(src), "-o", str(exe)], capture_output=True).returncode == 0
    sz, raw, fm, sp, ic, ss = map(int, subprocess.run([str(exe)], capture_output=True, text=True).stdout.split())
    assert sz == wire.POSE_REC.size == 256 and ss == wire.STEREO_SUB.size
    names = wire.POSE_FIELDS
    import struct
    off = lambda field: struct.calcsize(wire.POSE_FMT[:1] + "".join(  # noqa: E731
        c for c in _fmt_prefix(field)))
    assert off("raw0") == raw and off("fus_mode") == fm and off("speed_mps") == sp and off("imu_count") == ic


def _fmt_prefix(field):
    """Formato struct de los campos anteriores a `field` (sin alineacion: struct '<')."""
    import re
    toks = re.findall(r"(\d*)([A-Za-z])", wire.POSE_FMT[1:])
    out, i = [], 0
    for cnt, ch in toks:
        for _ in range(int(cnt or 1)):
            if wire.POSE_FIELDS[i] == field:
                return out
            out.append(ch)
            i += 1
    return out


def test_parser_resync_and_errors():
    good = wire.pack(wire.T_EVENT, b'{"kind":"A","detail":"b"}', 5)
    p = wire.Parser()
    msgs = list(p.feed(b"\x00\x01garbage" + good + good[:7]))
    msgs += list(p.feed(good[7:]))
    assert len(msgs) == 2 and msgs[0].mono_ns == 5 and p.errors >= 1


def test_end_to_end_recording_and_report(selftest_bin, tmp_path):
    h, proc = run_session(selftest_bin, tmp_path, secs=9)
    time.sleep(8.5)
    st = h.state
    assert st.tel_connected and st.img_connected
    assert st.clock.offset_ns is not None
    assert st.parse_errors == 0
    assert len(st.episodes) == 1                 # la perdida sintetica de 6.0 a 7.5 s
    assert h.state.counters.get("handler_errors", 0) == 0
    d = finish(h, proc)
    # el cierre es limpio y el contenido es completo y coherente
    args = type("A", (), {"session": str(d), "pre": 3.0, "post": 3.0, "no_sheets": False})
    assert report.inspect(Path(d), strict=False) == 0
    S = report.Session(Path(d))
    kinds = {e["kind"] for e in S.events}
    assert {"TRACK_LOST", "TRACK_OK", "PREROLL", "HELLO"} <= kinds
    assert len(S.pose["t_done_ns"]) > 300 and len(S.imu["mono_ns"]) > 3000
    # pre-roll: los cuadros saltados por el diezmado llegan marcados y rellenan el hueco previo a la perdida
    assert (S.st_idx["flags"].astype(int) & wire.F_PREROLL).sum() > 3
    assert report.main(args) == 0
    rep = json.loads((Path(d) / "report" / "report.json").read_text())
    assert len(rep["episodes"]) == 1 and 1.2 < rep["episodes"][0]["duration_s"] < 1.8
    assert rep["episodes"][0]["sheet"] and (Path(d) / "report" / rep["episodes"][0]["sheet"]).exists()


def test_sources_toggle_and_decimation_not_counted_as_loss(selftest_bin, tmp_path):
    h, proc = run_session(selftest_bin, tmp_path, secs=9, name="ctl")
    time.sleep(3.0)
    n0 = h.state.rates["stereo"].hz()
    assert n0 > 0
    assert h.state.image_gaps["stereo"].get("missing_cb", 0) == 0     # diezmado 1/3 no es perdida
    # apagar el estereo desde el Mac: la placa deja de enviarlo
    assert h.send_ctrl({"sources": wire.S_POSE | wire.S_PERF | wire.S_EVENTS})
    time.sleep(2.5)
    assert h.state.rates["stereo"].hz() == 0
    assert h.state.board_enabled & wire.S_STEREO == 0
    assert h.state.rates["pose"].hz() > 10
    # reactivar con otro diezmado
    assert h.send_ctrl({"sources": wire.S_POSE | wire.S_STEREO | wire.S_PERF | wire.S_EVENTS, "stereo_div": 1})
    time.sleep(2.0)
    assert h.state.rates["stereo"].hz() > n0
    finish(h, proc)


def test_replay_matches_recording(selftest_bin, tmp_path):
    h, proc = run_session(selftest_bin, tmp_path, secs=8, name="rp")
    time.sleep(7.5)
    n_live = len(h.state.pose_series)
    d = finish(h, proc)
    h2 = hubmod.Hub("replay", 0, base=tmp_path / "diag", autorec=False, log=lambda s: None)
    rp = hubmod.Replay(h2, Path(d), speed=0)
    rp.start()
    assert rp.done.wait(30)
    assert abs(len(h2.state.pose_series) - n_live) <= 20
    assert len(h2.state.episodes) == 1
    assert h2.state.rgb is not None and h2.state.stereo is not None


def test_disconnect_closes_session(selftest_bin, tmp_path):
    h, proc = run_session(selftest_bin, tmp_path, secs=3, name="dc")
    time.sleep(2.0)
    d = h.state.rec.dir
    proc.wait(timeout=20)
    time.sleep(2.0)
    assert h.state.rec is None                      # una sesion por conexion
    assert json.loads((d / "manifest.json").read_text())["closed"] is True
    h.stop()

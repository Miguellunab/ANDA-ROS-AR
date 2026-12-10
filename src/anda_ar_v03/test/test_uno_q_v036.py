"""Pruebas de la migracion de macOS v0.3.6-rc.1 al Arduino UNO Q (sin gafas ni ROS 2)."""

from __future__ import annotations

import json
import shutil
import socket
import subprocess
import time
from pathlib import Path

import pytest

from anda_ar_v03.direct_runtime import DEFAULT_PROFILE, DirectSpatialRuntime

REPO = Path(__file__).resolve().parents[3]
LAUNCHER = REPO / "scripts" / "anda-unoq"
NATIVE_SRC = REPO / "native" / "anda_linux_ar" / "src" / "anda_ar_linux.cpp"


def _free_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.bind(("127.0.0.1", 0))
        return int(s.getsockname()[1])


def _runtime(**kw) -> DirectSpatialRuntime:
    return DirectSpatialRuntime(
        udp_rx_port=_free_port(), udp_tx_port=_free_port(), ctrl_udp_port=_free_port(),
        status_udp_port=_free_port(), **kw,
    )


def test_perfil_por_defecto_es_v036():
    assert DEFAULT_PROFILE.name == "viture_v036_profile.yaml"
    assert DEFAULT_PROFILE.is_file()


def test_runtime_directo_adopta_estatura_estimador_y_salud():
    rt = _runtime(user_stature_m=1.70, heading_estimator="legacy", tracker_health_enabled=False)
    try:
        assert rt.calib.gait.user_stature_m == pytest.approx(1.70)
        assert rt.calib.gait.physical_eye_height_m == pytest.approx(0.97 * 1.70, abs=0.02)
        assert rt.calib.gait.eye_height_m == pytest.approx(2.15, abs=0.01)
        assert rt.spatial_core.cfg.heading_estimator == "legacy"
        assert rt.spatial_core.cfg.tracker_health_enabled is False
    finally:
        rt.close()


def test_runtime_directo_conmuta_estimador_y_salud_por_control():
    rt = _runtime()
    try:
        antes = rt.spatial_core.cfg.heading_estimator
        rt.handle_control_dict({"cmd": "toggle_heading_estimator"})
        assert rt.spatial_core.cfg.heading_estimator != antes
        rt.handle_control_dict({"cmd": "set_heading_estimator", "estimator": "legacy"})
        assert rt.spatial_core.cfg.heading_estimator == "legacy"
        salud = rt.spatial_core.cfg.tracker_health_enabled
        rt.handle_control_dict({"cmd": "toggle_tracker_health"})
        assert rt.spatial_core.cfg.tracker_health_enabled is (not salud)
    finally:
        rt.close()


def test_sin_tracking_no_hay_lineas_invariante_de_seguridad():
    """Con status != 0 el nucleo no debe emitir lineas (pantalla negra)."""
    rt = _runtime()
    try:
        pose = [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0]
        t0 = time.monotonic()
        for k in range(30):
            rt.ingest_pose_packet({"pose": pose, "mono_ns": time.monotonic_ns(), "gen": 1, "status": 1}, t0 + k * 0.03)
            st = rt.step_once(t0 + k * 0.03)
            assert st.glasses_visible_lines == 0
            assert not st.quads_gl
    finally:
        rt.close()


def test_lanzador_sintaxis_y_flags_v036():
    assert subprocess.run(["bash", "-n", str(LAUNCHER)]).returncode == 0
    texto = LAUNCHER.read_text(encoding="utf-8")
    for flag in ("--estatura", "--estimator", "--salud", "--log-file", "v036/viture_v036_profile.yaml"):
        assert flag in texto
    uso = subprocess.run(["bash", str(LAUNCHER), "--help"], capture_output=True, text=True)
    assert "v0.3.6" in uso.stdout


@pytest.mark.skipif(shutil.which("g++") is None, reason="sin compilador C++")
def test_nativo_mock_compila_y_emite_pose_con_log(tmp_path):
    """Compila el puente sin SDK ni SDL y lo ejecuta en modo sintetico: valida log nativo y paquetes UDP."""
    exe = tmp_path / "anda_ar_linux_mock"
    cc = subprocess.run(
        ["g++", "-std=c++17", "-O1", "-pthread", "-DANDA_NO_VITURE_SDK=1", "-DANDA_NO_SDL=1", str(NATIVE_SRC), "-o", str(exe)],
        capture_output=True, text=True,
    )
    assert cc.returncode == 0, cc.stderr[-800:]
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(("127.0.0.1", 0))
    rx.settimeout(5.0)
    port = rx.getsockname()[1]
    log = tmp_path / "native.log"
    proc = subprocess.Popen(
        [str(exe), "--mock", "--headless", "--duration", "3", "--udp-out-port", str(port),
         "--udp-in-port", str(_free_port()), "--log-file", str(log)],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
    )
    pkts = []
    try:
        while len(pkts) < 20:
            data, _ = rx.recvfrom(8192)
            pkts.append(json.loads(data.decode()))
    finally:
        proc.wait(timeout=15)
        rx.close()
    assert proc.returncode == 0
    p = pkts[-1]
    assert len(p["pose"]) == 7 and len(p["imu_agg"]) == 6 and p["status"] in (0, 1)
    assert "First Carina pose [MOCK]" in log.read_text()

"""Integracion V0.3.6: base comun v0.3.5 (recuperacion nativa Carina, metronomo) + salud del tracker + rumbo robusto v2."""

from __future__ import annotations

import math
from pathlib import Path
import subprocess

import numpy as np
import pytest

from anda_ar_v03.calibration import AndaCalibrationConfig, load_calibration_config, resolve_heights
from anda_ar_v03.spatial_core import SpatialFloorCore

from test_v031_spatial import _ros_ypr_to_gl_pose

REPO = Path(__file__).resolve().parents[3]
PROFILE = REPO / "config" / "v036" / "viture_v036_profile.yaml"
LAUNCHER = REPO / "scripts" / "anda-v036"
DT = 1.0 / 30.0


def test_v036_profile_carries_health_and_robust_heading_keys():
    cfg = load_calibration_config(str(PROFILE))
    sd = cfg.spatial_dev
    assert sd.tracker_health_enabled and sd.floor_follow_enabled
    assert sd.heading_estimator == "gait_cycle" and sd.heading_confirm_s == pytest.approx(0.25)
    assert sd.heading_fast_max_sigma_deg == pytest.approx(20.0)
    assert cfg.gait.eye_height_m == pytest.approx(2.15)


def test_v036_profile_matches_v035_except_robust_additions():
    a = load_calibration_config(str(REPO / "config" / "v035" / "viture_v035_profile.yaml")).to_dict()
    b = load_calibration_config(str(PROFILE)).to_dict()
    diff = {k for k in a["spatial_dev"] if a["spatial_dev"][k] != b["spatial_dev"].get(k)}
    assert diff <= {"heading_confirm_s"}, diff
    assert a["audio_cueing"] == b["audio_cueing"]
    assert a["gait"]["eye_height_m"] == b["gait"]["eye_height_m"]


def test_v036_launcher_is_isolated_and_exposes_new_flags():
    src = LAUNCHER.read_text(encoding="utf-8")
    for token in ("Cache/v036-runtime", "ANDA-V036-Recordings", "config/v036/viture_v036_profile.yaml", "--salud", "--estatura", "tracker_health:=", "user_stature_m:=", "test_tracker_health.py"):
        assert token in src, token
    assert subprocess.run(["bash", "-n", str(LAUNCHER)]).returncode == 0
    assert LAUNCHER.stat().st_mode & 0o111


def test_node_and_launch_keep_native_recovery_contract_and_health():
    node = (REPO / "src/anda_ar_v03/anda_ar_v03/v03_node.py").read_text(encoding="utf-8")
    launch = (REPO / "src/anda_ar_v03/launch/anda_v030.launch.py").read_text(encoding="utf-8")
    assert "imu_6=pkt.get(\"imu\")" in node and "toggle_tracker_health" in node
    assert "tracker_health" in launch and "user_stature_m" in launch
    mm = (REPO / "native/anda_mac_ar/src/anda_ar_v030.mm").read_text(encoding="utf-8")
    assert "trigger_level1_reset" in mm and "trigger_level2_restart" in mm  # recuperacion nativa de AGY intacta


def _core() -> SpatialFloorCore:
    calib = load_calibration_config(str(PROFILE))
    return SpatialFloorCore(calib, auto_calibrate_on_lock=True)


def _walk(core, t, dur, gen=1, yaw=0.0, status=0, base=None, speed=0.35, imu=None):
    x = 0.0 if base is None else float(base[0])
    last = None
    t_end = t + dur
    while t < t_end:
        x += speed * DT
        pos = np.array([x, 0.05 * math.sin(math.pi * t), 1.55]) if base is None else np.array([x, base[1], base[2]])
        core.ingest_gl_pose(_ros_ypr_to_gl_pose(pos, yaw, 55.0), int(t * 1e9), gen, status, t, imu_6=imu or [0, 0, 9.81, 0, 0, 0])
        last = core.step(t)
        t += DT
    return last, t, x


def test_native_recovery_sequence_keeps_calibration_and_blackouts():
    """Secuencia de AGY: heartbeat status=1 con pose congelada, reinicio de Carina y relock con gen+1 en marco nuevo."""
    core = _core()
    st, t, x = _walk(core, 1.0, 12.0)
    assert st.state_code == "ACTIVE_VISIBLE"
    h0 = st.current_height_above_floor_m
    frozen = np.array([x, 0.0, 1.55])
    # latidos nativos: status=1, pose congelada, IMU viva
    st, t, _ = _walk(core, t, 4.0, status=1, base=frozen, speed=0.0)
    assert st.state_code == "TRACKING_LOST" and not st.lines_snapshot
    # relock en marco nuevo (gen 2), origen y yaw distintos
    st, t, _ = _walk(core, t, 0.2, gen=2, yaw=40.0, base=np.array([0.0, 0.0, 1.62]), speed=0.0)
    assert st.state_code == "TRACKING_LOST"  # histeresis: aun no se confia
    st, t, _ = _walk(core, t, 5.0, gen=2, yaw=40.0, base=np.array([0.0, 0.0, 1.62]), speed=0.0)
    assert st.state_code == "ACTIVE_VISIBLE"
    assert st.current_height_above_floor_m == pytest.approx(h0, abs=0.15)  # misma calibracion, sin recalibrar
    assert any(e.kind == "TRACKER_RECOVERED" for e in core.events)


def test_robust_heading_and_health_coexist_in_steady_walk():
    core = _core()
    st, t, x = _walk(core, 1.0, 20.0)
    assert st.tracker_health == "HEALTHY" and st.heading_estimator == "gait_cycle"
    assert st.track_heading_deg == pytest.approx(0.0, abs=8.0)
    assert not any(e.kind == "TRACKER_DEGRADED" for e in core.events)


def test_heights_relation_defaults():
    phys, render = resolve_heights(stature_m=1.70)
    assert phys == pytest.approx(1.65, abs=0.01) and render == pytest.approx(2.15, abs=0.02)


def test_unoq_sdk_epoch_requires_fresh_floor_confirmation():
    core = _core()
    assert core.accept_sdk_epoch(100, 1.0)
    st, t, _ = _walk(core, 1.0, 12.0)
    assert st.state_code == "ACTIVE_VISIBLE"
    assert core.calibrate_standing(t)
    height = core.eye_height_m

    assert core.accept_sdk_epoch(200, t)
    assert not core.accept_sdk_epoch(100, t)
    assert core.pose_buffer.latest is None
    assert core.z_floor_m is None and core.track is None
    assert not core.calibrate_standing(t)

    st, t, _ = _walk(core, t, 5.0, gen=2)
    assert core.eye_height_m == height
    assert core.floor_calib_state == "UNSET"
    assert core.z_floor_m is None and not st.quads_gl
    assert not core.calibrate_standing(t + 0.2)
    assert core.accept_sdk_epoch(200, t)
    assert core.calibrate_standing(t)
    assert core.floor_calib_state == "CALIBRATED_STANDING"
    st, _, _ = _walk(core, t, 3.0, gen=2)
    assert st.state_code == "ACTIVE_VISIBLE"

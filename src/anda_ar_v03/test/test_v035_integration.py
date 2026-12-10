"""Pruebas de integracion y regresion de la base comun ANDA V0.3.5 Preview."""

from __future__ import annotations

import math
from pathlib import Path
import subprocess

import numpy as np

from anda_ar_v03.calibration import load_calibration_config
from anda_ar_v03.spatial_core import SpatialFloorCore


REPO_ROOT = Path(__file__).resolve().parents[3]
V035_PROFILE = REPO_ROOT / "config" / "v035" / "viture_v035_profile.yaml"


def _ros_ypr_to_gl_pose(pos_ros: np.ndarray, yaw_deg: float, pitch_deg: float) -> list[float]:
    cy = math.cos(math.radians(yaw_deg) * 0.5)
    sy = math.sin(math.radians(yaw_deg) * 0.5)
    cp = math.cos(math.radians(pitch_deg) * 0.5)
    sp = math.sin(math.radians(pitch_deg) * 0.5)
    qw = cy * cp
    qx = -sy * sp
    qy = cy * sp
    qz = sy * cp
    r00 = 1.0 - 2.0 * (qy * qy + qz * qz)
    r10 = 2.0 * (qx * qy + qz * qw)
    r20 = 2.0 * (qx * qz - qy * qw)
    r01 = 2.0 * (qx * qy - qz * qw)
    r11 = 1.0 - 2.0 * (qx * qx + qz * qz)
    r21 = 2.0 * (qy * qz + qx * qw)
    r02 = 2.0 * (qx * qz + qy * qw)
    r12 = 2.0 * (qy * qz - qx * qw)
    r22 = 1.0 - 2.0 * (qx * qx + qy * qy)
    r_ros = np.array([[r00, r01, r02], [r10, r11, r12], [r20, r21, r22]], dtype=np.float64)
    c_rg = np.array([[0.0, 0.0, -1.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0]], dtype=np.float64)
    c_bc = np.array([[0.0, 0.0, -1.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0]], dtype=np.float64)
    r_gl = c_rg.T @ r_ros @ c_bc
    p_gl = c_rg.T @ np.asarray(pos_ros, dtype=np.float64)
    tr = r_gl[0, 0] + r_gl[1, 1] + r_gl[2, 2]
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (r_gl[2, 1] - r_gl[1, 2]) / s
        y = (r_gl[0, 2] - r_gl[2, 0]) / s
        z = (r_gl[1, 0] - r_gl[0, 1]) / s
    elif r_gl[0, 0] > r_gl[1, 1] and r_gl[0, 0] > r_gl[2, 2]:
        s = math.sqrt(1.0 + r_gl[0, 0] - r_gl[1, 1] - r_gl[2, 2]) * 2.0
        w = (r_gl[2, 1] - r_gl[1, 2]) / s
        x = 0.25 * s
        y = (r_gl[0, 1] + r_gl[1, 0]) / s
        z = (r_gl[0, 2] + r_gl[2, 0]) / s
    elif r_gl[1, 1] > r_gl[2, 2]:
        s = math.sqrt(1.0 + r_gl[1, 1] - r_gl[0, 0] - r_gl[2, 2]) * 2.0
        w = (r_gl[0, 2] - r_gl[2, 0]) / s
        x = (r_gl[0, 1] + r_gl[1, 0]) / s
        y = 0.25 * s
        z = (r_gl[1, 2] + r_gl[2, 1]) / s
    else:
        s = math.sqrt(1.0 + r_gl[2, 2] - r_gl[0, 0] - r_gl[1, 1]) * 2.0
        w = (r_gl[1, 0] - r_gl[0, 1]) / s
        x = (r_gl[0, 2] + r_gl[2, 0]) / s
        y = (r_gl[1, 2] + r_gl[2, 1]) / s
        z = 0.25 * s
    return [float(p_gl[0]), float(p_gl[1]), float(p_gl[2]), float(w), float(x), float(y), float(z)]


def test_v035_profile_unifies_spatial_robust_heading_and_adaptive_audio():
    assert V035_PROFILE.is_file()
    calib = load_calibration_config(V035_PROFILE)
    assert calib.spatial_dev.heading_estimator == "gait_cycle"
    assert calib.spatial_dev.heading_mode == "hybrid_preview"
    assert calib.spatial_dev.near_proximity_enabled is True
    assert calib.spatial_dev.motion_filter_rate_mode == "adaptive"
    assert calib.audio_cueing.enabled_on_start is True
    assert calib.audio_cueing.cue_mode == "adaptive"
    assert calib.audio_cueing.bpm == 80.0


def test_v035_launcher_syntax_and_integrated_flags():
    launcher = REPO_ROOT / "scripts" / "anda-v035"
    assert launcher.is_file()
    txt = launcher.read_text(encoding="utf-8")
    for token in (
        "--log-file",
        "--estimator",
        "--cue-mode",
        "ui_mode:='v034'",
        "test_v035_integration.py",
        "test_robust_walking_heading.py",
        "Cache/v035-runtime",
        "ANDA-V035-Recordings",
        "ANDA-V035-Preview.zip",
    ):
        assert token in txt
    res = subprocess.run(["bash", "-n", str(launcher)], capture_output=True, text=True, check=False)
    assert res.returncode == 0, res.stderr


def test_carina_recovery_and_ros2_dynamic_param_guards_preserved():
    native_mm = REPO_ROOT / "native" / "anda_mac_ar" / "src" / "anda_ar_v030.mm"
    mm_txt = native_mm.read_text(encoding="utf-8")
    for token in (
        "trigger_level1_reset",
        "trigger_level2_restart",
        "VIO Divergence Guard",
        "sdk_log_hook",
        "--log-file",
    ):
        assert token in mm_txt

    launch_py = REPO_ROOT / "src" / "anda_ar_v03" / "launch" / "anda_v030.launch.py"
    launch_txt = launch_py.read_text(encoding="utf-8")
    assert "ParameterValue" in launch_txt
    for param in ("down_gaze_enabled", "near_proximity_enabled", "audio_enabled", "visual_enabled"):
        assert f'ParameterValue(LaunchConfiguration("{param}"), value_type=str)' in launch_txt

    node_py = REPO_ROOT / "src" / "anda_ar_v03" / "anda_ar_v03" / "v03_node.py"
    node_txt = node_py.read_text(encoding="utf-8")
    assert "ParameterDescriptor(dynamic_typing=True)" in node_txt


def test_v035_integrated_tracking_loss_recovery_and_estimator_toggle():
    calib = load_calibration_config(V035_PROFILE)
    core = SpatialFloorCore(calib, auto_calibrate_on_lock=True)
    core.ingest_rgb_frame(np.full((360, 640, 3), 45, dtype=np.uint8), 1_000_000_000)

    # 1) Bloqueo inicial 6DoF con rumbo robusto activo
    for i in range(6):
        t = 1.0 + i * 0.033
        core.ingest_gl_pose(_ros_ypr_to_gl_pose(np.array([0.0, 0.0, 2.15]), 0.0, 52.0), int(t * 1e9), 1, 0, t)
        st_ok = core.step(t)
    assert st_ok.pose_status == 0
    assert st_ok.heading_estimator == "gait_cycle"
    assert st_ok.world_lines > 0
    assert st_ok.glasses_visible_lines > 0

    # 2) Perdida de tracking (status=1) -> invariante de seguridad: 0 lineas visibles
    t_lost = 1.5
    core.ingest_gl_pose(_ros_ypr_to_gl_pose(np.array([0.0, 0.0, 2.15]), 0.0, 52.0), int(t_lost * 1e9), 1, 1, t_lost)
    st_lost = core.step(t_lost)
    assert st_lost.pose_status == 1
    assert st_lost.glasses_visible_lines == 0
    assert st_lost.quads_gl == []

    # 3) Recuperacion de Carina con nuevo recenter_gen=2 -> reanclaje y toggle [E]
    # V0.3.6: la guarda de salud exige ~1.2 s de pose limpia tras el relock antes de volver a mostrar lineas
    # (en ese lapso se mantiene negro); la recuperacion es la misma pero con histeresis.
    t_rec = 2.0
    core.ingest_gl_pose(_ros_ypr_to_gl_pose(np.array([0.1, 0.0, 2.15]), 0.0, 52.0), int(t_rec * 1e9), 2, 0, t_rec)
    st_rec = core.step(t_rec)
    assert st_rec.pose_status == 0 and st_rec.glasses_visible_lines == 0
    for k in range(1, 60):
        t_rec = 2.0 + k * 0.033
        core.ingest_gl_pose(_ros_ypr_to_gl_pose(np.array([0.1, 0.0, 2.15]), 0.0, 52.0), int(t_rec * 1e9), 2, 0, t_rec)
        st_rec = core.step(t_rec)
    assert st_rec.pose_status == 0
    assert st_rec.recenter_gen == 2
    assert st_rec.world_lines > 0
    assert st_rec.glasses_visible_lines > 0

    assert core.toggle_heading_estimator(t_rec + 0.1) == "legacy"
    st_leg = core.step(t_rec + 0.1)
    assert st_leg.heading_estimator == "legacy"
    assert core.toggle_heading_estimator(t_rec + 0.2) == "gait_cycle"

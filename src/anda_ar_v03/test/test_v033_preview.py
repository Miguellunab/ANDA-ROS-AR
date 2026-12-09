"""Pruebas unitarias e invariantes para ANDA V0.3.3 Preview."""

from __future__ import annotations

import math
from pathlib import Path
import shutil

import numpy as np

from anda_ar_v03.calibration import load_calibration_config, save_calibration_config
from anda_ar_v03.dev_dashboard import compose_v033_dashboard, get_v033_button_rects
from anda_ar_v03.motion_filter import CausalBiquad, R_IMU_TO_GLASSES_BODY, RealtimeMotionFilter
from anda_ar_v03.pose_buffer import gl_pose_to_ros, head_forward_xy_from_quat
from anda_ar_v03.session_io import SessionPlayer, SessionRecorder
from anda_ar_v03.spatial_core import SpatialFloorCore


REPO_ROOT = Path(__file__).resolve().parents[3]
V033_PROFILE = REPO_ROOT / "config" / "v033" / "viture_v033_profile.yaml"


def _ros_ypr_to_gl_pose(pos_ros: np.ndarray, yaw_deg: float, pitch_deg: float, roll_deg: float = 0.0) -> list[float]:
    cy = math.cos(math.radians(yaw_deg) * 0.5)
    sy = math.sin(math.radians(yaw_deg) * 0.5)
    cp = math.cos(math.radians(pitch_deg) * 0.5)
    sp = math.sin(math.radians(pitch_deg) * 0.5)
    cr = math.cos(math.radians(roll_deg) * 0.5)
    sr = math.sin(math.radians(roll_deg) * 0.5)

    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return [float(-pos_ros[1]), float(pos_ros[2]), float(-pos_ros[0]), float(w), float(-y), float(z), float(-x)]


def _imu_acc_for_world_az(quat_ros_xyzw: np.ndarray, az_world_extra: float) -> np.ndarray:
    from anda_ar_v03.pose_buffer import quat_xyzw_to_rotmat

    r_wg = quat_xyzw_to_rotmat(quat_ros_xyzw)
    acc_world = np.array([0.0, 0.0, 9.72 + float(az_world_extra)], dtype=np.float64)
    acc_body = r_wg.T @ acc_world
    return R_IMU_TO_GLASSES_BODY.T @ acc_body


def _biquad_gain(bq: CausalBiquad, fs_run: float, f_hz: float) -> float:
    w = 2.0 * math.pi * f_hz / fs_run
    z_inv = complex(math.cos(w), -math.sin(w))
    num = bq.b0 + bq.b1 * z_inv + bq.b2 * (z_inv ** 2)
    den = 1.0 + bq.a1 * z_inv + bq.a2 * (z_inv ** 2)
    return float(abs(num / den))


def test_v033_profile_defaults_preserve_calibration_and_features():
    calib = load_calibration_config(V033_PROFILE)
    assert abs(calib.gait.eye_height_m - 2.15) < 1e-4
    assert calib.gait.eye_height_calibrated is True
    assert calib.spatial_dev.heading_mode == "hybrid_preview"
    assert calib.spatial_dev.progressive_transition is True
    assert calib.spatial_dev.near_proximity_enabled is True
    assert abs(calib.spatial_dev.near_min_dist_m - 0.12) < 1e-4
    assert calib.spatial_dev.down_gaze_enabled is True
    assert calib.spatial_dev.glasses_clean_mode is True
    assert calib.spatial_dev.motion_filter_rate_mode == "adaptive"
    assert abs(calib.spatial_dev.motion_filter_fs_hz - 30.303) < 1e-3


def test_causal_motion_filter_30_3hz_adaptation_and_legacy_comparison():
    bq_leg = CausalBiquad(fs=60.0, f_lo=0.85, f_hi=3.0)
    bq_adp = CausalBiquad(fs=30.303, f_lo=0.85, f_hi=3.0)
    g_leg_18 = _biquad_gain(bq_leg, 30.303, 1.8)
    g_adp_18 = _biquad_gain(bq_adp, 30.303, 1.8)
    assert g_leg_18 < 0.65
    assert g_adp_18 > 0.95

    # Incluso arrancando en 60 Hz, en modo adaptive converge automaticamente a ~30.3 Hz
    flt_adp = RealtimeMotionFilter(biquad_fs_hz=60.0, rate_mode="adaptive")
    flt_leg = RealtimeMotionFilter(biquad_fs_hz=60.0, rate_mode="legacy_60hz")
    dt = 0.033

    # 1. Rechazo de arco cervical a 30.3 Hz
    walk_neck = 0
    for i in range(70):
        t = 1.0 + i * dt
        yaw_deg = 65.0 * math.sin(2.0 * math.pi * 0.7 * (i * dt))
        yaw_rad = math.radians(yaw_deg)
        pos = np.array([0.13 * math.cos(yaw_rad), 0.13 * math.sin(yaw_rad), 2.15])
        _, q_ros = gl_pose_to_ros(_ros_ypr_to_gl_pose(pos, yaw_deg, 48.0))
        hf = head_forward_xy_from_quat(q_ros)
        acc = _imu_acc_for_world_az(q_ros, 0.0)
        flt_adp.ingest_imu_agg(acc, gyr_rms=abs(math.radians(65.0) * 2.0 * math.pi * 0.7), jerk_max=40.0, n_samples=33, now_s=t)
        est = flt_adp.update(pos[:2], q_ros, hf, t)
        if est.is_walking:
            walk_neck += 1
    assert walk_neck == 0
    assert abs(est.effective_hz - (1.0 / dt)) < 1.5
    assert abs(est.biquad_fs_hz - (1.0 / dt)) < 2.5

    # 2. Caminata a 1.8 Hz a 30.3 Hz: adaptive recupera az_rms frente a legacy_60hz
    flt_adp.reset()
    flt_leg.reset()
    flt_adp.set_rate_mode("adaptive", fs_hz=30.303)
    az_adp = []
    az_leg = []
    for i in range(70):
        t = 5.0 + i * dt
        pos = np.array([i * dt * 0.60, 0.0, 2.15])
        _, q_ros = gl_pose_to_ros(_ros_ypr_to_gl_pose(pos, 0.0, 48.0))
        hf = head_forward_xy_from_quat(q_ros)
        az_step = 1.4 * math.sin(2.0 * math.pi * 1.8 * (i * dt))
        acc = _imu_acc_for_world_az(q_ros, az_step)
        flt_adp.ingest_imu_agg(acc, gyr_rms=0.10, jerk_max=90.0, n_samples=33, now_s=t)
        flt_leg.ingest_imu_agg(acc, gyr_rms=0.10, jerk_max=90.0, n_samples=33, now_s=t)
        ea = flt_adp.update(pos[:2], q_ros, hf, t)
        el = flt_leg.update(pos[:2], q_ros, hf, t)
        if i >= 25:
            az_adp.append(ea.az_rms)
            az_leg.append(el.az_rms)
    assert float(np.median(az_adp)) > float(np.median(az_leg)) * 1.45


def test_v033_live_tuning_and_yaml_persistence(tmp_path: Path):
    dst = tmp_path / "v033_profile.yaml"
    shutil.copyfile(V033_PROFILE, dst)

    calib = load_calibration_config(dst)
    core = SpatialFloorCore(calib, auto_calibrate_on_lock=True)
    core.ingest_gl_pose(_ros_ypr_to_gl_pose(np.array([0.0, 0.0, 2.15]), 0.0, 72.0), 1_000_000_000, 1, 0, 1.0)
    core.step(1.0)

    assert core.toggle_stable_hybrid(1.05) == "move_aligned"
    assert core.toggle_stable_hybrid(1.10) == "hybrid_preview"
    assert core.toggle_near_proximity(1.15) is False
    assert abs(core.set_min_dist_m(0.32, 1.20) - 0.32) < 1e-6
    assert core.toggle_near_proximity(1.25) is True
    assert abs(core.set_min_dist_m(0.16, 1.30) - 0.16) < 1e-6

    assert abs(core.set_down_gaze_enter_deg(44.0, 1.35) - 44.0) < 1e-6
    assert abs(core.set_down_gaze_exit_deg(37.0, 1.40) - 37.0) < 1e-6
    # Mantiene histéresis mínima de 2 deg
    assert abs(core.set_down_gaze_exit_deg(43.5, 1.45) - 42.0) < 1e-6

    assert core.toggle_motion_filter_mode(1.50) == "legacy_60hz"
    assert abs(core.motion_filter._biquad.fs - 60.0) < 1e-6
    assert core.toggle_motion_filter_mode(1.55) == "adaptive"
    assert abs(core.motion_filter._biquad.fs - 30.303) < 0.05

    save_calibration_config(core.calib)
    reloaded = load_calibration_config(dst)
    assert reloaded.spatial_dev.heading_mode == "hybrid_preview"
    assert reloaded.spatial_dev.near_proximity_enabled is True
    assert abs(reloaded.spatial_dev.near_min_dist_m - 0.16) < 1e-4
    assert abs(reloaded.spatial_dev.start_dist_m - 0.32) < 1e-4
    assert abs(reloaded.spatial_dev.down_gaze_enter_deg - 44.0) < 1e-4
    assert abs(reloaded.spatial_dev.down_gaze_exit_deg - 42.0) < 1e-4
    assert reloaded.spatial_dev.motion_filter_rate_mode == "adaptive"


def test_v033_session_recorder_states_incidents_and_dashboard(tmp_path: Path):
    calib = load_calibration_config(V033_PROFILE)
    core = SpatialFloorCore(calib, auto_calibrate_on_lock=True)
    core.ingest_rgb_frame(np.zeros((360, 640, 3), dtype=np.uint8), 1_000_000_000)

    rec_dir = tmp_path / "session_test"
    rec = SessionRecorder(rec_dir, meta={"version": "0.3.3-preview", "calibration": calib.to_dict()})
    rec.write_event(1_000_000_000, "PARAMS_SNAPSHOT", {"param_rev": 0})

    p_gl = _ros_ypr_to_gl_pose(np.array([0.0, 0.0, 2.15]), 0.0, 64.0)
    core.ingest_gl_pose(p_gl, 1_000_000_000, 1, 0, 1.0)
    st = core.step(1.0)
    drained = core.drain_logged_events()
    assert len(drained) >= 1
    assert core.drain_logged_events() == []

    for ev in drained:
        rec.write_event(1_000_000_000, f"CORE_{ev.kind}", {"detail": ev.detail})
    rec.write_state(
        {
            "mono_ns": 1_000_000_000,
            "state_code": st.state_code,
            "motion_state": st.motion_state,
            "heading_mode": st.heading_mode,
            "cues": [{"id": ln.line_id, "d": round(ln.dist_along_track_m, 3)} for ln in st.lines_snapshot],
        }
    )
    rec.write_event(1_050_000_000, "USER_INCIDENT_MARK", {"mark_id": 1, "state_code": st.state_code})
    summary = rec.close()
    assert summary["states"] == 1
    assert summary["incident_marks"] == 1

    player = SessionPlayer(rec_dir)
    assert len(player.states) == 1
    assert any(ev["type"] == "USER_INCIDENT_MARK" for ev in player.events)

    img = compose_v033_dashboard(
        core,
        st,
        recording=True,
        selected_param="min_dist",
        save_toast="INCIDENCIA #1 MARCADA",
        highlight_projection_area=True,
        incident_count=1,
    )
    assert img.shape == (760, 1280, 3)

    rects = get_v033_button_rects()
    assert len(rects) == 10 * 3 + 8
    for (x0, y0, x1, y1), payload, _ in rects:
        assert 0 <= x0 < x1 <= 1280
        assert 0 <= y0 < y1 <= 760
        assert "cmd" in payload

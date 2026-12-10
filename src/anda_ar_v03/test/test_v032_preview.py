"""Pruebas unitarias e invariantes para ANDA V0.3.2 Preview."""

from __future__ import annotations

import math
from pathlib import Path
import shutil

import numpy as np

from anda_ar_v03.calibration import load_calibration_config, save_calibration_config
from anda_ar_v03.dev_dashboard import compose_preview_dashboard, get_preview_button_rects
from anda_ar_v03.motion_filter import R_IMU_TO_GLASSES_BODY, RealtimeMotionFilter
from anda_ar_v03.pose_buffer import gl_pose_to_ros, head_forward_xy_from_quat
from anda_ar_v03.spatial_core import SpatialFloorCore


REPO_ROOT = Path(__file__).resolve().parents[3]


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


def test_realtime_motion_filter_neck_rejection_walking_and_handling():
    flt = RealtimeMotionFilter()
    dt = 1.0 / 60.0

    # 1. Giro rápido de cabeza en reposo (arco cervical r=0.13 m) -> NO debe marcar marcha
    walk_ticks = 0
    for i in range(120):  # 2.0 s
        t = 1.0 + i * dt
        yaw_deg = 65.0 * math.sin(2.0 * math.pi * 0.7 * (i * dt))
        yaw_rad = math.radians(yaw_deg)
        pos = np.array([0.13 * math.cos(yaw_rad), 0.13 * math.sin(yaw_rad), 2.15])
        pose_gl = _ros_ypr_to_gl_pose(pos, yaw_deg, 48.0)
        _, q_ros = gl_pose_to_ros(pose_gl)
        hf = head_forward_xy_from_quat(q_ros)
        acc_imu = _imu_acc_for_world_az(q_ros, 0.0)
        flt.ingest_imu_agg(acc_imu, gyr_rms=abs(math.radians(65.0) * 2.0 * math.pi * 0.7), jerk_max=45.0, n_samples=16, now_s=t)
        est = flt.update(pos[:2], q_ros, hf, t)
        if est.is_walking:
            walk_ticks += 1
    assert walk_ticks == 0, f"Falsa marcha en arco cervical: {walk_ticks}"

    # 2. Caminata real con oscilación vertical de pasos -> WALKING
    flt.reset()
    walk_ticks = 0
    for i in range(120):
        t = 5.0 + i * dt
        pos = np.array([i * dt * 0.65, 0.0, 2.15])
        pose_gl = _ros_ypr_to_gl_pose(pos, 0.0, 48.0)
        _, q_ros = gl_pose_to_ros(pose_gl)
        hf = head_forward_xy_from_quat(q_ros)
        az_step = 1.6 * math.sin(2.0 * math.pi * 1.8 * (i * dt))
        acc_imu = _imu_acc_for_world_az(q_ros, az_step)
        flt.ingest_imu_agg(acc_imu, gyr_rms=0.12, jerk_max=110.0, n_samples=16, now_s=t)
        est = flt.update(pos[:2], q_ros, hf, t)
        if i > 35 and est.is_walking:
            walk_ticks += 1
    assert walk_ticks >= 50

    # 3. Acomodo manual de gafas (jerk_max > 850 m/s3) -> HANDLING
    for k in range(8):
        t = 7.5 + k * dt
        pos = np.array([1.3, 0.0, 2.15])
        pose_gl = _ros_ypr_to_gl_pose(pos, 0.0, 50.0)
        _, q_ros = gl_pose_to_ros(pose_gl)
        hf = head_forward_xy_from_quat(q_ros)
        acc_imu = _imu_acc_for_world_az(q_ros, 0.0)
        flt.ingest_imu_agg(acc_imu, gyr_rms=0.8, jerk_max=1750.0, n_samples=16, now_s=t)
        est = flt.update(pos[:2], q_ros, hf, t)
    assert est.is_handling is True
    assert est.state == "HANDLING"

    # 4. Fallback sin IMU
    flt_no_imu = RealtimeMotionFilter()
    for i in range(30):
        t = 1.0 + i * 0.05
        pos = np.array([i * 0.03, 0.0, 2.15])
        pose_gl = _ros_ypr_to_gl_pose(pos, 0.0, 45.0)
        _, q_ros = gl_pose_to_ros(pose_gl)
        est_fb = flt_no_imu.update(pos[:2], q_ros, head_forward_xy_from_quat(q_ros), t)
    assert est_fb.imu_active is False
    assert est_fb.is_walking is True


def test_down_gaze_gate_hysteresis_and_spatial_preservation():
    profile_path = REPO_ROOT / "config" / "v032" / "viture_preview_profile.yaml"
    calib = load_calibration_config(profile_path)
    assert abs(calib.gait.eye_height_m - 2.15) < 1e-4
    assert calib.gait.eye_height_calibrated is True
    assert abs(calib.spatial_dev.step_spacing_m - 0.42) < 1e-4
    assert abs(calib.spatial_dev.line_length_m - 0.45) < 1e-4
    assert abs(calib.spatial_dev.thickness_cm - 1.5) < 1e-4
    assert calib.spatial_dev.down_gaze_enabled is True
    assert calib.spatial_dev.glasses_clean_mode is True

    core = SpatialFloorCore(calib, auto_calibrate_on_lock=True)

    # Mirando al frente (pitch = 15 deg < 42 deg) -> gafas limpias, mundo preservado
    t = 1.0
    core.ingest_gl_pose(_ros_ypr_to_gl_pose(np.array([0.0, 0.0, 2.15]), 0.0, 15.0), int(t * 1e9), 1, 0, t)
    st_fwd = core.step(t)
    assert st_fwd.state_code == "ACTIVE_GAZE_HIDDEN"
    assert st_fwd.quads_gl == []
    assert st_fwd.glasses_visible_lines == 0
    assert st_fwd.world_lines >= 6
    ref_world = {ln.line_id: ln.center_xy.copy() for ln in st_fwd.lines_snapshot}

    # Caminar 0.85 m mirando al frente -> siguen ocultas pero filas vivas mantienen 0.0 mm deriva
    for i in range(1, 20):
        t = 1.0 + i * 0.05
        pos = np.array([i * 0.045, 0.0, 2.15])
        core.ingest_gl_pose(_ros_ypr_to_gl_pose(pos, 0.0, 20.0), int(t * 1e9), 1, 0, t)
        st_walk_fwd = core.step(t)
        assert st_walk_fwd.state_code == "ACTIVE_GAZE_HIDDEN"
        assert st_walk_fwd.quads_gl == []
        for ln in st_walk_fwd.lines_snapshot:
            if ln.line_id in ref_world:
                assert np.linalg.norm(ln.center_xy - ref_world[ln.line_id]) < 1e-9

    # Bajar la mirada (pitch = 48 deg >= 42 deg) -> reaparecen gradualmente sin perder anclaje
    pos_now = np.array([19 * 0.045, 0.0, 2.15])
    for k in range(10):
        t += 0.04
        core.ingest_gl_pose(_ros_ypr_to_gl_pose(pos_now, 0.0, 48.0), int(t * 1e9), 1, 0, t)
        st_down = core.step(t)
    assert st_down.gaze_down_active is True
    assert st_down.gaze_opacity >= 0.99
    assert st_down.state_code == "ACTIVE_VISIBLE"
    assert len(st_down.quads_gl) == st_down.world_lines
    for ln in st_down.lines_snapshot:
        if ln.line_id in ref_world:
            assert np.linalg.norm(ln.center_xy - ref_world[ln.line_id]) < 1e-9

    # Histéresis: subir levemente a 39 deg (> 36 deg exit) -> se mantiene visible
    t += 0.04
    core.ingest_gl_pose(_ros_ypr_to_gl_pose(pos_now, 0.0, 39.0), int(t * 1e9), 1, 0, t)
    st_hyst = core.step(t)
    assert st_hyst.gaze_down_active is True
    assert st_hyst.state_code == "ACTIVE_VISIBLE"

    # Mirar al frente (pitch = 26 deg <= 36 deg) -> se oculta tras la rampa
    for _ in range(10):
        t += 0.04
        core.ingest_gl_pose(_ros_ypr_to_gl_pose(pos_now, 0.0, 26.0), int(t * 1e9), 1, 0, t)
        st_exit = core.step(t)
    assert st_exit.gaze_down_active is False
    assert st_exit.state_code == "ACTIVE_GAZE_HIDDEN"
    assert st_exit.quads_gl == []


def test_live_parameter_tuning_and_yaml_persistence(tmp_path: Path):
    backup_yaml = REPO_ROOT / "config" / "v030" / "viture_calibration.v031_user_backup.yaml"
    assert backup_yaml.is_file()
    backup_cfg = load_calibration_config(backup_yaml)
    assert abs(backup_cfg.gait.eye_height_m - 2.15) < 1e-4

    dst = tmp_path / "profile.yaml"
    shutil.copyfile(REPO_ROOT / "config" / "v032" / "viture_preview_profile.yaml", dst)

    calib = load_calibration_config(dst)
    core = SpatialFloorCore(calib, auto_calibrate_on_lock=True)
    core.ingest_gl_pose(_ros_ypr_to_gl_pose(np.array([0.0, 0.0, 2.15]), 0.0, 50.0), 1_000_000_000, 1, 0, 1.0)
    core.step(1.0)

    core.set_line_spacing(0.38, 1.1)
    core.set_line_length(0.50, 1.1)
    core.set_line_thickness_cm(1.2, 1.1)
    core.set_max_lines(16, 1.1)
    core.set_down_gaze_enter_deg(45.0, 1.1)
    core.adjust_floor_height(0.05, 1.1)

    saved_path = save_calibration_config(core.calib)
    assert saved_path == dst

    reloaded = load_calibration_config(dst)
    assert abs(reloaded.spatial_dev.step_spacing_m - 0.38) < 1e-4
    assert abs(reloaded.spatial_dev.line_length_m - 0.50) < 1e-4
    assert abs(reloaded.spatial_dev.thickness_cm - 1.2) < 1e-4
    assert reloaded.spatial_dev.max_lines == 16
    assert abs(reloaded.spatial_dev.down_gaze_enter_deg - 45.0) < 1e-4
    assert abs(reloaded.spatial_dev.down_gaze_exit_deg - 39.0) < 1e-4
    assert abs(reloaded.gait.eye_height_m - 2.20) < 1e-4


def test_heading_modes_stable_vs_hybrid_anticipation_vs_locked():
    profile_path = REPO_ROOT / "config" / "v032" / "viture_preview_profile.yaml"

    # 1. Modo Estable (move_aligned): mirar sostenido en pausa NO cambia la pista
    calib_stable = load_calibration_config(profile_path)
    calib_stable.spatial_dev.heading_mode = "move_aligned"
    core_st = SpatialFloorCore(calib_stable, auto_calibrate_on_lock=True)
    for i in range(40):
        t = 1.0 + i * 0.05
        yaw = 0.0 if i < 5 else 55.0
        core_st.ingest_gl_pose(_ros_ypr_to_gl_pose(np.array([0.0, 0.0, 2.15]), yaw, 50.0), int(t * 1e9), 1, 0, t)
        st = core_st.step(t)
    assert abs(st.track_heading_deg) < 1e-3

    # 2. Modo Experimental (hybrid_preview):
    calib_hyb = load_calibration_config(profile_path)
    calib_hyb.spatial_dev.heading_mode = "hybrid_preview"
    core_hb = SpatialFloorCore(calib_hyb, auto_calibrate_on_lock=True)
    # Caminar hacia +X mirando a +45 deg -> pista sigue en 0 deg (movimiento domina)
    for i in range(25):
        t = 1.0 + i * 0.05
        pos = np.array([i * 0.03, 0.0, 2.15])
        core_hb.ingest_gl_pose(_ros_ypr_to_gl_pose(pos, 45.0, 50.0), int(t * 1e9), 1, 0, t)
        st_w = core_hb.step(t)
    assert st_w.is_moving is True
    assert abs(st_w.track_heading_deg) < 5.0

    # Detenerse y mirar brevemente (0.25 s) -> NO debe anticipar todavía
    pos_stop = np.array([24 * 0.03, 0.0, 2.15])
    for i in range(15):
        t = 2.25 + i * 0.05
        yaw = 55.0 if i >= 10 else 0.0
        core_hb.ingest_gl_pose(_ros_ypr_to_gl_pose(pos_stop, yaw, 50.0), int(t * 1e9), 1, 0, t)
        st_brief = core_hb.step(t)
    assert abs(st_brief.track_heading_deg) < 5.0

    # Sostener mirada quieta a +55 deg durante >0.65 s en pausa -> anticipa giro!
    for i in range(25):
        t = 3.0 + i * 0.05
        core_hb.ingest_gl_pose(_ros_ypr_to_gl_pose(pos_stop, 55.0, 50.0), int(t * 1e9), 1, 0, t)
        st_ant = core_hb.step(t)
    assert abs(st_ant.track_heading_deg - 55.0) < 5.0
    assert any(ev.kind == "TRACK_ANTICIPATED_GAZE" for ev in core_hb.events)


def test_preview_dashboard_and_button_rects():
    profile_path = REPO_ROOT / "config" / "v032" / "viture_preview_profile.yaml"
    calib = load_calibration_config(profile_path)
    calib.spatial_dev.heading_mode = "hybrid_preview"
    core = SpatialFloorCore(calib, auto_calibrate_on_lock=True)
    core.ingest_rgb_frame(np.zeros((360, 640, 3), dtype=np.uint8), 1_000_000_000)

    # Oculto al frente
    core.ingest_gl_pose(_ros_ypr_to_gl_pose(np.array([0.0, 0.0, 2.15]), 0.0, 15.0), 1_000_000_000, 1, 0, 1.0)
    st_hid = core.step(1.0)
    img1 = compose_preview_dashboard(core, st_hid, recording=False, selected_param="spacing", save_toast="GUARDADO OK")
    assert img1.shape == (680, 1280, 3)

    # Visible mirando abajo
    core.ingest_gl_pose(_ros_ypr_to_gl_pose(np.array([0.0, 0.0, 2.15]), 0.0, 52.0), 1_500_000_000, 1, 0, 1.5)
    st_vis = core.step(1.5)
    img2 = compose_preview_dashboard(core, st_vis, recording=True, selected_param="thickness")
    assert img2.shape == (680, 1280, 3)

    rects = get_preview_button_rects()
    assert len(rects) == 8 * 3 + 7
    for (x0, y0, x1, y1), payload, _ in rects:
        assert 0 <= x0 < x1 <= 1280
        assert 0 <= y0 < y1 <= 680
        assert "cmd" in payload

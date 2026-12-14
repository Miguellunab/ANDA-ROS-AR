"""Pruebas unitarias e invariantes para ANDA V0.3.2 Progressive Heading Lab."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np

from anda_ar_v03.calibration import load_calibration_config
from anda_ar_v03.dev_dashboard import compose_preview_dashboard
from anda_ar_v03.motion_filter import R_IMU_TO_GLASSES_BODY
from anda_ar_v03.pose_buffer import gl_pose_to_ros, head_forward_xy_from_quat
from anda_ar_v03.spatial_core import SpatialFloorCore, segment_2d_distance

REPO_ROOT = Path(__file__).resolve().parents[3]
EXP_PROFILE = REPO_ROOT / "config" / "v032" / "progressive_heading_exp_profile.yaml"
ORIG_PROFILE = REPO_ROOT / "config" / "v032" / "viture_preview_profile.yaml"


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


def test_progressive_transition_preserves_world_lock_and_avoids_abrupt_wipes():
    calib = load_calibration_config(EXP_PROFILE)
    calib.spatial_dev.heading_mode = "move_aligned"
    calib.spatial_dev.progressive_transition = True
    core = SpatialFloorCore(calib, auto_calibrate_on_lock=True)

    dt = 1.0 / 60.0
    t = 1.0
    pos = np.array([0.0, 0.0, 2.15])
    line_centers: dict[int, list[np.ndarray]] = {}
    line_tangents: dict[int, list[np.ndarray]] = {}

    # Caminar hacia +X durante 1.6 s mirando abajo
    for i in range(96):
        t = 1.0 + i * dt
        pos = np.array([i * dt * 0.65, 0.0, 2.15])
        pose_gl = _ros_ypr_to_gl_pose(pos, 0.0, 52.0)
        _, q_ros = gl_pose_to_ros(pose_gl)
        az = 1.5 * math.sin(2.0 * math.pi * 1.8 * (i * dt))
        core.ingest_imu_agg(_imu_acc_for_world_az(q_ros, az).tolist(), 0.10, 80.0, 16, t)
        core.ingest_gl_pose(pose_gl, int(t * 1e9), 1, 0, t)
        st = core.step(t)
        for ln in st.lines_snapshot:
            line_centers.setdefault(ln.line_id, []).append(ln.center_xy.copy())
            line_tangents.setdefault(ln.line_id, []).append(ln.tangent_xy.copy())

    pre_turn_vis_ids = {ln.line_id for ln in st.lines_snapshot if ln.in_glasses_fov and ln.opacity >= 0.5}
    assert len(pre_turn_vis_ids) >= 3
    prev_tid = core.track.track_id

    # Girar bruscamente 90 deg hacia +Y
    realign_seen = False
    retiring_opacities_history: dict[int, list[float]] = {}
    for j in range(1, 90):
        t += dt
        pos = np.array([pos[0], j * dt * 0.65, 2.15])
        pose_gl = _ros_ypr_to_gl_pose(pos, 90.0, 52.0)
        _, q_ros = gl_pose_to_ros(pose_gl)
        az = 1.5 * math.sin(2.0 * math.pi * 1.8 * (j * dt))
        core.ingest_imu_agg(_imu_acc_for_world_az(q_ros, az).tolist(), 0.15, 80.0, 16, t)
        core.ingest_gl_pose(pose_gl, int(t * 1e9), 1, 0, t)
        st = core.step(t)
        for ln in st.lines_snapshot:
            line_centers.setdefault(ln.line_id, []).append(ln.center_xy.copy())
            line_tangents.setdefault(ln.line_id, []).append(ln.tangent_xy.copy())
            if ln.is_retiring:
                retiring_opacities_history.setdefault(ln.line_id, []).append(ln.local_opacity)

        if not realign_seen and core.track.track_id > prev_tid:
            realign_seen = True
            assert st.retiring_lines > 0
            cur_ids = {ln.line_id for ln in st.lines_snapshot if ln.local_opacity > 0.02}
            # Ninguna línea visible antes del giro desaparece abruptamente en el tick del giro
            assert len(pre_turn_vis_ids & cur_ids) >= 3

    assert realign_seen is True
    assert len(retiring_opacities_history) > 0

    # Todas las líneas (activas y en retirada) mantienen 0.0 mm deriva y 0.0 deg rotación
    for lid, pts in line_centers.items():
        if len(pts) >= 2:
            arr = np.asarray(pts)
            assert float(np.max(np.linalg.norm(arr - arr[0], axis=1))) < 1e-9, f"line {lid} drifted"
    for lid, tans in line_tangents.items():
        if len(tans) >= 2:
            t0 = tans[0]
            for tk in tans[1:]:
                assert abs(float(np.dot(t0, tk)) - 1.0) < 1e-9, f"line {lid} rotated"

    # Las líneas en retirada decaen de forma continua y monótona (sin saltos positivos ni abruptos)
    for lid, ops in retiring_opacities_history.items():
        for a, b in zip(ops, ops[1:]):
            assert b <= a + 1e-9
            assert (a - b) < 0.25

    # Al cambiar recenter_gen se limpia _retiring_lines
    t += dt
    core.ingest_gl_pose(_ros_ypr_to_gl_pose(pos, 90.0, 52.0), int(t * 1e9), 2, 0, t)
    st_rec = core.step(t)
    assert st_rec.retiring_lines == 0


def test_progressive_transition_disabled_preserves_original_behavior():
    calib = load_calibration_config(ORIG_PROFILE)
    assert calib.spatial_dev.progressive_transition is False
    core = SpatialFloorCore(calib, auto_calibrate_on_lock=True)

    dt = 1.0 / 60.0
    pos = np.array([0.0, 0.0, 2.15])
    for i in range(60):
        t = 1.0 + i * dt
        pos = np.array([i * dt * 0.65, 0.0, 2.15])
        pose_gl = _ros_ypr_to_gl_pose(pos, 0.0, 52.0)
        _, q_ros = gl_pose_to_ros(pose_gl)
        core.ingest_imu_agg(_imu_acc_for_world_az(q_ros, 1.5 * math.sin(2.0 * math.pi * 1.8 * (i * dt))).tolist(), 0.1, 60.0, 16, t)
        core.ingest_gl_pose(pose_gl, int(t * 1e9), 1, 0, t)
        st = core.step(t)
    prev_tid = core.track.track_id

    for j in range(1, 50):
        t = 2.0 + j * dt
        pos = np.array([pos[0], j * dt * 0.65, 2.15])
        pose_gl = _ros_ypr_to_gl_pose(pos, 90.0, 52.0)
        _, q_ros = gl_pose_to_ros(pose_gl)
        core.ingest_imu_agg(_imu_acc_for_world_az(q_ros, 1.5 * math.sin(2.0 * math.pi * 1.8 * (j * dt))).tolist(), 0.1, 60.0, 16, t)
        core.ingest_gl_pose(pose_gl, int(t * 1e9), 1, 0, t)
        st = core.step(t)
        assert st.retiring_lines == 0
        assert st.progressive_transition is False
    assert core.track.track_id > prev_tid


def test_experimental_hybrid_anticipation_down_gaze_and_cooldown():
    calib = load_calibration_config(EXP_PROFILE)
    assert calib.spatial_dev.heading_mode == "hybrid_preview"
    assert calib.spatial_dev.progressive_transition is True
    assert calib.spatial_dev.gaze_anticipate_require_down_gaze is True

    core = SpatialFloorCore(calib, auto_calibrate_on_lock=True)
    dt = 1.0 / 60.0
    pos = np.array([0.0, 0.0, 2.15])

    # Calibración inicial mirando abajo a 0 deg
    pose0 = _ros_ypr_to_gl_pose(pos, 0.0, 50.0)
    _, q0 = gl_pose_to_ros(pose0)
    core.ingest_imu_agg(_imu_acc_for_world_az(q0, 0.0).tolist(), 0.05, 10.0, 16, 1.0)
    core.ingest_gl_pose(pose0, 1_000_000_000, 1, 0, 1.0)
    core.step(1.0)

    # 1. Mirar a un lado (+55 deg) pero con la cabeza al frente (pitch = 15 deg < 36 deg) durante 1.2 s -> NO anticipa
    for i in range(1, 75):
        t = 1.0 + i * dt
        p_gl = _ros_ypr_to_gl_pose(pos, 55.0, 15.0)
        _, qr = gl_pose_to_ros(p_gl)
        core.ingest_imu_agg(_imu_acc_for_world_az(qr, 0.0).tolist(), 0.05, 10.0, 16, t)
        core.ingest_gl_pose(p_gl, int(t * 1e9), 1, 0, t)
        st_horiz = core.step(t)
    assert abs(st_horiz.track_heading_deg) < 1e-3
    assert st_horiz.anticipate_progress == 0.0

    # 2. Mirar al suelo (pitch = 50 deg) sostenido a +55 deg durante >0.55 s tras pausa >=0.35s -> SÍ anticipa
    t_base = 1.0 + 74 * dt
    for i in range(1, 45):
        t = t_base + i * dt
        p_gl = _ros_ypr_to_gl_pose(pos, 55.0, 50.0)
        _, qr = gl_pose_to_ros(p_gl)
        core.ingest_imu_agg(_imu_acc_for_world_az(qr, 0.08).tolist(), 0.12, 15.0, 16, t)
        core.ingest_gl_pose(p_gl, int(t * 1e9), 1, 0, t)
        st_ant = core.step(t)
    assert abs(st_ant.track_heading_deg - 55.0) < 2.0
    assert any(ev.kind == "TRACK_ANTICIPATED_GAZE" for ev in core.events)
    assert st_ant.retiring_lines > 0


def test_preview_dashboard_renders_partial_opacity_and_segment_distance():
    assert segment_2d_distance(np.array([0.0, 0.0]), np.array([1.0, 0.0]), np.array([0.5, -0.5]), np.array([0.5, 0.5])) == 0.0
    d_par = segment_2d_distance(np.array([0.0, 0.0]), np.array([1.0, 0.0]), np.array([0.0, 0.2]), np.array([1.0, 0.2]))
    assert abs(d_par - 0.2) < 1e-9

    calib = load_calibration_config(EXP_PROFILE)
    core = SpatialFloorCore(calib, auto_calibrate_on_lock=True)
    core.ingest_rgb_frame(np.zeros((360, 640, 3), dtype=np.uint8), 1_000_000_000)

    dt = 1.0 / 60.0
    for i in range(25):
        t = 1.0 + i * dt
        p_gl = _ros_ypr_to_gl_pose(np.array([0.0, 0.0, 2.15]), 0.0, 52.0)
        core.ingest_gl_pose(p_gl, int(t * 1e9), 1, 0, t)
        st = core.step(t)

    # Simular transición para tener mezcla de líneas en retirada y nuevas con opacidad parcial
    core._transition_track(np.array([0.0, 0.0]), np.array([0.0, 1.0]), 1.5)
    t_next = 1.5 + 3 * dt
    p_gl = _ros_ypr_to_gl_pose(np.array([0.0, 0.0, 2.15]), 45.0, 52.0)
    core.ingest_gl_pose(p_gl, int(t_next * 1e9), 1, 0, t_next)
    st_mix = core.step(t_next)
    assert st_mix.progressive_transition is True
    assert st_mix.retiring_lines > 0
    img = compose_preview_dashboard(core, st_mix, recording=False, selected_param="spacing")
    assert img.shape == (680, 1280, 3)

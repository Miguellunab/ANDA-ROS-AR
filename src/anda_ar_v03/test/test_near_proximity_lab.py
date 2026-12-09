"""Pruebas unitarias e invariantes para la regla de proximidad OLED (ANDA V0.3.2 Near Proximity Lab)."""

from __future__ import annotations

import math
from pathlib import Path
import shutil

import numpy as np

from anda_ar_v03.calibration import load_calibration_config, save_calibration_config
from anda_ar_v03.dev_dashboard import compose_preview_dashboard
from anda_ar_v03.motion_filter import R_IMU_TO_GLASSES_BODY
from anda_ar_v03.pose_buffer import (
    display_floor_near_bound_along_track,
    gl_pose_to_ros,
    project_display_floor_footprint_world,
    project_rgb_floor_footprint_world,
)
from anda_ar_v03.spatial_core import SpatialFloorCore

REPO_ROOT = Path(__file__).resolve().parents[3]
EXP_PROFILE = REPO_ROOT / "config" / "v032" / "progressive_heading_exp_profile.yaml"
NEAR_PROFILE = REPO_ROOT / "config" / "v032" / "near_proximity_exp_profile.yaml"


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


def test_near_proximity_disabled_preserves_exact_prior_behavior():
    calib_off = load_calibration_config(EXP_PROFILE)
    assert calib_off.spatial_dev.near_proximity_enabled is False

    core = SpatialFloorCore(calib_off, auto_calibrate_on_lock=True)
    pos0 = np.array([0.0, 0.0, 2.15])
    core.ingest_gl_pose(_ros_ypr_to_gl_pose(pos0, 0.0, 80.0), 1_000_000_000, 1, 0, 1.0)
    st = core.step(1.0)
    rows = sorted(core.track.lines_by_row.keys())
    # Sin regla de proximidad: row 0 (0.21m) < start_dist_m (0.25m), así que empieza en row 1 (0.63m)
    assert rows[0] == 1
    assert abs(core.track.lines_by_row[1].dist_along_track_m - 0.63) < 1e-6
    assert abs(st.first_visible_dist_m - 0.63) < 1e-3


def test_near_proximity_world_lock_immutable_under_head_pitch_sweep():
    calib = load_calibration_config(NEAR_PROFILE)
    assert calib.spatial_dev.near_proximity_enabled is True
    core = SpatialFloorCore(calib, auto_calibrate_on_lock=True)

    dt = 1.0 / 60.0
    pos = np.array([0.0, 0.0, 2.15])
    line_centers: dict[int, list[np.ndarray]] = {}
    line_tangents: dict[int, list[np.ndarray]] = {}

    # Iniciar mirando a 48 deg, luego inclinar cabeza bruscamente hasta 84 deg y volver a 48 deg
    pitches = [48.0] * 15 + list(np.linspace(48.0, 84.0, 30)) + [84.0] * 15 + list(np.linspace(84.0, 48.0, 30))
    for i, pitch_deg in enumerate(pitches):
        t = 1.0 + i * dt
        p_gl = _ros_ypr_to_gl_pose(pos, 0.0, float(pitch_deg))
        _, q_ros = gl_pose_to_ros(p_gl)
        core.ingest_imu_agg(_imu_acc_for_world_az(q_ros, 0.0).tolist(), 0.15, 20.0, 16, t)
        core.ingest_gl_pose(p_gl, int(t * 1e9), 1, 0, t)
        st = core.step(t)
        for ln in st.lines_snapshot:
            line_centers.setdefault(ln.line_id, []).append(ln.center_xy.copy())
            line_tangents.setdefault(ln.line_id, []).append(ln.tangent_xy.copy())

    # 0.00000 mm deriva y 0.00000 deg rotación: ninguna línea existente persigue el borde OLED
    assert len(line_centers) >= 6
    for lid, pts in line_centers.items():
        arr = np.asarray(pts)
        assert float(np.max(np.linalg.norm(arr - arr[0], axis=1))) < 1e-9, f"line {lid} drifted"
    for lid, tans in line_tangents.items():
        t0 = tans[0]
        for tk in tans[1:]:
            assert abs(float(np.dot(t0, tk)) - 1.0) < 1e-9, f"line {lid} rotated"

    # Al bajar la mirada a 84 deg nacen filas cercanas sobre la misma rejilla fija (phase + k*spacing)
    spacing = calib.spatial_dev.step_spacing_m
    phase = core.track.phase_offset_m
    for r_idx, ln in core.track.lines_by_row.items():
        s_ln, _ = core.track.world_to_local(ln.center_xy)
        assert abs(s_ln - (phase + r_idx * spacing)) < 1e-9


def test_near_proximity_utilizes_oled_bottom_at_steep_and_moderate_pitch():
    # Caso A: pitch = 80 deg (límite OLED en < 0 m) -> primera línea en ~0.12 m (no 0.63 m)
    calib_steep = load_calibration_config(NEAR_PROFILE)
    core_steep = SpatialFloorCore(calib_steep, auto_calibrate_on_lock=True)
    pos0 = np.array([0.0, 0.0, 2.15])
    core_steep.ingest_gl_pose(_ros_ypr_to_gl_pose(pos0, 0.0, 80.0), 1_000_000_000, 1, 0, 1.0)
    st_steep = core_steep.step(1.0)
    assert st_steep.oled_near_bound_m is not None and st_steep.oled_near_bound_m < 0.0
    assert st_steep.first_visible_dist_m is not None
    assert abs(st_steep.first_visible_dist_m - 0.12) < 0.02

    # Caso B: pitch = 58 deg (límite OLED en ~0.69 m) -> fase alinea primera fila cerca del margen inferior OLED
    calib_mod = load_calibration_config(NEAR_PROFILE)
    core_mod = SpatialFloorCore(calib_mod, auto_calibrate_on_lock=True)
    core_mod.ingest_gl_pose(_ros_ypr_to_gl_pose(pos0, 0.0, 58.0), 1_000_000_000, 1, 0, 1.0)
    st_mod = core_mod.step(1.0)
    assert st_mod.oled_near_bound_m is not None
    assert st_mod.first_visible_dist_m is not None
    assert st_mod.first_visible_oled_v_norm is not None
    assert abs(st_mod.first_visible_oled_v_norm - 0.05) < 0.03
    assert st_mod.wasted_near_m is not None and st_mod.wasted_near_m < 0.15


def test_near_row_fade_in_completes_when_user_advances_past_first_row():
    calib = load_calibration_config(NEAR_PROFILE)
    calib.spatial_dev.heading_mode = "move_aligned"
    core = SpatialFloorCore(calib, auto_calibrate_on_lock=True)

    dt = 1.0 / 60.0
    # Calibrar con pitch = 80 deg -> row 0 en 0.12 m con fade_in inicial = 1.0; forzar transición para crear row 0 con init_op=0
    core.ingest_gl_pose(_ros_ypr_to_gl_pose(np.array([0.0, 0.0, 2.15]), 0.0, 80.0), 1_000_000_000, 1, 0, 1.0)
    core.step(1.0)

    core._transition_track(np.array([0.0, 0.0]), np.array([1.0, 0.0]), 1.02)
    core.ingest_gl_pose(_ros_ypr_to_gl_pose(np.array([0.0, 0.0, 2.15]), 0.0, 80.0), int(1.02 * 1e9), 1, 0, 1.02)
    core.step(1.02)
    # Avanzar suavemente 4 cm inmediatamente después -> row 0 queda con r_idx < first_row pero delante de behind_retire_m
    for k in range(1, 35):
        t = 1.02 + k * dt
        x = min(0.05, k * 0.003)
        p_gl = _ros_ypr_to_gl_pose(np.array([x, 0.0, 2.15]), 0.0, 80.0)
        core.ingest_gl_pose(p_gl, int(t * 1e9), 1, 0, t)
        st = core.step(t)

    row0 = core.track.lines_by_row.get(0)
    assert row0 is not None
    assert row0.local_opacity >= 0.95, f"row 0 opacity froze at {row0.local_opacity}"
    assert st.first_visible_dist_m is not None and st.first_visible_dist_m < 0.15


def test_near_proximity_both_modes_toggle_yaml_and_projection_dashboard(tmp_path: Path):
    dst = tmp_path / "near_profile.yaml"
    shutil.copyfile(NEAR_PROFILE, dst)
    calib = load_calibration_config(dst)
    assert calib.spatial_dev.near_proximity_enabled is True
    assert abs(calib.spatial_dev.near_min_dist_m - 0.12) < 1e-6
    assert abs(calib.spatial_dev.near_display_margin_frac - 0.05) < 1e-6

    for hmode in ("move_aligned", "hybrid_preview"):
        c_mode = load_calibration_config(dst)
        c_mode.spatial_dev.heading_mode = hmode
        core = SpatialFloorCore(c_mode, auto_calibrate_on_lock=True)
        core.ingest_rgb_frame(np.zeros((360, 640, 3), dtype=np.uint8), 1_000_000_000)
        core.ingest_gl_pose(_ros_ypr_to_gl_pose(np.array([0.0, 0.0, 2.15]), 0.0, 72.0), 1_000_000_000, 1, 0, 1.0)
        st = core.step(1.0)
        assert st.near_proximity_enabled is True
        assert st.first_visible_dist_m is not None

        img = compose_preview_dashboard(core, st, highlight_projection_area=True)
        assert img.shape == (680, 1280, 3)

        # Toggle OFF / ON
        assert core.toggle_near_proximity(1.1) is False
        assert core.toggle_near_proximity(1.2) is True

        # Geometría OLED vs RGB en suelo
        q_ros = core.pose_buffer.latest.quat_ros_xyzw
        p_ros = core.pose_buffer.latest.pos_ros
        d_lo, d_hi = display_floor_near_bound_along_track(
            p_ros, q_ros, float(st.z_floor_m), core.track.heading_xy, core.calib.display_optics
        )
        assert d_lo is not None and d_hi is not None and d_lo < d_hi
        disp_fp = project_display_floor_footprint_world(p_ros, q_ros, float(st.z_floor_m), core.calib.display_optics)
        K_rgb, _ = core.calib.rgb_camera.intrinsics_for_size(640, 360)
        rgb_fp = project_rgb_floor_footprint_world(
            p_ros,
            q_ros,
            float(st.z_floor_m),
            core.calib.rgb_extrinsic.translation_m,
            core.calib.rgb_extrinsic.rotation_matrix(),
            K_rgb,
        )
        assert disp_fp is not None and disp_fp.shape == (4, 2)
        assert rgb_fp is not None and rgb_fp.shape == (4, 2)

    save_calibration_config(calib, dst)
    reloaded = load_calibration_config(dst)
    assert reloaded.spatial_dev.near_proximity_enabled is True

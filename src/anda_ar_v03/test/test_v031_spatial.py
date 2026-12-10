"""Pruebas físicas y de invariantes espaciales para ANDA V0.3.1 (sin IA)."""

from __future__ import annotations

import math
from pathlib import Path
import sys

import cv2
import numpy as np

from anda_ar_v03.benchmark_v031 import audit_session_integrity, evaluate_spatial_session
from anda_ar_v03.calibration import AndaCalibrationConfig, load_calibration_config
from anda_ar_v03.dev_dashboard import compose_spatial_dashboard
from anda_ar_v03.pose_buffer import (
    head_forward_xy_from_quat,
    project_world_points_to_display,
    quad_visible_in_display,
)
from anda_ar_v03.session_io import SessionPlayer, SessionRecorder
from anda_ar_v03.spatial_core import SpatialFloorCore


def _ros_ypr_to_gl_pose(pos_ros: np.ndarray, yaw_deg: float, pitch_deg: float, roll_deg: float = 0.0) -> list[float]:
    """Construye pose OpenGL Carina [px, py, pz, qw, qx, qy, qz] desde pos ROS y YPR (pitch+ = mirar abajo)."""
    cy = math.cos(math.radians(yaw_deg) * 0.5)
    sy = math.sin(math.radians(yaw_deg) * 0.5)
    cp = math.cos(math.radians(pitch_deg) * 0.5)
    sp = math.sin(math.radians(pitch_deg) * 0.5)
    cr = math.cos(math.radians(roll_deg) * 0.5)
    sr = math.sin(math.radians(roll_deg) * 0.5)

    # q = qz(yaw) * qy(pitch) * qx(roll) en ROS xyzw
    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy

    # Inverso de gl_pose_to_ros: pos_gl = (-y, z, -x), quat_gl wxyz = (w, -y, z, -x)
    return [float(-pos_ros[1]), float(pos_ros[2]), float(-pos_ros[0]), float(w), float(-y), float(z), float(-x)]


def test_spatial_core_has_no_ai_dependency():
    import anda_ar_v03.spatial_core as sc

    # spatial_core no debe importar percepción ni modelos ONNX
    assert "anda_ar_perception" not in sys.modules or not hasattr(sc, "OnnxSemanticSegmenter")
    calib = AndaCalibrationConfig()
    core = SpatialFloorCore(calib)
    assert core.floor_calib_state == "UNSET"


def test_world_lock_immutable_under_head_scans_and_pitch():
    calib = load_calibration_config("/Volumes/HumanDev/ANDA-ROS-AR/config/v030/viture_calibration.yaml")
    core = SpatialFloorCore(calib, auto_calibrate_on_lock=True)

    # Calibra mirando ligeramente abajo
    pos0 = np.array([0.0, 0.0, 1.55])
    core.ingest_gl_pose(_ros_ypr_to_gl_pose(pos0, 0.0, 35.0), 1_000_000_000, 1, 0, 1.0)
    st0 = core.step(1.0)
    assert st0.state_code == "ACTIVE_VISIBLE"
    assert st0.world_lines >= 4
    ref_centers = {ln.line_id: ln.center_xy.copy() for ln in st0.lines_snapshot}
    ref_tangents = {ln.line_id: ln.tangent_xy.copy() for ln in st0.lines_snapshot}

    # Girar cabeza a izquierda/derecha +-75 deg y mirar arriba (pitch=0 deg) -> fuera de FOV pero fijas en mundo
    t = 1.0
    for yaw_deg in (30.0, 75.0, -75.0, 0.0):
        t += 0.1
        core.ingest_gl_pose(_ros_ypr_to_gl_pose(pos0, yaw_deg, 0.0), int(t * 1e9), 1, 0, t)
        st_up = core.step(t)
        assert st_up.state_code == "ACTIVE_OUT_OF_FOV"
        assert "MIRANDO ARRIBA" in st_up.visibility_reason
        assert st_up.glasses_visible_lines == 0
        assert {ln.line_id for ln in st_up.lines_snapshot} == set(ref_centers.keys())
        for ln in st_up.lines_snapshot:
            assert np.allclose(ln.center_xy, ref_centers[ln.line_id], atol=1e-9)
            assert np.allclose(ln.tangent_xy, ref_tangents[ln.line_id], atol=1e-9)

    # Volver a mirar abajo (pitch=50 deg) -> reaparecen exactamente las mismas líneas sin churn de IDs
    t += 0.1
    core.ingest_gl_pose(_ros_ypr_to_gl_pose(pos0, 0.0, 50.0), int(t * 1e9), 1, 0, t)
    st_down = core.step(t)
    assert st_down.state_code == "ACTIVE_VISIBLE"
    assert st_down.glasses_visible_lines >= 2
    assert {ln.line_id for ln in st_down.lines_snapshot} == set(ref_centers.keys())


def test_forward_walking_world_lock_and_row_lifecycle():
    calib = AndaCalibrationConfig()
    core = SpatialFloorCore(calib, auto_calibrate_on_lock=True)

    seen_positions: dict[int, list[np.ndarray]] = {}
    for step_idx in range(60):  # 2.5m avanzando hacia +X
        t = 1.0 + step_idx * 0.05
        x = step_idx * 0.042
        core.ingest_gl_pose(_ros_ypr_to_gl_pose(np.array([x, 0.0, 1.55]), 0.0, 40.0), int(t * 1e9), 1, 0, t)
        st = core.step(t)
        assert st.state_code == "ACTIVE_VISIBLE"
        for ln in st.lines_snapshot:
            seen_positions.setdefault(ln.line_id, []).append(ln.center_xy.copy())

    # Cada línea que duró múltiples frames debe tener 0.0 mm de deriva espacial
    for lid, pts in seen_positions.items():
        if len(pts) >= 2:
            arr = np.asarray(pts)
            drift_m = float(np.max(np.linalg.norm(arr - arr[0], axis=1)))
            assert drift_m < 1e-9, f"line {lid} drifted {drift_m} m"

    # Al avanzar 2.5m, las líneas originales quedaron atrás y se retiraron, naciendo nuevas filas adelante
    ev_kinds = {ev.kind for ev in core.events}
    assert "LINE_RETIRED_PASSED" in ev_kinds
    assert "LINE_SPAWNED" in ev_kinds
    assert max(seen_positions.keys()) > 8


def test_head_vs_movement_heading_separation_and_turn():
    calib = AndaCalibrationConfig()
    core = SpatialFloorCore(calib, auto_calibrate_on_lock=True, heading_mode="move_aligned")

    # Camina recto hacia +X mientras la cabeza mira a +40 deg izquierda
    # (2.5 s: el estimador de ciclo completo necesita ~1 zancada antes de confirmar un rumbo)
    for i in range(50):
        t = 1.0 + i * 0.05
        pos = np.array([i * 0.03, 0.0, 1.55])
        core.ingest_gl_pose(_ros_ypr_to_gl_pose(pos, 40.0, 35.0), int(t * 1e9), 1, 0, t)
        st = core.step(t)
    assert st.is_moving is True
    assert st.move_heading_deg is not None and abs(st.move_heading_deg) < 5.0
    assert st.head_vs_move_deg is not None and abs(st.head_vs_move_deg - 40.0) < 5.0
    assert abs(st.track_heading_deg) < 5.0  # pista sigue alineada al movimiento, NO a la cabeza

    # Ahora gira la trayectoria real caminando hacia +Y (90 deg) durante >1.5 m
    prev_track = core.track.track_id
    for j in range(1, 80):
        t = 3.5 + j * 0.05
        pos = np.array([1.47, j * 0.03, 1.55])
        core.ingest_gl_pose(_ros_ypr_to_gl_pose(pos, 90.0, 35.0), int(t * 1e9), 1, 0, t)
        st = core.step(t)
    assert core.track.track_id > prev_track
    assert abs(st.track_heading_deg - 90.0) < 10.0

    # En modo locked, el movimiento en otra dirección no gira la pista
    core2 = SpatialFloorCore(calib, auto_calibrate_on_lock=True, heading_mode="locked")
    for i in range(25):
        t = 1.0 + i * 0.05
        core2.ingest_gl_pose(_ros_ypr_to_gl_pose(np.array([0.0, i * 0.03, 1.55]), 0.0, 35.0), int(t * 1e9), 1, 0, t)
        st2 = core2.step(t)
    assert abs(st2.track_heading_deg) < 1e-6


def test_floor_calibration_standing_touch_and_height_adjust():
    calib = AndaCalibrationConfig()
    core = SpatialFloorCore(calib, auto_calibrate_on_lock=False)

    core.ingest_gl_pose(_ros_ypr_to_gl_pose(np.array([0.0, 0.0, 1.20]), 0.0, 40.0), 1_000_000_000, 1, 0, 1.0)
    st_wait = core.step(1.0)
    assert st_wait.state_code == "WAIT_FLOOR_CALIB"
    assert st_wait.quads_gl == []

    # Usuario apoya gafas en suelo (z=0.03) -> toca suelo -> se levanta a z=1.60
    core.ingest_gl_pose(_ros_ypr_to_gl_pose(np.array([0.0, 0.0, 0.03]), 0.0, 0.0), 1_500_000_000, 1, 0, 1.5)
    assert core.calibrate_floor_touch(1.5, touch_offset_m=0.03)
    assert core.z_floor_m is not None and abs(core.z_floor_m - 0.0) < 1e-6

    core.ingest_gl_pose(_ros_ypr_to_gl_pose(np.array([0.0, 0.0, 1.60]), 0.0, 45.0), 2_000_000_000, 1, 0, 2.0)
    st_stand = core.step(2.0)
    assert st_stand.current_height_above_floor_m is not None
    assert abs(st_stand.current_height_above_floor_m - 1.60) < 1e-6

    # Ajuste fino +1 cm -> z_floor baja 1 cm
    core.adjust_floor_height(0.01, 2.1)
    assert core.z_floor_m is not None and abs(core.z_floor_m - (-0.01)) < 1e-6


def test_tracking_loss_and_recenter_gen_safety():
    calib = AndaCalibrationConfig()
    core = SpatialFloorCore(calib, auto_calibrate_on_lock=True)

    core.ingest_gl_pose(_ros_ypr_to_gl_pose(np.array([0.0, 0.0, 1.55]), 0.0, 45.0), 1_000_000_000, 1, 0, 1.0)
    st_ok = core.step(1.0)
    assert st_ok.state_code == "ACTIVE_VISIBLE"
    max_id_before = max(ln.line_id for ln in st_ok.lines_snapshot)

    core.ingest_gl_pose(_ros_ypr_to_gl_pose(np.array([0.0, 0.0, 1.55]), 0.0, 45.0), 1_100_000_000, 1, 1, 1.1)
    st_lost = core.step(1.1)
    assert st_lost.state_code == "TRACKING_LOST"
    assert st_lost.quads_gl == []

    # Recupera con nueva gen=2: el tracker vuelve pero las lineas siguen ocultas hasta estabilizarse
    # (salud del tracker, ~1.2 s) y entonces se re-ancla manteniendo IDs monótonos.
    core.ingest_gl_pose(_ros_ypr_to_gl_pose(np.array([0.0, 0.0, 1.55]), 0.0, 45.0), 1_200_000_000, 2, 0, 1.2)
    assert core.step(1.2).state_code == "TRACKING_LOST"
    st_rec = None
    for k in range(1, 40):
        t = 1.2 + 0.05 * k
        core.ingest_gl_pose(_ros_ypr_to_gl_pose(np.array([0.0, 0.0, 1.55]), 0.0, 45.0), int(t * 1e9), 2, 0, t)
        st_rec = core.step(t)
        if st_rec.state_code == "ACTIVE_VISIBLE":
            break
    assert st_rec is not None and st_rec.state_code == "ACTIVE_VISIBLE"
    assert min(ln.line_id for ln in st_rec.lines_snapshot) > max_id_before


def test_gimbal_safe_head_forward_at_steep_pitch():
    for yaw_deg in (-120.0, -35.0, 0.0, 45.0, 150.0):
        pose_gl = _ros_ypr_to_gl_pose(np.zeros(3), yaw_deg, 82.0)
        from anda_ar_v03.pose_buffer import gl_pose_to_ros

        _, q_ros = gl_pose_to_ros(pose_gl)
        fwd = head_forward_xy_from_quat(q_ros)
        got_yaw = math.degrees(math.atan2(float(fwd[1]), float(fwd[0])))
        diff = abs((got_yaw - yaw_deg + 180.0) % 360.0 - 180.0)
        assert diff < 0.5, f"yaw={yaw_deg} got={got_yaw}"


def test_display_projection_matches_optics_and_dashboard():
    calib = AndaCalibrationConfig()
    core = SpatialFloorCore(calib, auto_calibrate_on_lock=True, show_tile_grid=True)
    pos = np.array([0.0, 0.0, 1.55])
    pose_gl = _ros_ypr_to_gl_pose(pos, 0.0, 45.0)
    core.ingest_gl_pose(pose_gl, 1_000_000_000, 1, 0, 1.0)
    core.ingest_rgb_frame(np.zeros((360, 640, 3), dtype=np.uint8), 1_000_000_000)
    st = core.step(1.0)
    assert st.glasses_visible_lines >= 2
    assert len(st.grid_lines_gl) > 4

    from anda_ar_v03.pose_buffer import gl_pose_to_ros

    p_ros, q_ros = gl_pose_to_ros(pose_gl)
    vis_line = next(ln for ln in st.lines_snapshot if ln.in_glasses_fov)
    uv, front = project_world_points_to_display(vis_line.corners_world(), p_ros, q_ros, calib.display_optics)
    assert np.all(front)
    assert np.all(np.isfinite(uv))
    assert quad_visible_in_display(vis_line.corners_world(), p_ros, q_ros, calib.display_optics)

    dash = compose_spatial_dashboard(core, st, recording=True)
    assert dash.shape == (620, 1280, 3)


def test_session_events_roundtrip_and_benchmark_detection(tmp_path: Path):
    sess_dir = tmp_path / "sess_v031"
    rec = SessionRecorder(sess_dir, meta={"version": "0.3.1"})
    bgr = np.zeros((360, 640, 3), dtype=np.uint8)
    ok, jpg = cv2.imencode(".jpg", bgr)
    assert ok
    jpg_bytes = jpg.tobytes()

    # 30 frames a 10 Hz: 0..1s mirando abajo, 1..2s mirando arriba, 2..3s tracking perdido
    for i in range(30):
        t_ns = 1_000_000_000 + i * 100_000_000
        if i < 10:
            pitch, status = 42.0, 0
        elif i < 20:
            pitch, status = 0.0, 0
        else:
            pitch, status = 42.0, 1
        pose_gl = _ros_ypr_to_gl_pose(np.array([i * 0.02, 0.0, 1.55]), 0.0, pitch)
        rec.write_pose({"mono_ns": t_ns - 5_000_000, "gen": 1, "status": status, "pose": pose_gl})
        rec.write_pose({"mono_ns": t_ns + 5_000_000, "gen": 1, "status": status, "pose": pose_gl})
        rec.write_frame(jpg_bytes, t_ns, t_ns, i, 640, 360)
        if i == 0:
            rec.write_event(t_ns, "FLOOR_CALIBRATED", {"eye_height_m": 1.55})
    summary = rec.close()
    assert summary["events"] == 1
    assert summary["tracking_loss_count"] == 1

    player = SessionPlayer(sess_dir)
    integrity = audit_session_integrity(player)
    assert len(integrity.tracking_losses) == 1
    assert integrity.non_monotonic_poses == 0
    assert integrity.non_monotonic_frames == 0

    rep = evaluate_spatial_session(sess_dir, AndaCalibrationConfig())
    causes = {d.cause for d in rep.drop_intervals}
    assert "LOOKING_UP" in causes
    assert "TRACKING_LOST" in causes
    assert rep.unexpected_drops == 0
    assert rep.max_world_drift_mm < 1e-6

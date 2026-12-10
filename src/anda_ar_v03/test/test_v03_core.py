"""Pruebas unitarias del núcleo V0.3.0: transformaciones, sincronización, anti-alucinación y replay."""

from __future__ import annotations

import math
from pathlib import Path

import cv2
import numpy as np

from anda_ar_perception.segmenter import SegmentationResult
from anda_ar_perception.taxonomy import CLASS_FLOOR, CLASS_OBSTACLE, CLASS_WALL
from anda_ar_v03.calibration import AndaCalibrationConfig, load_calibration_config
from anda_ar_v03.dev_dashboard import compose_dev_dashboard
from anda_ar_v03.gait_engine import GaitEngine
from anda_ar_v03.pose_buffer import (
    GaitHeadingEstimator,
    PoseBuffer,
    PoseSample,
    compute_ground_homography_from_pose,
    gl_pose_to_ros,
    project_world_points_to_rgb,
    quat_xyzw_to_rotmat,
    ros_point_to_gl,
)
from anda_ar_v03.session_io import SessionPlayer, SessionRecorder


class _StubSegmenter:
    """Segmentador determinista sin pesos en disco para pruebas unitarias de lógica espacial."""

    def __init__(self, mask_fn) -> None:
        self._mask_fn = mask_fn
        self.spec = type("Spec", (), {"model_id": "stub_test"})()

    def segment(self, bgr: np.ndarray) -> SegmentationResult:
        h, w = bgr.shape[:2]
        mask = self._mask_fn(h, w)
        return SegmentationResult(
            mask=mask,
            mean_confidence=1.0,
            class_ratios={},
            preprocess_ms=0.1,
            inference_ms=1.0,
            postprocess_ms=0.1,
            total_ms=1.2,
        )


def test_gl_ros_roundtrip_and_determinant():
    pose_gl = [0.25, 1.55, -1.20, 0.9238795, 0.0, 0.3826834, 0.0]
    pos_ros, quat_ros = gl_pose_to_ros(pose_gl)
    assert np.allclose(pos_ros, [1.20, -0.25, 1.55], atol=1e-6)
    R = quat_xyzw_to_rotmat(quat_ros)
    assert abs(float(np.linalg.det(R)) - 1.0) < 1e-6
    back_gl = ros_point_to_gl(pos_ros)
    assert np.allclose(back_gl, [0.25, 1.55, -1.20], atol=1e-6)


def test_pose_buffer_slerp_and_status_gen_guards():
    buf = PoseBuffer()
    buf.push(PoseSample(100_000_000, 1, 0, np.array([0.0, 0.0, 1.5]), np.array([0.0, 0.0, 0.0, 1.0])))
    q_90 = np.array([0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4)])
    buf.push(PoseSample(200_000_000, 1, 0, np.array([1.0, 0.0, 1.5]), q_90))
    buf.push(PoseSample(250_000_000, 1, 1, np.array([9.0, 9.0, 1.5]), q_90))  # status != 0 ignored
    buf.push(PoseSample(300_000_000, 2, 0, np.array([0.0, 0.0, 1.5]), np.array([0.0, 0.0, 0.0, 1.0])))

    hit = buf.lookup(150_000_000, expected_gen=1)
    assert hit is not None
    pos, quat, err_ms = hit
    assert np.allclose(pos, [0.5, 0.0, 1.5], atol=1e-6)
    ang = 2.0 * math.degrees(math.atan2(quat[2], quat[3]))
    assert abs(ang - 45.0) < 1e-3
    assert err_ms <= 50.1

    # No interpolar entre gen 1 y gen 2
    assert buf.lookup(260_000_000, expected_gen=1, max_extrap_ns=10_000_000) is None


def test_ground_homography_matches_3d_projection():
    calib = AndaCalibrationConfig()
    K, D = calib.rgb_camera.intrinsics_for_size(640, 360)
    t_gr = np.array([0.01, -0.02, 0.03], dtype=np.float64)
    r_gr = calib.rgb_extrinsic.rotation_matrix()

    # Pose mirando ligeramente hacia abajo (pitch +22 deg alrededor de Y en ROS -> baja +X hacia -Z)
    p_rad = math.radians(22.0)
    y_rad = math.radians(-15.0)
    q_p = np.array([0.0, math.sin(p_rad / 2), 0.0, math.cos(p_rad / 2)])
    q_y = np.array([0.0, 0.0, math.sin(y_rad / 2), math.cos(y_rad / 2)])
    # q_y * q_p
    x1, y1, z1, w1 = q_y
    x2, y2, z2, w2 = q_p
    q_wg = np.array([
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    ])
    pos_g = np.array([1.2, -0.4, 1.55], dtype=np.float64)
    z_floor = 0.0

    geom = compute_ground_homography_from_pose(pos_g, q_wg, z_floor, t_gr, r_gr)
    assert geom is not None
    H_g2n, _, cam_xy, fwd_xy, cam_h = geom
    assert cam_h > 1.4
    assert fwd_xy[0] > 0.5

    pts_xy = np.array([[3.2, -0.6], [3.8, -0.2], [2.7, -1.1]], dtype=np.float64)
    pts_w = np.column_stack([pts_xy, np.full(len(pts_xy), z_floor)])
    uv_3d, front = project_world_points_to_rgb(pts_w, pos_g, q_wg, t_gr, r_gr, K, D)
    assert np.all(front)

    homog = np.column_stack([pts_xy, np.ones(len(pts_xy))])
    cam_h_pts = (H_g2n @ homog.T).T
    uv_h = np.column_stack([
        K[0, 0] * cam_h_pts[:, 0] / cam_h_pts[:, 2] + K[0, 2],
        K[1, 1] * cam_h_pts[:, 1] / cam_h_pts[:, 2] + K[1, 2],
    ])
    assert np.allclose(uv_3d, uv_h, atol=1e-6)


def test_gait_heading_ignores_head_scans():
    est = GaitHeadingEstimator()
    est.reset(np.array([1.0, 0.0]))
    # Cabeza gira +-35 deg mientras el usuario está detenido -> rumbo no debe girar
    for i in range(10):
        ang = math.radians(35.0 if i % 2 == 0 else -35.0)
        h = est.update(np.array([0.01 * (i % 2), 0.0]), np.array([math.cos(ang), math.sin(ang)]), 1.0 + i * 0.1, True)
        assert abs(math.degrees(math.atan2(h[1], h[0]))) < 5.0

    # Usuario camina hacia +Y (90 deg) en diagonal mientras mira recto
    for i in range(1, 12):
        t = 3.0 + i * 0.1
        pos = np.array([0.05 * i, 0.08 * i])
        h = est.update(pos, np.array([1.0, 0.0]), t, True)
    assert est.is_walking is True
    assert math.degrees(math.atan2(h[1], h[0])) > 35.0


def test_engine_anti_hallucination_and_obstacle_trimming(tmp_path: Path):
    calib = load_calibration_config("/Volumes/HumanDev/ANDA-ROS-AR/config/v030/viture_calibration.yaml")
    # 1. Sin suelo -> quads vacíos
    no_floor_seg = _StubSegmenter(lambda h, w: np.full((h, w), CLASS_WALL, dtype=np.uint8))
    eng = GaitEngine(calib, segmenter=no_floor_seg)
    bgr = np.zeros((360, 640, 3), dtype=np.uint8)
    # Mirando ~28 deg hacia abajo
    p_rad = math.radians(28.0)
    q_gl = [math.cos(p_rad / 2), -math.sin(p_rad / 2), 0.0, 0.0]  # pitch down in GL (+X right) -> -X rot
    pose_gl = [0.0, 0.0, 0.0] + q_gl

    for i in range(4):
        t_s = 1.0 + i * 0.1
        t_ns = int(t_s * 1e9)
        eng.ingest_gl_pose(pose_gl, t_ns, 1, 0, t_s)
        eng.process_rgb_frame(bgr, t_ns, t_s)
    st = eng.step_plan(1.35)
    assert st.state_code == "NO_SAFE_FLOOR"
    assert st.quads_gl == []

    # 2. Tracking perdido -> quads vacíos aunque haya memoria
    def open_floor_with_center_obstacle(h, w):
        m = np.full((h, w), CLASS_WALL, dtype=np.uint8)
        m[int(h * 0.40) :, :] = CLASS_FLOOR
        # Obstáculo centrado en medio-izquierda cerca
        m[int(h * 0.55) : int(h * 0.85), int(w * 0.35) : int(w * 0.50)] = CLASS_OBSTACLE
        return m

    floor_seg = _StubSegmenter(open_floor_with_center_obstacle)
    eng2 = GaitEngine(calib, segmenter=floor_seg)
    for i in range(6):
        t_s = 2.0 + i * 0.1
        t_ns = int(t_s * 1e9)
        eng2.ingest_gl_pose(pose_gl, t_ns, 1, 0, t_s)
        eng2.process_rgb_frame(bgr, t_ns, t_s)
    st_ok = eng2.step_plan(2.55)
    assert st_ok.state_code == "ACTIVE"
    assert len(st_ok.quads_gl) >= 2
    assert eng2.memory.summary()["blocked_cells"] > 0
    assert st_ok.blocked_area_m2 > 0.0
    assert st_ok.floor_area_m2 > 0.0
    dash = compose_dev_dashboard(eng2, st_ok, show_segmentation=True, recording=True)
    assert dash.shape == (540, 1240, 3)

    # Pérdida de 6DoF borra líneas inmediatamente
    eng2.ingest_gl_pose(pose_gl, int(2.65 * 1e9), 1, 1, 2.65)
    st_lost = eng2.step_plan(2.66)
    assert st_lost.state_code == "TRACKING_LOST"
    assert st_lost.quads_gl == []

    # 3. Round-trip SessionRecorder / SessionPlayer
    sess_dir = tmp_path / "sess_test"
    rec = SessionRecorder(sess_dir, meta={"test": True})
    rec.write_pose({"mono_ns": 1000, "gen": 1, "status": 0, "pose": pose_gl})
    ok, jpg = cv2.imencode(".jpg", bgr)
    assert ok
    rec.write_frame(jpg.tobytes(), 1050, 1050, 1, 640, 360)
    rec.close()

    player = SessionPlayer(sess_dir)
    events = list(player.iter_events())
    assert [e[0] for e in events] == ["pose", "frame"]
    loaded = player.load_frame_bgr(events[1][2])
    assert loaded is not None and loaded.shape == (360, 640, 3)

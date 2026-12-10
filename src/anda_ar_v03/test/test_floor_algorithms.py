import numpy as np

from anda_ar_v03.calibration import load_calibration_config
from anda_ar_v03.direct_runtime import DirectSpatialRuntime
from anda_ar_v03.pose_buffer import (
    batch_floor_visibility,
    quad_visible_in_display,
    quad_visible_in_rgb,
)


def test_batch_projection_matches_original_with_near_plane_clipping():
    calib = load_calibration_config(None)
    K, D = calib.rgb_camera.intrinsics_for_size(640, 360)
    extrinsic = calib.rgb_extrinsic
    rng = np.random.default_rng(324)
    offsets = np.array([[-0.15, -0.4, 0], [0.15, -0.4, 0], [0.15, 0.4, 0], [-0.15, 0.4, 0]])
    for _ in range(30):
        pos = np.r_[rng.uniform(-1, 1, 2), 1.6]
        quat = rng.normal(size=4)
        quat /= np.linalg.norm(quat)
        centers = np.c_[rng.uniform(-4, 4, (25, 2)), np.zeros(25)]
        quads = centers[:, None, :] + offsets
        display, rgb = batch_floor_visibility(quads, pos, quat, calib)
        assert display.tolist() == [
            quad_visible_in_display(quad, pos, quat, calib.display_optics) for quad in quads
        ]
        assert rgb.tolist() == [
            quad_visible_in_rgb(quad, pos, quat, extrinsic.translation_m, extrinsic.rotation_matrix(),
                                K, D, 640, 360) for quad in quads
        ]


def test_optimized_discards_old_pose_and_resets_motion_on_recovery():
    runtime = DirectSpatialRuntime(udp_rx_port=0, ctrl_udp_port=0, floor_algorithm="optimized")
    try:
        packet = {"pose": [0, 1.6, 0, 0, 0, 0, 1], "status": 0, "gen": 1}
        runtime.ingest_pose_packet(dict(packet, mono_ns=1_000_000_000), 1.03)
        state = runtime.step_once(1.04)
        floor = state.z_floor_m
        assert floor is not None
        assert runtime.step_once(1.21).state_code == "TRACKING_LOST"
        runtime.ingest_pose_packet(dict(packet, mono_ns=1_100_000_000), 1.40)
        assert runtime.step_once(1.40).state_code == "TRACKING_LOST"
        runtime.ingest_pose_packet(dict(packet, mono_ns=1_400_000_000, pose=[0, 1.6, -2, 0, 0, 0, 1]), 1.41)
        runtime.ingest_pose_packet(dict(packet, mono_ns=1_395_000_000), 1.42)
        runtime.ingest_pose_packet(dict(packet, mono_ns=1_400_000_000), 1.42)
        recovered = runtime.step_once(1.43)
        assert recovered.state_code.startswith("ACTIVE")
        assert recovered.z_floor_m == floor
        assert recovered.total_distance_m == 0.0
        assert not recovered.is_moving
        assert runtime.spatial_core.pose_buffer.latest.mono_ns == 1_400_000_000
    finally:
        runtime.close()


def test_optimized_leaves_unwatched_jpeg_compressed(monkeypatch):
    runtime = DirectSpatialRuntime(udp_rx_port=0, ctrl_udp_port=0, floor_algorithm="optimized")
    try:
        def unexpected_decode(*_args):
            raise AssertionError("Se decodificó un cuadro sin visor ni grabación de video")

        monkeypatch.setattr("anda_ar_v03.direct_runtime.cv2.imdecode", unexpected_decode)
        runtime._ingest_rgb_jpeg(np.zeros(1, dtype=np.uint8), 1, 0, 1, 1920, 1080)
        assert runtime._rgb_rx_count == 1
        assert runtime.spatial_core.latest_rgb_bgr is None
    finally:
        runtime.close()

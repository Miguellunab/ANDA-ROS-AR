import numpy as np

from anda_ar_v03.calibration import load_calibration_config
from anda_ar_v03.direct_runtime import DEFAULT_PROFILE, DirectSpatialRuntime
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


def test_performance_preserves_overlap_fades_and_geometry():
    from anda_ar_v03.spatial_core import SpatialFloorCore
    from anda_ar_v03.verify_unoq_v036 import _gl_pose

    original = SpatialFloorCore(load_calibration_config(DEFAULT_PROFILE), auto_calibrate_on_lock=True)
    optimized = SpatialFloorCore(load_calibration_config(DEFAULT_PROFILE), auto_calibrate_on_lock=True,
                                 optimize_geometry=True)
    retiring_counts = []
    for idx in range(64):
        t = 10.0 + idx * 0.033
        angle = 38.0 if idx >= 20 else 0.0
        position = np.array([0.12, 0.0, 1.6])
        for core in (original, optimized):
            core.ingest_gl_pose(_gl_pose(position, angle, 55.0), round(t * 1e9), 1, 0, t)
            if idx == 20:
                heading = np.array([np.cos(np.deg2rad(angle)), np.sin(np.deg2rad(angle))])
                core._transition_track(position[:2], heading, t)
        old, new = [core.step(t) for core in (original, optimized)]
        retiring_counts.append(sum(line.is_retiring for line in old.lines_snapshot))
        assert old.quads_gl == new.quads_gl
        assert old.glasses_visible_lines == new.glasses_visible_lines
        assert old.rgb_visible_lines == new.rgb_visible_lines
        assert original.drain_logged_events() == optimized.drain_logged_events()
        old_lines = [(line.line_id, line.retire_duration_s, line.local_opacity) for line in old.lines_snapshot]
        new_lines = [(line.line_id, line.retire_duration_s, line.local_opacity) for line in new.lines_snapshot]
        assert old_lines == new_lines
    assert max(retiring_counts) > 0
    assert retiring_counts[-1] == 0


def test_light_recording_preserves_jsonl_without_video_or_rgb(tmp_path):
    import json

    path = tmp_path / "jsonl"
    runtime = DirectSpatialRuntime(udp_rx_port=0, udp_tx_port=0, ctrl_udp_port=0, status_udp_port=0,
                                   performance="optimized", record_dir=str(path), recordings_root=tmp_path)
    try:
        assert runtime._video_dir is None
        assert not runtime.spatial_core.compute_rgb_visibility
        assert runtime._pose_timeout_s == 0.45
        runtime.ingest_pose_packet({"pose": [0, 0, 0, 1, 0, 0, 0], "status": 1, "mono_ns": 1_000_000_000}, 1.0)
        state = runtime.step_once(1.0)
        assert state.quads_gl == []
        runtime._stop_evt.set()
        runtime.run()
        assert runtime._render_thread is None
    finally:
        runtime.close()

    summary = json.loads((path / "meta.json").read_text())["recording_summary"]
    assert (summary["poses"], summary["states"], summary["frames"]) == (1, 1, 0)
    runtime = DirectSpatialRuntime(udp_rx_port=0, ctrl_udp_port=0, performance="optimized",
                                   recordings_root=tmp_path)
    try:
        runtime.handle_control_dict({"cmd": "toggle_record"})
        assert runtime._recorder is not None
        assert runtime._video_dir is None
        runtime.handle_control_dict({"cmd": "toggle_record"})
        assert runtime._recorder is None
    finally:
        runtime.close()


def test_optimized_video_composes_only_after_a_new_rgb_frame(tmp_path, monkeypatch):
    import threading

    import cv2

    from anda_ar_v03 import direct_runtime

    composed = []
    submitted = threading.Event()

    def compose(snapshot, *_args, **_kwargs):
        composed.append(snapshot.latest_rgb_mono_ns)
        return np.zeros((32, 32, 3), dtype=np.uint8)

    class TestVideoRecorder:
        def __init__(self, *_args):
            pass

        def start(self):
            return True

        def submit(self, _frame):
            submitted.set()

        def close(self):
            return {}

    monkeypatch.setattr(direct_runtime, "compose_v033_dashboard", compose)
    monkeypatch.setattr(direct_runtime, "AsyncVideoRecorder", TestVideoRecorder)
    path = tmp_path / "video"
    runtime = DirectSpatialRuntime(udp_rx_port=0, udp_tx_port=0, ctrl_udp_port=0, status_udp_port=0,
                                   performance="optimized", record_dir=str(path), enable_rgb=True)
    try:
        runtime.step_once(1.0)
        runtime._render_thread = threading.Thread(target=runtime._render_loop)
        runtime._render_thread.start()
        runtime._render_evt.set()
        ok, jpeg = cv2.imencode(".jpg", np.zeros((32, 32, 3), dtype=np.uint8))
        assert ok
        runtime._ingest_rgb_jpeg(jpeg, 1, 0, 1, 32, 32)
        assert submitted.wait(3.0)
        submitted.clear()
        runtime._render_evt.set()
        assert not submitted.wait(0.2)
        assert composed == [1]
    finally:
        runtime.close()
    assert len((path / "frames.jsonl").read_text().splitlines()) == 1

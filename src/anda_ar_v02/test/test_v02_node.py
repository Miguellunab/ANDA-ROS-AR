"""Regresiones de sincronización de percepción en el nodo V0.2."""

import json
from threading import Event
from types import SimpleNamespace
import time
from unittest.mock import Mock

import numpy as np
import pytest
import rclpy
from sensor_msgs.msg import CameraInfo, Imu

from anda_ar_perception.taxonomy import CLASS_FLOOR
from anda_ar_v02 import v02_node
from anda_ar_v02.adaptive_planner import AnchoredLine
from anda_ar_v02.ground_geometry import build_initial_homography
from anda_ar_v02.v02_node import AndaV02Node, _SyncedPerceptionBundle


@pytest.fixture
def node():
    rclpy.init()
    try:
        node = AndaV02Node()
        try:
            node._on_camera_info(CameraInfo(
                width=64, height=48,
                k=[60., 0., 32., 0., 60., 24., 0., 0., 1.],
                d=[0.] * 5,
            ))
            yield node
        finally:
            node.destroy_node()
    finally:
        rclpy.shutdown()


@pytest.mark.parametrize("receive_age_s,capture_age_ns", [(2.0, 0), (0.0, 2_000_000_000)])
def test_new_raw_mask_cannot_extend_synced_mask_validity(node, receive_age_s, capture_age_ns):
    now = time.monotonic()
    stamp_ns = 5_000_000_000
    frame = node.bridge.cv2_to_imgmsg(np.zeros((48, 64, 3), dtype=np.uint8), "bgr8")
    frame.header.stamp.sec = 5
    mask = np.full((48, 64), 255, dtype=np.uint8)
    H_g2n, H_n2g = build_initial_homography(1.2, 30.)
    cam_xy = np.zeros(2)
    node._latest_raw_mask = mask
    node._latest_raw_mask_rx_mono = now
    node._latest_raw_mask_stamp_ns = stamp_ns
    node._synced_bundle = _SyncedPerceptionBundle(
        mask, mask, None, H_g2n, H_n2g, cam_xy, 0.,
        stamp_ns - capture_age_ns, now - receive_age_s,
    )
    node.tracker.process_frame = Mock(return_value=SimpleNamespace(
        valid=True, state="TRACKING", reason="test", H_g2n=H_g2n, H_n2g=H_n2g,
        cam_xy=cam_xy, fwd_xy=np.array([0., 1.]), yaw_deg=0., median_flow_px=0.,
        reset_world=False,
    ))
    node.planner.update = Mock(return_value=[object()])
    node._publish_output = Mock()

    node._on_image(frame)

    assert node._last_status_detail == "mascara_sincronizada_caducada"
    assert node._last_lines == []
    assert node._last_safe_render_mask is None

    node._synced_bundle.stamp_ns = stamp_ns
    node._synced_bundle.rx_mono = now
    node._on_image(frame)

    assert node._last_status_code == "active"
    assert node._last_lines


def test_reset_discards_mask_already_in_worker(node, monkeypatch):
    entered = Event()
    resume = Event()
    build_masks = v02_node.build_perception_masks

    def pause_mask_build(*args, **kwargs):
        entered.set()
        if not resume.wait(3):
            return None, None, None
        return build_masks(*args, **kwargs)

    monkeypatch.setattr(v02_node, "build_perception_masks", pause_mask_build)
    update_memory = Mock(wraps=node.memory.update_from_semantic_mask)
    monkeypatch.setattr(node.memory, "update_from_semantic_mask", update_memory)
    H_g2n, H_n2g = build_initial_homography(1.2, 30.)
    node.homography_history.add(1_000_000_000, time.monotonic(), H_g2n, H_n2g)
    mask = node.bridge.cv2_to_imgmsg(np.zeros((48, 64), dtype=np.uint8), "mono8")
    mask.header.stamp.sec = 1
    node._on_semantic_mask(mask)
    try:
        assert entered.wait(3)
        node._reset_all()
        assert node._latest_raw_mask is None
    finally:
        node._stop_event.set()
        resume.set()
        node._perception_worker.join(timeout=3)

    assert not node._perception_worker.is_alive()
    assert node._synced_bundle is None
    update_memory.assert_not_called()


def test_colored_segmentation_is_subscribed_only_for_debug_view(node, monkeypatch):
    debug_pub = Mock()
    debug_pub.get_subscription_count.return_value = 0
    monkeypatch.setattr(node, "debug_view_pub", debug_pub)

    node._on_debug_timer()
    assert node._segmentation_sub is None

    debug_pub.get_subscription_count.return_value = 1
    node._on_debug_timer()
    subscription = node._segmentation_sub
    assert subscription in node.subscriptions

    node._latest_seg_msg = object()
    debug_pub.get_subscription_count.return_value = 0
    node._on_debug_timer()
    assert subscription not in node.subscriptions
    assert node._latest_seg_msg is None


def test_fast_pose_is_disabled_by_default(node):
    assert node._fast is None
    assert all(sub.topic_name != "/anda/replay/imu" for sub in node.subscriptions)
    assert all(pub.topic_name != "/anda/fast/image_augmented" for pub in node.publishers)


@pytest.mark.parametrize("condition,expected", [
    ("ready", "predicted"),
    ("mask_pending", "waiting_exact_mask_pose"),
    ("approximate_pose", "waiting_exact_mask_pose"),
    ("old_mask", "floor_expired"),
    ("missing_gyro", "gyro_gap"),
    ("wrong_mask_frame", "waiting_exact_mask_pose"),
])
def test_fast_ros_projection_precedes_tracker_and_blanks_after_loss(monkeypatch, condition, expected):
    ns = 1_000_000_000
    initial = 5 * ns
    camera_frame = "camera_optical_frame"
    rclpy.init(args=["--ros-args", "-p", "fast_pose:=true"])
    try:
        node = AndaV02Node()
        try:
            info = CameraInfo(
                width=320, height=240,
                k=[300., 0., 160., 0., 300., 120., 0., 0., 1.],
                distortion_model="plumb_bob", d=[0.] * 5,
            )
            info.header.frame_id = camera_frame
            node._on_camera_info(info)

            H_g2n, H_n2g = build_initial_homography(1.2, 30.)
            floor = np.full((240, 320), 255, dtype=np.uint8)
            raw = np.full(floor.shape, CLASS_FLOOR, dtype=np.uint8)
            camera_xy = np.zeros(2)
            snap = SimpleNamespace(
                valid=True, H_g2n=H_g2n, H_n2g=H_n2g,
                cam_xy=camera_xy, fwd_xy=np.array([0., 1.]),
            )
            line = AnchoredLine(1, np.array([0., 2.]), np.array([1., 0.]), np.array([0., 1.]),
                                .35, .35, .08, 1., "active", 0., 0.)
            frame = node.bridge.cv2_to_imgmsg(np.zeros((240, 320, 3), dtype=np.uint8), "bgr8")
            frame.header.frame_id = camera_frame
            frame.header.stamp.sec = initial // ns
            for ms in (() if condition == "missing_gyro" else (0, 10, 20, 30)):
                imu = Imu()
                imu.header.frame_id = camera_frame
                imu.header.stamp.sec = initial // ns
                imu.header.stamp.nanosec = ms * 1_000_000
                imu.angular_velocity.y = 1.
                node._fast._on_imu(imu)

            node._fast.metrics_pub = Mock()
            node._fast.image_pub = Mock()
            node._publish_output = Mock()

            now = time.monotonic()
            monkeypatch.setattr(v02_node, "time", SimpleNamespace(monotonic=lambda: now, perf_counter=time.perf_counter))
            node._latest_raw_mask = raw
            node._latest_raw_mask_frame = "other" if condition == "wrong_mask_frame" else camera_frame
            node._latest_raw_mask_stamp_ns = initial + (1_000_000 if condition == "mask_pending" else 0)
            node._latest_raw_mask_rx_mono = now
            received_at = now - 0.4 if condition == "old_mask" else now
            node._synced_bundle = _SyncedPerceptionBundle(
                raw, floor, None, H_g2n, H_n2g, camera_xy, 90., initial, received_at,
            )
            pose_stamp = initial + (1_000_000 if condition == "approximate_pose" else 0)
            node.homography_history.add(pose_stamp, now, H_g2n, H_n2g)
            node._fast.accept_visual(snap, [line], initial, now)
            line.opacity = 0.0

            def report_loss(*args, **kwargs):
                assert node._fast.image_pub.publish.call_count > node._publish_output.call_count
                return SimpleNamespace(valid=False, state="LOST", reason="test_loss")

            node.tracker.process_frame = Mock(side_effect=report_loss)
            node.planner.update = Mock()
            frame.header.stamp.nanosec = 33_000_000
            node._on_image(frame)
            frame.header.stamp.nanosec = 66_000_000
            node._on_image(frame)

            before, after = [
                json.loads(call.args[0].data) for call in node._fast.metrics_pub.publish.call_args_list
            ]
            assert before["pose_status"] == expected
            assert before["visible_lines"] == int(condition == "ready")
            assert after["visible_lines"] == 0
            node.planner.update.assert_not_called()
        finally:
            node.destroy_node()
    finally:
        rclpy.shutdown()

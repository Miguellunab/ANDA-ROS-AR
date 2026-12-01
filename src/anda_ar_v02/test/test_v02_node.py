"""Regresiones de sincronización de percepción en el nodo V0.2."""

from threading import Event
from types import SimpleNamespace
import time
from unittest.mock import Mock

import numpy as np
import pytest
import rclpy
from sensor_msgs.msg import CameraInfo

from anda_ar_v02 import v02_node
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

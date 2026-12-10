import json

import cv2
import numpy as np
import pytest
import rosbag2_py
from rclpy.serialization import deserialize_message

from .__main__ import parser
from .bag import DEPTH, IMAGE, IMU, INFO, POSE
from .dataset import NS, import_dataset
from .evaluate import evaluate_run, timeline
from .metrics import stamp_ns
from .reference import Plane, References


def write_sequence(root, *, with_depth=True):
    for index in range(4):
        assert cv2.imwrite(str(root / f"rgb{index}.png"), np.zeros((48, 64, 3), np.uint8))
        if with_depth:
            depth = np.full((48, 64), 10000, dtype=np.uint16)
            depth[0, 0] = 0
            assert cv2.imwrite(str(root / f"depth{index}.png"), depth)
    origin = 1305033527
    (root / "rgb.txt").write_text("".join(f"{origin}.{i} rgb{i}.png\n" for i in range(4)))
    if with_depth:
        (root / "depth.txt").write_text("".join(f"{origin}.{i}01 depth{i}.png\n" for i in range(4)))
    (root / "groundtruth.txt").write_text("".join(f"{origin + i / 100:.2f} {i / 100} 0 0 0 0 0 1\n"
                                               for i in range(32)))
    (root / "imu.txt").write_text(f"{origin}.1 1 2 3 4 5 6\n")
    return origin


def test_import_depth_pose_and_imu_keep_timestamps_and_units(tmp_path):
    origin = write_sequence(tmp_path)
    bag = tmp_path / "test"
    args = parser().parse_args(["import", str(tmp_path), str(bag), "--intrinsics", "50", "51", "32", "24",
                               "--depth-scale", "5000", "--start", "0.1", "--seconds", "0.2"])
    manifest = import_dataset(args)
    assert manifest["counts"]["image"] == manifest["counts"]["depth"] == 2
    assert manifest["first_source_ns"] == origin * NS + NS // 10
    assert manifest["calibration"] == "known"
    reference = References(bag, read_depth=True)
    assert reference.pose_at(NS + 5_000_000)[0][0] == pytest.approx(0.105)
    assert reference.depth_at(NS)[1, 1] == 2.
    assert np.isnan(reference.depth_at(NS)[0, 0])
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag)), rosbag2_py.ConverterOptions())
    try:
        types = {stream.topic: stream.message_type for stream in (IMAGE, INFO, DEPTH, IMU, POSE)}
        samples = {}
        while reader.has_next():
            topic, raw, _ = reader.read_next()
            samples.setdefault(topic, deserialize_message(raw, types[topic]))
        assert stamp_ns(samples[IMAGE.topic]) == stamp_ns(samples[INFO.topic]) == NS
        assert stamp_ns(samples[DEPTH.topic]) == NS + 1_000_000
        assert samples[IMU.topic].angular_velocity.z == 3
        assert samples[IMU.topic].linear_acceleration.z == 6
        assert samples[IMU.topic].orientation_covariance[0] == -1
    finally:
        reader.close()


def test_import_retry_after_invalid_depth(tmp_path):
    write_sequence(tmp_path)
    bag = tmp_path / "test"
    args = parser().parse_args(["import", str(tmp_path), str(bag), "--intrinsics", "50", "51", "32", "24",
                               "--depth-scale", "5000"])
    invalid = tmp_path / "depth1.png"
    invalid.unlink()
    with pytest.raises(ValueError, match="depth1.png"):
        import_dataset(args)
    assert not bag.exists()
    assert not list(tmp_path.glob(".import-*"))


def test_import_discards_ambiguous_pose_and_allows_rgb_only(tmp_path):
    origin = write_sequence(tmp_path, with_depth=False)
    with (tmp_path / "groundtruth.txt").open("a") as file:
        file.write(f"{origin}.10 1 1 1 0 0 0 1\n")
    args = parser().parse_args(["import", str(tmp_path), str(tmp_path / "test"),
                               "--intrinsics", "50", "51", "32", "24", "--max-frames", "2"])
    counts = import_dataset(args)["counts"]
    reference = References(args.bag, read_depth=False)
    assert counts["image"] == 2 and counts["depth"] == 0
    assert reference.pose_at(NS + NS // 10)[0][0] == pytest.approx(.1)
    assert NS + NS // 10 not in reference.pose_stamps


def test_rgb_only_can_be_explicitly_approximate(tmp_path):
    write_sequence(tmp_path, with_depth=False)
    bag = tmp_path / "test"
    args = parser().parse_args(["import", str(tmp_path), str(bag), "--max-frames", "1"])
    manifest = import_dataset(args)
    assert manifest["calibration"] == "approximate"
    assert manifest["counts"]["image"] == 1
    assert manifest["k"][:6] == [64., 0., 31.5, 0., 64., 23.5]


def test_mp4_import_preserves_external_variable_frame_timestamps(tmp_path):
    video = tmp_path / "phone.mp4"
    writer = cv2.VideoWriter(str(video), cv2.VideoWriter_fourcc(*"mp4v"), 25., (64, 48))
    assert writer.isOpened()
    try:
        for value in (10, 50, 100):
            writer.write(np.full((48, 64, 3), value, dtype=np.uint8))
    finally:
        writer.release()
    pts = tmp_path / "pts.txt"
    pts.write_text("0.005\n0.041\n0.113\n")
    bag = tmp_path / "video"
    args = parser().parse_args(["import", str(video), str(bag), "--video-timestamps", str(pts)])
    manifest = import_dataset(args)
    assert manifest["calibration"] == "approximate"
    assert manifest["video_timestamps_supplied"]
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag)), rosbag2_py.ConverterOptions())
    reader.set_filter(rosbag2_py.StorageFilter(topics=[IMAGE.topic]))
    try:
        stamps = []
        while reader.has_next():
            _, raw, _ = reader.read_next()
            stamps.append(stamp_ns(deserialize_message(raw, IMAGE.message_type)))
        assert stamps == [NS, NS + 36_000_000, NS + 108_000_000]
    finally:
        reader.close()


def test_depth_plane_metrics_have_denominators_and_compensate_motion():
    class SyntheticReference:
        k = np.eye(3)
        d = np.zeros(5)

        def pose_at(self, stamp):
            return np.array([(stamp - NS) / NS, 0., 0.]), np.eye(3)

        def depth_at(self, stamp):
            return np.array([[2., 1., 2., np.nan]])

        def world_rays(self, pixels, orientation):
            return np.column_stack((pixels, np.ones(len(pixels)))) @ orientation.T

    # Ground is 2 m away along camera Z. One sample lies above it and another has unknown depth.
    plane = Plane.from_coefficients([0, 0, -1, 2])
    reference = SyntheticReference()
    rows = [
        {"frame": i, "stamp_ns": NS * (i + 1), "v02_tracking_state": "TRACKING", "v02_tracking_valid": "True",
         "v02_visible_line_geometry": json.dumps([{"id": 1, "created_s": 1., "center_px": [2.-i/2, 0],
                                                  "pixels": [[1, 0], [2, 0], [3, 0]]}])}
        for i in range(2)
    ]
    _, summary = evaluate_run(reference, plane, rows)
    assert summary["line_drift_m_p95"] == pytest.approx(0.)
    assert summary["line_step_m_samples"] == 1
    assert summary["depth_checked_pixels"] == 4
    assert summary["occluded_pixels"] == 2
    assert summary["occluded_pixel_pct"] == 50.


def test_tracking_timeline_distinguishes_complete_and_censored_losses():
    rows = [
        {"stamp_ns": i * NS, "v02_tracking_state": state, "v02_tracking_valid": str(state == "TRACKING")}
        for i, state in enumerate(("TRACKING", "LOST", "TRACKING", "", "LOST", "TRACKING", "LOST"))
    ]
    assert timeline(rows) == {"loss_events": 3, "recoveries": 1, "censored_losses": 2,
                              "recovery_p95_s": 1., "recovery_s": [1.], "recovery_lower_bound_s": [1.]}

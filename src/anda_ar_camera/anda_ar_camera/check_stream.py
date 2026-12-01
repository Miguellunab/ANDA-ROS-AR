"""Measure the delivered stream without recording frames."""
import argparse
from collections import Counter
import json
import statistics
import time
import zlib

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image


def header_key(message):
    stamp = message.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec, message.header.frame_id


class StreamCheck(Node):
    def __init__(self):
        super().__init__("anda_stream_check")
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, "/camera/image_raw", self.image, qos)
        self.create_subscription(CameraInfo, "/camera/camera_info", self.info, qos)
        self.images = {}
        self.infos = {}
        self.arrivals = []
        self.stamps = []
        self.ages = []
        self.signatures = set()

    def image(self, message):
        stamp, frame = header_key(message)
        self.arrivals.append(time.monotonic())
        self.stamps.append(stamp)
        self.ages.append((self.get_clock().now().nanoseconds - stamp) / 1e6)
        self.images[stamp, frame] = (message.width, message.height, message.encoding)
        # Sample the payload to distinguish a live stream from repeated frames.
        self.signatures.add(zlib.crc32(message.data[::4096]))

    def info(self, message):
        self.infos[header_key(message)] = (message.width, message.height, bool(message.k[0]))

    def has_matching_calibration(self):
        return any(
            self.infos[key][:2] == dimensions[:2] and self.infos[key][2]
            for key, dimensions in self.images.items()
            if key in self.infos
        )

    def report(self):
        intervals = [
            (current - previous) * 1000
            for previous, current in zip(self.arrivals, self.arrivals[1:])
        ]
        paired = sum(
            self.infos[key][:2] == dimensions[:2]
            for key, dimensions in self.images.items()
            if key in self.infos
        )
        modes = Counter(
            f"{width}x{height} {encoding}" for width, height, encoding in self.images.values()
        )
        return {
            "image_count": len(self.arrivals),
            "camera_info_count": len(self.infos),
            "matched_header_and_size": paired,
            "received_fps": round(len(intervals) * 1000 / sum(intervals), 2) if intervals else None,
            "max_arrival_gap_ms": round(max(intervals), 2) if intervals else None,
            "median_header_age_ms": round(statistics.median(self.ages), 2) if self.ages else None,
            "max_header_age_ms": round(max(self.ages), 2) if self.ages else None,
            "non_increasing_stamps": sum(
                current <= previous for previous, current in zip(self.stamps, self.stamps[1:])
            ),
            "zero_stamps": self.stamps.count(0),
            "modes": modes,
            "frame_ids": sorted({frame for _, frame in self.images}),
            "calibrated_camera_info": sum(calibrated for _, _, calibrated in self.infos.values()),
            "distinct_payload_samples": len(self.signatures),
        }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=10.0)
    parser.add_argument(
        "--require-calibrated", action="store_true",
        help="fail unless at least one calibrated CameraInfo matches an image stamp and size",
    )
    args = parser.parse_args()
    if not 0 < args.seconds < float("inf"):
        parser.error("--seconds must be positive and finite")

    rclpy.init(args=[])
    try:
        node = StreamCheck()
        try:
            deadline = time.monotonic() + args.seconds
            while (remaining := deadline - time.monotonic()) > 0:
                rclpy.spin_once(node, timeout_sec=remaining)
            report = node.report()
            print(json.dumps(report, indent=2))
            if (
                report["image_count"] < 2
                or report["matched_header_and_size"] == 0
                or report["zero_stamps"]
                or report["non_increasing_stamps"]
                or (args.require_calibrated and not node.has_matching_calibration())
            ):
                raise SystemExit(1)
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()

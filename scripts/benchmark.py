#!/usr/bin/env python3
"""Mide FPS y edad de las imágenes recibidas en el dominio ROS de ANDA."""

import argparse
import json
import math
import statistics
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image


class StreamSamples:
    def __init__(self, node, topic):
        self.clock = node.get_clock()
        self.arrivals = []
        self.ages_ms = []
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(Image, topic, self.record, qos)

    def record(self, message):
        self.arrivals.append(time.monotonic())
        stamp = message.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        age_ns = self.clock.now().nanoseconds - stamp_ns
        if stamp_ns > 0 and age_ns >= 0:
            self.ages_ms.append(age_ns / 1e6)

    def report(self):
        return stream_report(self.arrivals, self.ages_ms)


def percentile95(samples):
    return sorted(samples)[math.ceil(0.95 * len(samples)) - 1] if samples else None


def stream_report(arrivals, ages_ms):
    count = len(arrivals)
    elapsed = arrivals[-1] - arrivals[0] if count > 1 else 0
    return {
        "frames": count,
        "fps": round((count - 1) / elapsed, 2) if elapsed else None,
        "latency_samples": len(ages_ms),
        "latency_p50_ms": round(statistics.median(ages_ms), 2) if ages_ms else None,
        "latency_p95_ms": round(percentile95(ages_ms), 2) if ages_ms else None,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=15.0)
    args = parser.parse_args()
    if not 0 < args.seconds < math.inf:
        parser.error("--seconds debe ser positivo y finito")

    rclpy.init(args=[])
    node = Node("anda_benchmark")
    try:
        streams = {
            topic: StreamSamples(node, topic)
            for topic in ("/camera/image_raw", "/anda/image_augmented")
        }
        deadline = time.monotonic() + args.seconds
        while (remaining := deadline - time.monotonic()) > 0:
            rclpy.spin_once(node, timeout_sec=remaining)
        report = {topic: stream.report() for topic, stream in streams.items()}
        print(json.dumps(report, indent=2))
        return int(any(data["frames"] < 2 or not data["latency_samples"] for data in report.values()))
    except (KeyboardInterrupt, ExternalShutdownException):
        return 130
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())

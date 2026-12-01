"""Recopila la telemetría publicada por ANDA y la asocia por timestamp."""

import json
import math
import statistics
import time
from collections import Counter, defaultdict

from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from benchmark import percentile95, stream_report


def stamp_ns(message):
    stamp = message.header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class Samples:
    def __init__(self, node, video=None):
        self.sent = []
        self.augmented = []
        self.telemetry = {"perception": [], "v02": []}
        self.subscriptions = [
            node.create_subscription(Image, "/anda/image_augmented", self.on_augmented, qos_profile_sensor_data),
            node.create_subscription(String, "/anda/perception_metrics", self.on_perception, 30),
            node.create_subscription(String, "/anda/v02_metrics", self.on_v02, 30),
        ]
        self.video = video

    def ready(self):
        return all(sub.get_publisher_count() for sub in self.subscriptions)

    def on_input(self, message, now):
        self.sent.append((stamp_ns(message), now))

    def on_augmented(self, message):
        self.augmented.append((stamp_ns(message), time.monotonic()))
        if self.video is not None:
            self.video.write(message)

    def on_perception(self, message):
        self.telemetry["perception"].append((json.loads(message.data), time.monotonic()))

    def on_v02(self, message):
        self.telemetry["v02"].append((json.loads(message.data), time.monotonic()))

    def results(self):
        # Los headers repetidos o inválidos no permiten atribuir una salida a un frame.
        exact = defaultdict(set)
        legacy = defaultdict(set)
        for index, (stamp, _) in enumerate(self.sent):
            if stamp <= 0:
                continue
            exact[stamp].add(index)
            sec, nsec = divmod(stamp, 1_000_000_000)
            legacy[round(sec + nsec * 1e-9, 6)].add(index)
            legacy[round(float(stamp) * 1e-9, 6)].add(index)

        def match(table, key):
            choices = table.get(key, ())
            return next(iter(choices)) if len(choices) == 1 else None

        rows = [
            {"frame": index, "stamp_ns": stamp, "sent_s": round(now - self.sent[0][1], 6),
             "augmented_latency_ms": None, "perception_latency_ms": None,
             "perception": {}, "v02": {}}
            for index, (stamp, now) in enumerate(self.sent)
        ]
        for stamp, received in self.augmented:
            index = match(exact, stamp)
            if index is not None and rows[index]["augmented_latency_ms"] is None:
                rows[index]["augmented_latency_ms"] = round((received - self.sent[index][1]) * 1000, 3)
        unmatched = {}
        for stream, samples in self.telemetry.items():
            unmatched[stream] = 0
            for payload, received in samples:
                if "stamp_ns" in payload:
                    index = match(exact, payload["stamp_ns"])
                else:
                    index = match(legacy, payload.get("stamp_sec"))
                if index is None or rows[index][stream]:
                    unmatched[stream] += 1
                    continue
                rows[index][stream] = payload
                if stream == "perception":
                    rows[index]["perception_latency_ms"] = round((received - self.sent[index][1]) * 1000, 3)

        summary = summarize(rows)
        summary["augmented_unmatched_messages"] = len(self.augmented) - len(values(rows, "augmented_latency_ms"))
        summary["ambiguous_input_frames"] = len(rows) - sum(len(indices) == 1 for indices in exact.values())
        for stream, arrivals, latency in (
            ("input", [now for _, now in self.sent], []),
            ("augmented", [now for _, now in self.augmented], values(rows, "augmented_latency_ms")),
            ("perception", [now for _, now in self.telemetry["perception"]], values(rows, "perception_latency_ms")),
        ):
            summary.update({f"{stream}_{key}": value for key, value in stream_report(arrivals, latency).items()})
        summary.update({f"{key}_unmatched_messages": value for key, value in unmatched.items()})
        return rows, summary


def values(rows, field):
    return [value for row in rows if (value := row.get(field)) is not None and math.isfinite(value)]


def percentage(numerator, denominator):
    return round(100 * numerator / denominator, 2) if denominator else None


def mean(samples):
    return round(statistics.mean(samples), 3) if samples else None


def p95(samples):
    return round(percentile95(samples), 3) if samples else None


def box_motion(previous, current):
    def centers(boxes):
        return sorted((y + height / 2, x + width / 2) for x, y, width, height in boxes)

    return max(math.dist(a, b) for a, b in zip(centers(previous), centers(current)))


def summarize(rows):
    perception = [row["perception"] for row in rows if row["perception"]]
    tracking = [row["v02"] for row in rows if row["v02"]]
    with_lines = [sample for sample in tracking if sample.get("visible_lines", 0) > 0]
    visible = values(tracking, "visible_lines")
    pairs = [(a["v02"], b["v02"]) for a, b in zip(rows, rows[1:]) if a["v02"] and b["v02"]]
    line_pairs = [(a["visible_lines"], b["visible_lines"]) for a, b in pairs
                  if "visible_lines" in a and "visible_lines" in b]
    boxes = [(a.get("visible_line_boxes_px"), b.get("visible_line_boxes_px")) for a, b in pairs]
    shifts = [box_motion(a, b) for a, b in boxes if a and b and len(a) == len(b)]
    dropped = sum(row["augmented_latency_ms"] is None for row in rows)
    lost_entries = sum(a.get("tracking_valid") is True and b.get("tracking_state") == "LOST" for a, b in pairs)
    valid = [sample for sample in tracking if sample.get("tracking_valid") is True]
    return {
        "augmented_missing_pct": percentage(dropped, len(rows)),
        "perception_matched_frames": len(perception),
        "v02_matched_frames": len(tracking),
        "v02_coverage_pct": percentage(len(tracking), len(rows)),
        "inference_p95_ms": p95(values(perception, "inference_ms")),
        "perception_total_p95_ms": p95(values(perception, "total_ms")),
        "perception_confidence_mean": mean(values(perception, "mean_confidence")),
        "floor_ratio_mean": mean(values(tracking, "floor_ratio")),
        "process_p95_ms": p95(values(tracking, "process_ms")),
        "tracker_p95_ms": p95([n for n in values(tracking, "tracker_ms") if n > 0]),
        "planner_p95_ms": p95(values(tracking, "planner_ms")),
        "render_p95_ms": p95(values(tracking, "render_ms")),
        "mask_capture_age_p95_ms": p95(values(tracking, "mask_capture_age_ms")),
        "tracking_unavailable_pct": percentage(len(tracking) - len(valid), len(tracking)),
        "tracking_lost_pct": percentage(sum(sample.get("tracking_state") == "LOST" for sample in tracking), len(tracking)),
        "tracking_loss_entries": lost_entries,
        "inliers_mean": mean(values(valid, "inliers")),
        "tracker_reprojection_p95_px": p95(values([s for s in valid if s.get("inliers", 0) > 0], "reproj_err_px")),
        "planned_lines_mean": mean(values(tracking, "planned_lines")),
        "visible_lines_mean": mean(visible),
        "visible_lines_pct": percentage(len(with_lines), len(visible)),
        "visible_count_change_pct": percentage(sum(a != b for a, b in line_pairs), len(line_pairs)),
        "visible_toggle_pct": percentage(sum(bool(a) != bool(b) for a, b in line_pairs), len(line_pairs)),
        "visible_box_motion_p95_px": p95(shifts),
        "visible_box_motion_pairs": len(shifts),
        "line_count_pairs": len(line_pairs),
        "status_counts": dict(Counter(sample.get("status", "unknown") for sample in tracking)),
    }

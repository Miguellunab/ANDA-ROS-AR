"""Regresiones de asociación y estabilidad en Replay Lab."""

from unittest.mock import Mock

from .metrics import Samples, summarize


def test_join_legacy_and_nanosecond_headers_without_using_duplicate_stamps():
    samples = Samples(Mock())
    samples.sent = [(1_000_001_234, 10.0), (2_000_000_000, 10.1), (2_000_000_000, 10.2)]
    samples.augmented = [(1_000_001_234, 10.025), (2_000_000_000, 10.3)]
    samples.telemetry["perception"] = [({"stamp_sec": 1.000001, "inference_ms": 8.0}, 10.01)]
    samples.telemetry["v02"] = [({"stamp_ns": 1_000_001_234, "visible_lines": 1}, 10.02)]

    rows, summary = samples.results()
    assert rows[0]["augmented_latency_ms"] == 25.0
    assert rows[0]["perception_latency_ms"] == 10.0
    assert rows[1]["augmented_latency_ms"] is None
    assert rows[2]["augmented_latency_ms"] is None
    assert summary["perception_matched_frames"] == 1
    assert summary["v02_matched_frames"] == 1
    assert summary["ambiguous_input_frames"] == 2


def test_line_motion_and_tracking_loss_only_use_adjacent_source_frames():
    def measurement(state, boxes):
        return {
            "perception": {}, "augmented_latency_ms": 20.0,
            "v02": {
                "tracking_valid": state == "TRACKING",
                "tracking_state": state,
                "visible_lines": len(boxes),
                "visible_line_boxes_px": boxes,
            },
        }

    summary = summarize([
        measurement("TRACKING", [[10, 25, 4, 4]]),
        measurement("TRACKING", [[13, 29, 4, 4]]),
        measurement("LOST", []),
        {"perception": {}, "v02": {}, "augmented_latency_ms": None},
        measurement("TRACKING", [[90, 11, 4, 4]]),
    ])
    assert summary["tracking_loss_entries"] == 1
    assert summary["tracking_lost_pct"] == 25
    assert summary["line_count_pairs"] == 2
    assert summary["visible_toggle_pct"] == 50
    assert summary["visible_box_motion_pairs"] == 1
    assert summary["visible_box_motion_p95_px"] == 5

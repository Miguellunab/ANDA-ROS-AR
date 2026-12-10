import json

import numpy as np
import pytest

from replay_lab.reference import Plane

from optimization_lab.annotations import add_event, raster_mask, validate_masks
from optimization_lab.config import check_groups, resolve
from optimization_lab.evidence import overlay_counts, semantic_counts
from optimization_lab.media import compute_frame_schedule, format_panel_status
from optimization_lab.report import report
from optimization_lab.tracker_node import GroundPose


def test_baseline_profile_and_overrides():
    matrix = {"baseline": {}, "trial": {"perception": {"confidence_threshold": 0.7}, "tracker": {"min_inliers": 18}}}
    reference = resolve(matrix, "baseline")
    trial = resolve(matrix, "trial")
    assert (reference["perception"]["input_width"], reference["perception"]["target_fps"]) == (256, 10.0)
    assert reference["tracker"]["min_inliers"] == 12
    assert trial["tracker"]["min_inliers"] == 18
    assert trial["perception"]["confidence_threshold"] == 0.7
    with pytest.raises(ValueError, match="desconocidos"):
        resolve({"baseline": {}, "trial": {"v02": {"semantic_mask_topic": "ref"}}}, "trial")


def test_rejects_shared_recording_across_splits():
    cases = [{"split": "tune", "group": "phone-1"}, {"split": "holdout", "group": "phone-1"}]
    with pytest.raises(ValueError, match="más de un split"):
        check_groups(cases)
    check_groups([cases[0], {"split": "diagnostic", "group": "phone-1"}])


def test_annotation_recording_and_coordinate_system(tmp_path):
    bag = tmp_path / "bag"
    bag.mkdir()
    (bag / "dataset.json").write_text('{"first_source_ns": 1000000000, "last_source_ns": 2300000000}')
    add_event(tmp_path, 0.2, 0.8, "planning", "Línea cruza el borde")
    add_event(tmp_path, 1.3, None, "tracking", "Pérdida al final")
    notes = json.loads((tmp_path / "annotations.json").read_text())
    assert [note["end_s"] for note in notes["events"]] == [0.8, 1.3]
    with pytest.raises(ValueError, match="intervalo|Intervalo"):
        add_event(tmp_path, 1.4, None, "tracking", "Fuera")
    entry = {"start_s": 0.5, "end_s": 0.5,
             "polygons": [{"class": "floor", "points": [[0, 1], [1, 1], [1, 0.5], [0, 0.5]]}]}
    validate_masks([entry])
    assert raster_mask([entry], 0.4, (10, 10)) is None
    mask = raster_mask([entry], 0.5, (10, 10))
    assert mask[9, 2] == 1 and mask[0, 2] == 255
    with pytest.raises(ValueError, match="solaparse"):
        validate_masks([entry, entry])


def test_floor_and_overlay_use_observed_labels_and_deduplicate():
    reference = np.array([[1, 3, 255], [1, 4, 2]], dtype=np.uint8)
    mask = np.array([[1, 1, 1], [0, 4, 2]], dtype=np.uint8)
    assert semantic_counts(mask, reference) == {
        "floor_tp": 1, "floor_fp": 1, "floor_fn": 1, "semantic_pixels": 5,
    }
    assert overlay_counts([{"pixels": [[0, 0], [1, 0], [2, 0]]}, {"pixels": [[1, 0], [2, 1]]}], reference) == {
        "overlay_checked": 3, "overlay_samples": 4, "overlay_nonfloor": 2, "overlay_obstacle": 1,
    }


def test_reference_pose_projects_world_point_and_preserves_anchor():
    plane = Plane.from_coefficients([0, 0, 1, 0])
    # La cámara mira +Y mundial, con +X a la derecha y +Z mundial arriba.
    rotation = np.array([[1., 0., 0.], [0., 0., 1.], [0., -1., 0.]])
    first = np.array([0., 0., 1.2]), rotation
    later = np.array([0.2, 0.3, 1.2]), rotation
    anchor = np.array([0.4, 2.0, 1.0])
    reference = GroundPose(plane, first)
    for pose in (first, later):
        snapshot = reference.snapshot(pose, reset=pose is first)
        expected = rotation.T @ (np.array([0.4, 2.0, 0.0]) - pose[0])
        np.testing.assert_allclose(snapshot.H_g2n @ anchor, expected)
        np.testing.assert_allclose(snapshot.H_n2g @ expected, anchor)
        assert snapshot.cam_height_m == 1.2
        assert snapshot.reset_world is (pose is first)


def test_report_flags_visibility_and_safety_even_if_fps_improves(tmp_path):
    fields = {"case": "test", "control": "normal"}
    baseline = {"config": "baseline", **fields,
                "metrics": {"negative_line_pct": 0, "visible_lines_pct": 50, "augmented_fps": 10}}
    trial = {"config": "trial", **fields,
             "metrics": {"negative_line_pct": 1, "visible_lines_pct": 15, "augmented_fps": 30}}
    report(tmp_path, {"split": "tune"}, [baseline, trial])
    delta = json.loads((tmp_path / "summary.json").read_text())["comparisons"][0]
    assert set(delta["review"]) == {"negative_line_pct", "visible_lines_pct"}
    assert delta["deltas"]["augmented_fps"] == 20
    assert "line_drift_m_p95" in delta["unmeasured"]


def test_negative_evidence_alerts_for_baseline_alone(tmp_path):
    run = {"case": "water", "control": "normal", "config": "baseline", "repeat": 1,
           "metrics": {"negative_line_frames": 2, "observable_lines": 10, "negative_line_pct": 20.0}}
    report(tmp_path, {"split": "negative"}, [run])
    result = json.loads((tmp_path / "summary.json").read_text())
    assert result["absolute_negative_alerts"][0]["negative_line_frames"] == 2
    assert "2/10" in (tmp_path / "report.md").read_text()


def test_real_speed_schedule_and_status_formatting():
    # Timestamps irregulares: 0.0s, 0.1s, 0.4s -> dt mediano = 0.2s -> duración total = 0.6s
    stamps = [1_000_000_000, 1_100_000_000, 1_400_000_000]
    sched_1x = compute_frame_schedule(stamps, out_fps=30.0, speed=1.0)
    assert len(sched_1x) == 18  # 0.6s * 30fps
    assert sched_1x[0] == 0
    assert sched_1x[3] == 1  # t=0.10s
    assert sched_1x[12] == 2  # t=0.40s
    sched_half = compute_frame_schedule(stamps, out_fps=30.0, speed=0.5)
    assert len(sched_half) == 36  # 1.2s * 30fps

    txt_miss, _ = format_panel_status(False, {"status": "lost", "visible": 0})
    assert "SIN SALIDA" in txt_miss
    txt_hid, _ = format_panel_status(True, {"status": "no_safe_floor", "reason": "sin_corredor_libre", "visible": 0})
    assert "OCULTO" in txt_hid and "sin_corredor_libre" in txt_hid
    txt_act, _ = format_panel_status(True, {"status": "active", "reason": "ok", "visible": 4})
    assert "ACTIVO (4 lin)" == txt_act

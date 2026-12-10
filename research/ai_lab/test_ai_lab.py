"""Pruebas unitarias para ANDA AI Lab (taxonomía, métricas y ablación)."""

from __future__ import annotations

from pathlib import Path
import sys

import numpy as np

LAB_ROOT = Path(__file__).resolve().parent
PERCEPTION_ROOT = LAB_ROOT.parents[1] / "src" / "anda_ar_perception"
for p in (str(LAB_ROOT), str(PERCEPTION_ROOT)):
    if p not in sys.path:
        sys.path.insert(0, p)

from anda_ar_perception.taxonomy import CLASS_FLOOR, CLASS_OBSTACLE, CLASS_PERSON, CLASS_UNKNOWN, CLASS_WALL  # noqa: E402
from dataset_mappings import (  # noqa: E402
    ADE20K_STAIR_IDS_0BASED,
    COCOSTUFF_TO_ANDA_LUT,
    IGNORE_LABEL,
    SUNRGBD37_TO_ANDA_LUT,
    build_reduced_superclass_matrix,
    collapse_anda_mask,
    collapse_superclass_probs,
    map_ade20k_raw_to_anda,
)
from evaluate_models import metrics_from_confusion, update_confusion  # noqa: E402


def test_sunrgbd_and_cocostuff_luts_valid():
    assert SUNRGBD37_TO_ANDA_LUT[0] == IGNORE_LABEL
    assert SUNRGBD37_TO_ANDA_LUT[2] == CLASS_FLOOR
    assert SUNRGBD37_TO_ANDA_LUT[1] == CLASS_WALL
    assert SUNRGBD37_TO_ANDA_LUT[31] == CLASS_PERSON
    assert SUNRGBD37_TO_ANDA_LUT[5] == CLASS_OBSTACLE
    assert np.all((SUNRGBD37_TO_ANDA_LUT[1:38] >= 0) & (SUNRGBD37_TO_ANDA_LUT[1:38] <= 4))

    assert COCOSTUFF_TO_ANDA_LUT[255] == IGNORE_LABEL
    assert COCOSTUFF_TO_ANDA_LUT[0] == CLASS_PERSON
    assert COCOSTUFF_TO_ANDA_LUT[116] == CLASS_FLOOR  # floor-tile
    assert COCOSTUFF_TO_ANDA_LUT[148] == CLASS_FLOOR  # road
    assert COCOSTUFF_TO_ANDA_LUT[160] == CLASS_OBSTACLE  # stairs
    assert COCOSTUFF_TO_ANDA_LUT[172] == CLASS_WALL  # wall-other
    assert np.all((COCOSTUFF_TO_ANDA_LUT[:182] >= 0) & (COCOSTUFF_TO_ANDA_LUT[:182] <= 4))


def test_ade20k_raw_mapping_keeps_stairs_as_obstacle():
    raw = np.array([[0, 4, 13, 54, 60]], dtype=np.uint8)  # 0=ignore, 4->3(floor), 13->12(person), 54->53(stairs)
    mapped = map_ade20k_raw_to_anda(raw)
    assert mapped[0, 0] == IGNORE_LABEL
    assert mapped[0, 1] == CLASS_FLOOR
    assert mapped[0, 2] == CLASS_PERSON
    assert mapped[0, 3] == CLASS_OBSTACLE
    assert mapped[0, 4] == CLASS_OBSTACLE
    assert 53 in ADE20K_STAIR_IDS_0BASED


def test_collapse_mask_and_probs_consistency():
    mask5 = np.array([[0, 1, 2, 3, 4, IGNORE_LABEL]], dtype=np.uint8)
    m4 = collapse_anda_mask(mask5, 4)
    assert m4.tolist() == [[0, 1, 2, 2, 3, IGNORE_LABEL]]
    m3 = collapse_anda_mask(mask5, 3)
    assert m3.tolist() == [[0, 1, 2, 2, 2, IGNORE_LABEL]]
    m2 = collapse_anda_mask(mask5, 2)
    assert m2.tolist() == [[IGNORE_LABEL, 1, 0, 0, 0, IGNORE_LABEL]]

    probs5 = np.array([0.05, 0.20, 0.35, 0.30, 0.10], dtype=np.float32)[:, None, None]
    p3 = collapse_superclass_probs(probs5, 3)
    assert p3.shape == (3, 1, 1)
    assert np.isclose(p3.sum(), 1.0)
    assert np.isclose(p3[2, 0, 0], 0.75)

    mat3 = build_reduced_superclass_matrix(3)
    assert mat3.shape == (3, 150)
    assert np.all(mat3.sum(axis=0) == 1.0)


def test_safety_metrics_calculation():
    gt = np.array([[1, 1, 3, 3, 2, 4, IGNORE_LABEL]], dtype=np.uint8)
    pred = np.array([[1, 3, 1, 3, 2, 4, 1]], dtype=np.uint8)
    cm = np.zeros((5, 5), dtype=np.int64)
    update_confusion(cm, gt, pred, 5)
    m = metrics_from_confusion(
        cm,
        stair_stats={"stair_pixels": 10, "fp_floor_pixels": 2},
        person_img_stats={"gt_images": 4, "detected_images": 3},
    )
    assert np.isclose(m["floor_iou"], 1.0 / 3.0, atol=1e-4)
    assert np.isclose(m["fp_floor_on_obstacle_rate"], 0.5, atol=1e-4)
    assert np.isclose(m["fp_floor_on_wall_rate"], 0.0, atol=1e-4)
    assert np.isclose(m["fp_floor_on_person_rate"], 0.0, atol=1e-4)
    assert np.isclose(m["fp_floor_on_stairs_rate"], 0.2, atol=1e-4)
    assert np.isclose(m["person_image_recall"], 0.75, atol=1e-4)

"""Regresiones sintéticas para pares con cámaras asimétricas."""

import json
from types import SimpleNamespace

import cv2
import numpy as np

import calibrate
from capture import pair_samples
from depth import disparity
from timing import nearest_deltas


def test_pairs_are_one_to_one_and_keep_signed_delivery_delta():
    usb = [({"seq": i, "host_rx_ns": ms * 10**6, "image": f"u{i}"}, None)
           for i, ms in enumerate((10, 25, 40))]
    csi = [({"seq": i, "host_rx_ns": ms * 10**6, "image": f"c{i}"}, None)
           for i, ms in enumerate((5, 24))]
    assert pair_samples(usb, csi, 10) == [
        {"usb": "u1", "csi": "c1", "csi_minus_usb_rx_ms": -1},
        {"usb": "u0", "csi": "c0", "csi_minus_usb_rx_ms": -5},
    ]
    assert np.allclose(nearest_deltas(np.array([0, 10, 30]) * 10**6, np.array([5, 24]) * 10**6),
                       [5, -5, -6])


def test_stereo_rectification_recovers_extrinsics_with_distinct_modes(tmp_path, monkeypatch):
    pattern = (9, 6)
    grid = calibrate.board(pattern, .025)
    modes = [{"size": [640, 480]}, {"size": [800, 450]}]
    matrices = [np.array([[520., 0, 313], [0, 510, 242], [0, 0, 1]]),
                np.array([[690., 0, 417], [0, 645, 231], [0, 0, 1]])]
    ds = [np.array([-.12, .025, .001, 0., 0.]), np.array([.04, .03, 0., -.001, 0.])]
    expected_r = cv2.Rodrigues(np.array([.02, -.03, .015]))[0]
    expected_t = np.array([-.095, .002, .001])
    sides = ("usb", "csi")
    sessions = list(range(12))
    paths = [tmp_path / f"{side}.json" for side in sides]
    for path, side, mode, k, d in zip(paths, sides, modes, matrices, ds):
        calibrate.write_json(path, {"schema": 1, "side": side, "model": "pinhole/plumb_bob",
                                    "camera_mode": mode, "K": k.tolist(), "D": d.tolist()})

    def corners(index, side, *_):
        r = np.array([-.32 + index * .057, .16 * np.sin(index), -.09 + .018 * index])
        t = np.array([-.23 + .1 * (index % 4), -.19 + .12 * (index // 4), .61 + .04 * index])
        offset = sides.index(side)
        if offset:
            r = cv2.Rodrigues(expected_r @ cv2.Rodrigues(r)[0])[0]
            t = expected_r @ t + expected_t
        points, _ = cv2.projectPoints(grid, r, t, matrices[offset], ds[offset])
        return points[::-1].copy() if offset and index % 2 else points

    monkeypatch.setattr(calibrate, "corners", corners)
    monkeypatch.setattr(calibrate, "load_capture", lambda _: {
        "cameras": dict(zip(sides, modes)), "pairs": [{"usb": "usb", "csi": "csi"}],
    })
    out = tmp_path / "stereo.json"
    calibrate.stereo(SimpleNamespace(
        usb_intrinsics=paths[0], csi_intrinsics=paths[1], sessions=sessions, out=out,
        canvas=(640, 480), max_rms_px=1.5, max_vertical_px=2.,
    ), pattern, grid)
    result = json.loads(out.read_text())
    assert np.allclose(result["R_csi_from_usb"], expected_r, atol=1e-4)
    assert np.allclose(result["T_csi_from_usb_m"], expected_t, atol=1e-4)
    assert max(view["vertical_error_p95_px"] for view in result["views"]) < .01


def test_bidirectional_depth_rejects_invalid_support():
    random = np.random.default_rng(12)
    left = random.integers(0, 256, (64, 160), np.uint8)
    right = np.zeros_like(left)
    right[:, :-8] = left[:, 8:]
    support = np.ones(left.shape, bool)
    support_right = support.copy()
    support_right[20:40, 60:80] = False
    d, valid = disparity(left, right, support, support_right, 32)
    assert np.nanmedian(d) == 8
    assert not valid[22:38, 69:86].any()
    assert np.isnan(d[~valid]).all()

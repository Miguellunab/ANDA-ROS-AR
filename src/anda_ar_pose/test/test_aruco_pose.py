"""Pruebas unitarias para el estimador de pose ArUco, desambiguación, filtro 1-Euro y overlay."""

from __future__ import annotations

from pathlib import Path
import unittest

import cv2
import numpy as np
import yaml

from anda_ar_pose.aruco_math import (
    OneEuroFilterSE3,
    T_to_rvec_tvec,
    generate_marker_image,
    get_dictionary,
    invert_se3,
    marker_object_points,
    rotation_angle_deg,
    rvec_tvec_to_T,
    select_ippe_disambiguated,
)
from anda_ar_pose.aruco_pose_node import ArucoTracker


def load_workspace_calibration() -> tuple[int, int, np.ndarray, np.ndarray]:
    calib_path = Path(__file__).resolve().parents[3] / "calibration" / "webcam.yaml"
    if calib_path.is_file():
        data = yaml.safe_load(calib_path.read_text(encoding="utf-8"))
        w = int(data["image_width"])
        h = int(data["image_height"])
        K = np.asarray(data["camera_matrix"]["data"], dtype=np.float64).reshape(3, 3)
        D = np.asarray(data["distortion_coefficients"]["data"], dtype=np.float64)
        return w, h, K, D
    K = np.array([[650.0, 0.0, 320.0], [0.0, 650.0, 240.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    D = np.array([0.12, -0.34, 0.01, -0.003, 0.0], dtype=np.float64)
    return 640, 480, K, D


def render_synthetic_marker_bgr(
    width: int,
    height: int,
    K: np.ndarray,
    D: np.ndarray,
    T_cam_marker: np.ndarray,
    marker_size: float = 0.15,
    marker_id: int = 0,
) -> np.ndarray:
    """Renderiza una escena 640x480 con marcador ArUco y distorsión óptica real."""
    dictionary = get_dictionary("DICT_4X4_50")
    marker_gray = generate_marker_image(dictionary, marker_id, 400, border_bits=1)
    pad = 60
    tile_size = marker_gray.shape[0] + 2 * pad
    tile = np.full((tile_size, tile_size, 3), 240, dtype=np.uint8)
    tile[pad : pad + marker_gray.shape[0], pad : pad + marker_gray.shape[1]] = cv2.cvtColor(
        marker_gray, cv2.COLOR_GRAY2BGR
    )

    phys_pad = marker_size * (pad / marker_gray.shape[0])
    half_tile = marker_size / 2.0 + phys_pad
    tile_pts_3d = np.array(
        [
            [-half_tile, half_tile, 0.0],
            [half_tile, half_tile, 0.0],
            [half_tile, -half_tile, 0.0],
            [-half_tile, -half_tile, 0.0],
        ],
        dtype=np.float64,
    )
    tile_px = np.array(
        [[0.0, 0.0], [tile_size - 1, 0.0], [tile_size - 1, tile_size - 1], [0.0, tile_size - 1]],
        dtype=np.float32,
    )

    rvec, tvec = T_to_rvec_tvec(T_cam_marker)
    ideal_proj, _ = cv2.projectPoints(tile_pts_3d, rvec, tvec, K, np.zeros(5))
    H = cv2.getPerspectiveTransform(tile_px, ideal_proj.reshape(4, 2).astype(np.float32))

    ideal_img = np.full((height, width, 3), 180, dtype=np.uint8)
    warped = cv2.warpPerspective(
        tile, H, (width, height), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_TRANSPARENT
    )
    mask = cv2.warpPerspective(
        np.full((tile_size, tile_size), 255, dtype=np.uint8), H, (width, height), flags=cv2.INTER_NEAREST
    )
    ideal_img[mask > 0] = warped[mask > 0]

    if np.any(np.abs(D) > 1e-12):
        uu, vv = np.meshgrid(np.arange(width, dtype=np.float64), np.arange(height, dtype=np.float64))
        pts_d = np.stack([uu.ravel(), vv.ravel()], axis=1).reshape(-1, 1, 2)
        pts_u = cv2.undistortPoints(pts_d, K, D, P=K).reshape(height, width, 2)
        return cv2.remap(
            ideal_img,
            pts_u[:, :, 0].astype(np.float32),
            pts_u[:, :, 1].astype(np.float32),
            interpolation=cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_REPLICATE,
        )
    return ideal_img


def make_pose_cam_marker(tilt_deg: float, yaw_deg: float, distance_m: float, lateral_x: float = 0.0) -> np.ndarray:
    """Construye T_cam_marker con marcador inclinado mirando hacia la cámara."""
    tx = np.deg2rad(tilt_deg)
    ty = np.deg2rad(yaw_deg)
    Rx = np.array([[1.0, 0.0, 0.0], [0.0, np.cos(tx), -np.sin(tx)], [0.0, np.sin(tx), np.cos(tx)]])
    Ry = np.array([[np.cos(ty), 0.0, np.sin(ty)], [0.0, 1.0, 0.0], [-np.sin(ty), 0.0, np.cos(ty)]])
    R_base = np.diag([1.0, -1.0, -1.0])
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R_base @ Ry @ Rx
    T[:3, 3] = np.array([lateral_x, 0.0, distance_m], dtype=np.float64)
    return T


class TestArucoPose(unittest.TestCase):
    def test_synthetic_pose_accuracy_and_overlay(self) -> None:
        w, h, K, D = load_workspace_calibration()
        T_cam_marker_gt = make_pose_cam_marker(tilt_deg=25.0, yaw_deg=10.0, distance_m=1.1, lateral_x=-0.08)
        T_marker_cam_gt = invert_se3(T_cam_marker_gt)

        bgr = render_synthetic_marker_bgr(w, h, K, D, T_cam_marker_gt, marker_size=0.15, marker_id=0)
        tracker = ArucoTracker(dictionary_name="DICT_4X4_50", marker_id=0, marker_size=0.15, use_filter=False)
        res = tracker.process_bgr_frame(bgr, K, D, stamp_sec=1.0, draw_debug=True)

        self.assertTrue(res.valid)
        self.assertEqual(res.reason, "ok")
        self.assertIsNotNone(res.debug_bgr)
        self.assertEqual(res.debug_bgr.shape, (h, w, 3))
        self.assertLess(res.reproj_error_px, 1.0)

        pos_est = np.array(res.position_m, dtype=np.float64)
        pos_gt = T_marker_cam_gt[:3, 3]
        pos_err_mm = float(np.linalg.norm(pos_est - pos_gt) * 1000.0)
        self.assertLess(pos_err_mm, 5.0)

        T_est = invert_se3(tracker.T_prev_cam_marker)
        rot_err_deg = rotation_angle_deg(T_marker_cam_gt[:3, :3], T_est[:3, :3])
        self.assertLess(rot_err_deg, 1.0)

        diff_img = np.abs(res.debug_bgr.astype(np.int16) - bgr.astype(np.int16))
        self.assertGreater(int(np.count_nonzero(diff_img.sum(axis=2) > 20)), 200)

    def test_lost_marker_and_uncalibrated_behavior(self) -> None:
        w, h, K, D = load_workspace_calibration()
        blank = np.full((h, w, 3), 128, dtype=np.uint8)
        tracker = ArucoTracker()

        res_uncal = tracker.process_bgr_frame(blank, None, None, stamp_sec=1.0, draw_debug=True)
        self.assertFalse(res_uncal.valid)
        self.assertEqual(res_uncal.reason, "uncalibrated")

        res_lost = tracker.process_bgr_frame(blank, K, D, stamp_sec=1.1, draw_debug=True)
        self.assertFalse(res_lost.valid)
        self.assertEqual(res_lost.reason, "marker_not_found")
        self.assertIsNone(res_lost.position_m)

    def test_ippe_disambiguation_continuity(self) -> None:
        w, h, K, D = load_workspace_calibration()
        T_near = make_pose_cam_marker(tilt_deg=2.0, yaw_deg=0.0, distance_m=1.2)
        obj_pts = marker_object_points(0.15)
        rv, tv = T_to_rvec_tvec(T_near)
        img_pts, _ = cv2.projectPoints(obj_pts, rv, tv, K, D)
        ret, rvecs, tvecs, reproj = cv2.solvePnPGeneric(
            obj_pts, img_pts.reshape(4, 2), K, D, flags=cv2.SOLVEPNP_IPPE_SQUARE
        )
        self.assertGreaterEqual(ret, 2)
        # Simular inversión del orden si la solución 1 fuera la continua respecto a T_near
        swapped = select_ippe_disambiguated(
            [rvecs[1], rvecs[0]],
            [tvecs[1], tvecs[0]],
            np.array([reproj.ravel()[0], reproj.ravel()[0] * 1.1]),
            T_prev=T_near,
            ratio_threshold=2.2,
        )
        self.assertIsNotNone(swapped)
        T_sel, _, _, _ = swapped
        self.assertLess(rotation_angle_deg(T_near[:3, :3], T_sel[:3, :3]), 1.0)

    def test_one_euro_filter_smoothing_and_reset(self) -> None:
        filt = OneEuroFilterSE3()
        T0 = np.eye(4, dtype=np.float64)
        T1 = np.eye(4, dtype=np.float64)
        T1[:3, 3] = np.array([0.05, 0.0, 0.0])

        out0 = filt.update(T0, 1.0)
        out1 = filt.update(T1, 1.033)
        self.assertTrue(np.allclose(out0[:3, 3], [0.0, 0.0, 0.0]))
        self.assertGreater(out1[0, 3], 0.0)
        self.assertLess(out1[0, 3], 0.05)

        filt.reset()
        out_reset = filt.update(T1, 2.0)
        self.assertTrue(np.allclose(out_reset[:3, 3], [0.05, 0.0, 0.0]))


if __name__ == "__main__":
    unittest.main()

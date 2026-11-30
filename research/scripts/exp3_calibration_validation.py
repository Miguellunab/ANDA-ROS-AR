"""Experimento 3: Validación matemática de calibración de cámara (ANDA-ROS-AR).

Compara y cuantifica:
1. Tablero de ajedrez (9x6 completo) vs ChArUco (7x5, vistas parciales en bordes).
2. Muestras escasas/centrales (8 vistas) vs diversas/periféricas (24 vistas):
   RMS in-sample vs error real out-of-sample en periferia y error de pose ArUco.
3. Cambio de resolución tras calibrar (640x480 -> 1280x960 y 640x480 -> 1280x720 16:9).
4. Error de escala de impresión (94%): patrón de calibración vs marcador ArUco.
5. Desplazamiento de focal por autoenfoque (+5%).
6. Validación de pipeline ChArUco real con imágenes sintéticas distorsionadas en OpenCV 4.6.0.
7. Generación y validación de archivo YAML compatible con ROS camera_info_manager.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Dict, List, Tuple

import cv2
import numpy as np
import yaml
from scipy.spatial.transform import Rotation

from aruco_compat import (
    create_aruco_detector,
    create_charuco_board_compat,
    create_detector_parameters,
    detect_markers_compat,
    get_dictionary,
    marker_object_points,
    rotation_angle_deg,
    rvec_tvec_to_T,
    T_to_rvec_tvec,
)
from exp1_pose_estimation import D_DEFAULT, K_DEFAULT, MARKER_SIZE, make_pose_cam_marker

OUT_DIR = Path("/home/miguel/Documentos/anda-aruco-research/outputs")
OUT_DIR.mkdir(parents=True, exist_ok=True)

IMG_W, IMG_H = 640, 480


def make_chessboard_obj(cols: int = 9, rows: int = 6, square_m: float = 0.025) -> np.ndarray:
    obj = np.zeros((cols * rows, 3), dtype=np.float32)
    grid = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2)
    obj[:, :2] = (grid - np.array([(cols - 1) / 2.0, (rows - 1) / 2.0])) * square_m
    return obj


def make_charuco_grid_obj(squares_x: int = 7, squares_y: int = 5, square_m: float = 0.035) -> np.ndarray:
    cols, rows = squares_x - 1, squares_y - 1  # esquinas internas (6x4 = 24)
    return make_chessboard_obj(cols, rows, square_m)


def project_board_views(
    obj_pts: np.ndarray,
    poses_specs: List[Tuple[float, float, float, float, float, float]],
    K: np.ndarray,
    D: np.ndarray,
    width: int,
    height: int,
    allow_partial: bool,
    min_pts: int,
    noise_px: float,
    rng: np.random.Generator,
) -> Tuple[List[np.ndarray], List[np.ndarray]]:
    """Proyecta vistas del tablero y añade ruido gaussiano de detección."""
    obj_list = []
    img_list = []
    margin = 8.0
    for tx, ty, tz, rx, ry, rz in poses_specs:
        R = Rotation.from_euler("xyz", [rx, ry, rz], degrees=True).as_matrix()
        rvec, _ = cv2.Rodrigues(R)
        tvec = np.array([[tx], [ty], [tz]], dtype=np.float64)
        proj, _ = cv2.projectPoints(obj_pts.astype(np.float64), rvec, tvec, K, D)
        uv = proj.reshape(-1, 2)
        inside = (
            (uv[:, 0] >= margin)
            & (uv[:, 0] <= width - margin)
            & (uv[:, 1] >= margin)
            & (uv[:, 1] <= height - margin)
        )
        if not allow_partial:
            if not np.all(inside):
                continue
            sel = np.ones(len(uv), dtype=bool)
        else:
            if int(np.sum(inside)) < min_pts:
                continue
            sel = inside
        noisy = uv[sel] + rng.normal(0.0, noise_px, size=(int(np.sum(sel)), 2))
        obj_list.append(obj_pts[sel].astype(np.float32))
        img_list.append(noisy.astype(np.float32))
    return obj_list, img_list


def evaluate_calibration(
    K_est: np.ndarray,
    D_est: np.ndarray,
    K_gt: np.ndarray,
    D_gt: np.ndarray,
    width: int = IMG_W,
    height: int = IMG_H,
) -> Dict:
    """Evalúa error out-of-sample sobre toda la imagen y sobre la periferia + pose ArUco."""
    # Rejilla densa de evaluación sobre rayos 3D conocidos a Z=1.5 m
    xs = np.linspace(-0.78, 0.78, 15)
    ys = np.linspace(-0.56, 0.56, 11)
    gx, gy = np.meshgrid(xs, ys)
    pts_3d = np.stack([gx.ravel(), gy.ravel(), np.full(gx.size, 1.5)], axis=1)
    uv_gt, _ = cv2.projectPoints(pts_3d, np.zeros((3, 1)), np.zeros((3, 1)), K_gt, D_gt)
    uv_gt = uv_gt.reshape(-1, 2)
    in_bounds = (
        (uv_gt[:, 0] >= 0) & (uv_gt[:, 0] < width) & (uv_gt[:, 1] >= 0) & (uv_gt[:, 1] < height)
    )
    pts_3d = pts_3d[in_bounds]
    uv_gt = uv_gt[in_bounds]

    uv_est, _ = cv2.projectPoints(pts_3d, np.zeros((3, 1)), np.zeros((3, 1)), K_est, D_est)
    uv_est = uv_est.reshape(-1, 2)
    err = np.linalg.norm(uv_est - uv_gt, axis=1)

    # Periferia: r > 0.75 * r_max desde el centro
    cx_gt, cy_gt = K_gt[0, 2], K_gt[1, 2]
    r_max = math.hypot(width / 2.0, height / 2.0)
    r_pts = np.hypot(uv_gt[:, 0] - cx_gt, uv_gt[:, 1] - cy_gt)
    periph_mask = r_pts >= 0.70 * r_max

    # Error de pose ArUco en una esquina del campo de visión (x=0.35, z=1.2, tilt=25°)
    T_gt = make_pose_cam_marker(25.0, 10.0, 1.2, lateral_x=0.35)
    r_gt, t_gt = T_to_rvec_tvec(T_gt)
    obj_m = marker_object_points(MARKER_SIZE)
    corners_obs, _ = cv2.projectPoints(obj_m, r_gt, t_gt, K_gt, D_gt)
    _, rvecs, tvecs, _ = cv2.solvePnPGeneric(
        obj_m, corners_obs.reshape(4, 2), K_est, D_est, flags=cv2.SOLVEPNP_IPPE_SQUARE
    )
    T_est = rvec_tvec_to_T(rvecs[0], tvecs[0])

    return {
        "out_of_sample_rmse_px": round(float(np.sqrt(np.mean(err ** 2))), 3),
        "periphery_rmse_px": round(float(np.sqrt(np.mean(err[periph_mask] ** 2))), 3) if np.any(periph_mask) else None,
        "fx_err_px": round(float(K_est[0, 0] - K_gt[0, 0]), 2),
        "fy_err_px": round(float(K_est[1, 1] - K_gt[1, 1]), 2),
        "cx_err_px": round(float(K_est[0, 2] - K_gt[0, 2]), 2),
        "cy_err_px": round(float(K_est[1, 2] - K_gt[1, 2]), 2),
        "k1_est": round(float(D_est.ravel()[0]), 4),
        "k2_est": round(float(D_est.ravel()[1]), 4),
        "aruco_periph_rot_err_deg": round(rotation_angle_deg(T_gt[:3, :3], T_est[:3, :3]), 3),
        "aruco_periph_trans_err_mm": round(float(np.linalg.norm(T_gt[:3, 3] - T_est[:3, 3]) * 1000.0), 2),
    }


def experiment_patterns_and_diversity(rng: np.random.Generator) -> Dict:
    chess_obj = make_chessboard_obj(9, 6, 0.025)
    charuco_obj = make_charuco_grid_obj(7, 5, 0.035)

    # 8 poses centrales y poco inclinadas (error típico de principiante)
    central_8 = [
        (0.02 * i - 0.07, 0.015 * ((i % 3) - 1), 0.55 + 0.03 * (i % 3), (i % 2) * 5.0 - 2.5, (i % 3 - 1) * 4.0, i * 2.0)
        for i in range(8)
    ]

    # 24 poses diversas cubriendo centro, 4 esquinas, bordes e inclinaciones ±35 deg
    diverse_24 = [
        (0.0, 0.0, 0.48, 0.0, 0.0, 0.0),
        (0.0, 0.0, 0.65, 28.0, 0.0, 5.0),
        (0.0, 0.0, 0.65, -28.0, 0.0, -5.0),
        (0.0, 0.0, 0.65, 0.0, 32.0, 8.0),
        (0.0, 0.0, 0.65, 0.0, -32.0, -8.0),
        (-0.20, -0.15, 0.52, 18.0, -22.0, 12.0),
        (0.20, -0.15, 0.52, 18.0, 22.0, -12.0),
        (-0.20, 0.15, 0.52, -18.0, -22.0, -12.0),
        (0.20, 0.15, 0.52, -18.0, 22.0, 12.0),
        (-0.26, 0.0, 0.50, 10.0, -30.0, 25.0),
        (0.26, 0.0, 0.50, -10.0, 30.0, -25.0),
        (0.0, -0.20, 0.50, 32.0, 8.0, 15.0),
        (0.0, 0.20, 0.50, -32.0, -8.0, -15.0),
        (-0.14, -0.10, 0.38, 12.0, -15.0, 40.0),
        (0.14, 0.10, 0.38, -12.0, 15.0, -40.0),
        (-0.22, -0.17, 0.44, 24.0, -18.0, 85.0),
        (0.22, 0.17, 0.44, -24.0, 18.0, -85.0),
        (0.05, -0.05, 0.85, 22.0, 25.0, 10.0),
        (-0.05, 0.05, 0.85, -22.0, -25.0, -10.0),
        (-0.28, -0.20, 0.45, 5.0, -10.0, 0.0),
        (0.28, -0.20, 0.45, 5.0, 10.0, 0.0),
        (-0.28, 0.20, 0.45, -5.0, -10.0, 0.0),
        (0.28, 0.20, 0.45, -5.0, 10.0, 0.0),
        (0.0, 0.0, 0.42, 35.0, -20.0, 18.0),
    ]

    # 24 poses válidas para ajedrez completo (manteniendo todas las esquinas dentro pero cerca de bordes)
    chess_valid_24 = [
        (0.0, 0.0, 0.55, 0.0, 0.0, 0.0),
        (0.0, 0.0, 0.65, 28.0, 0.0, 5.0),
        (0.0, 0.0, 0.65, -28.0, 0.0, -5.0),
        (0.0, 0.0, 0.65, 0.0, 30.0, 8.0),
        (0.0, 0.0, 0.65, 0.0, -30.0, -8.0),
        (-0.14, -0.11, 0.55, 18.0, -22.0, 12.0),
        (0.14, -0.11, 0.55, 18.0, 22.0, -12.0),
        (-0.14, 0.11, 0.55, -18.0, -22.0, -12.0),
        (0.14, 0.11, 0.55, -18.0, 22.0, 12.0),
        (-0.18, 0.0, 0.58, 10.0, -28.0, 20.0),
        (0.18, 0.0, 0.58, -10.0, 28.0, -20.0),
        (0.0, -0.13, 0.58, 30.0, 8.0, 12.0),
        (0.0, 0.13, 0.58, -30.0, -8.0, -12.0),
        (-0.12, -0.09, 0.45, 12.0, -15.0, 35.0),
        (0.12, 0.09, 0.45, -12.0, 15.0, -35.0),
        (-0.16, -0.12, 0.56, 20.0, -15.0, 65.0),
        (0.16, 0.12, 0.56, -20.0, 15.0, -65.0),
        (0.05, -0.05, 0.85, 22.0, 25.0, 10.0),
        (-0.05, 0.05, 0.85, -22.0, -25.0, -10.0),
        (-0.18, -0.13, 0.58, 5.0, -10.0, 0.0),
        (0.18, -0.13, 0.58, 5.0, 10.0, 0.0),
        (-0.18, 0.13, 0.58, -5.0, -10.0, 0.0),
        (0.18, 0.13, 0.58, -5.0, 10.0, 0.0),
        (0.0, 0.0, 0.48, 32.0, -20.0, 18.0),
    ]

    scenarios = [
        ("chessboard_8_central", chess_obj, central_8, False, 54),
        ("chessboard_24_same_aggressive_poses", chess_obj, diverse_24, False, 54),
        ("chessboard_24_valid_diverse", chess_obj, chess_valid_24, False, 54),
        ("charuco_24_diverse_partial", charuco_obj, diverse_24, True, 8),
    ]
    out = {}
    for name, obj, poses, allow_partial, min_pts in scenarios:
        obj_list, img_list = project_board_views(
            obj, poses, K_DEFAULT, D_DEFAULT, IMG_W, IMG_H, allow_partial, min_pts, 0.25, rng
        )
        rms_in, K_est, D_est, _, _ = cv2.calibrateCamera(
            obj_list, img_list, (IMG_W, IMG_H), None, None
        )
        metrics = evaluate_calibration(K_est, D_est, K_DEFAULT, D_DEFAULT)
        metrics["views_used"] = len(obj_list)
        metrics["rms_in_sample_px"] = round(float(rms_in), 4)
        out[name] = metrics
    return out


def test_real_charuco_image_pipeline() -> Dict:
    """Verifica en OpenCV 4.6.0 el detector ChArUco real sobre imágenes sintéticas distorsionadas."""
    dictionary = get_dictionary(cv2.aruco.DICT_4X4_50)
    board = create_charuco_board_compat(7, 5, 0.035, 0.026, dictionary)
    board_img = board.draw((700, 500), marginSize=20, borderBits=1)
    board_bgr = cv2.cvtColor(board_img, cv2.COLOR_GRAY2BGR)

    # Poses variadas para probar detección e interpolación ChArUco
    poses = [
        (0.0, 0.0, 0.48, 0.0, 0.0, 0.0),
        (0.05, -0.04, 0.52, 22.0, -15.0, 8.0),
        (-0.08, 0.06, 0.54, -20.0, 18.0, -10.0),
        (-0.15, -0.10, 0.46, 15.0, -22.0, 20.0),
        (0.15, 0.10, 0.46, -15.0, 22.0, -20.0),
        (0.0, 0.0, 0.62, 28.0, 12.0, -5.0),
    ]
    phys_w = 7 * 0.035
    phys_h = 5 * 0.035
    # En board.draw, el origen del tablero está en (0, 0, 0) esquina sup-izq -> centramos para la cámara
    board_corners_3d = np.array(
        [[0.0, 0.0, 0.0], [phys_w, 0.0, 0.0], [phys_w, phys_h, 0.0], [0.0, phys_h, 0.0]],
        dtype=np.float64,
    )
    board_px = np.array([[20, 20], [680, 20], [680, 480], [20, 480]], dtype=np.float32)

    params = create_detector_parameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    detector = create_aruco_detector(dictionary, params)

    all_charuco_corners = []
    all_charuco_ids = []
    for tx, ty, tz, rx, ry, rz in poses:
        R = Rotation.from_euler("xyz", [rx, ry, rz], degrees=True).as_matrix()
        rvec, _ = cv2.Rodrigues(R)
        tvec = np.array([[tx - phys_w / 2.0], [ty - phys_h / 2.0], [tz]], dtype=np.float64)
        ideal_uv, _ = cv2.projectPoints(board_corners_3d, rvec, tvec, K_DEFAULT, np.zeros(5))
        H = cv2.getPerspectiveTransform(board_px, ideal_uv.reshape(4, 2).astype(np.float32))
        ideal_img = cv2.warpPerspective(board_bgr, H, (IMG_W, IMG_H), borderValue=(220, 220, 220))
        uu, vv = np.meshgrid(np.arange(IMG_W, dtype=np.float64), np.arange(IMG_H, dtype=np.float64))
        pts_u = cv2.undistortPoints(
            np.stack([uu.ravel(), vv.ravel()], axis=1).reshape(-1, 1, 2), K_DEFAULT, D_DEFAULT, P=K_DEFAULT
        ).reshape(IMG_H, IMG_W, 2)
        dist_img = cv2.remap(ideal_img, pts_u[:, :, 0].astype(np.float32), pts_u[:, :, 1].astype(np.float32), cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        gray = cv2.cvtColor(dist_img, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = detect_markers_compat(gray, detector)
        if ids is not None and len(ids) >= 4:
            ret, ch_corners, ch_ids = cv2.aruco.interpolateCornersCharuco(
                corners, ids, gray, board, cameraMatrix=K_DEFAULT, distCoeffs=D_DEFAULT
            )
            if ret >= 6:
                all_charuco_corners.append(ch_corners)
                all_charuco_ids.append(ch_ids)

    rms, K_ch, D_ch, _, _ = cv2.aruco.calibrateCameraCharuco(
        all_charuco_corners, all_charuco_ids, board, (IMG_W, IMG_H), None, None
    )
    return {
        "charuco_views_calibrated": len(all_charuco_corners),
        "charuco_rms_px": round(float(rms), 4),
        "fx_err_px": round(float(K_ch[0, 0] - K_DEFAULT[0, 0]), 2),
        "fy_err_px": round(float(K_ch[1, 1] - K_DEFAULT[1, 1]), 2),
    }


def test_resolution_scale_and_autofocus(rng: np.random.Generator) -> Dict:
    obj_m = marker_object_points(MARKER_SIZE)
    T_gt = make_pose_cam_marker(25.0, 5.0, 1.2)
    r_gt, t_gt = T_to_rvec_tvec(T_gt)

    # --- 1) Cambio de resolución: 640x480 -> 1280x960 (mismo FOV 4:3) vs 1280x720 (recorte 16:9) ---
    K_1280_960 = K_DEFAULT.copy()
    K_1280_960[:2, :] *= 2.0  # fx, fy, cx, cy x2 exacto
    obs_960, _ = cv2.projectPoints(obj_m, r_gt, t_gt, K_1280_960, D_DEFAULT)
    obs_960 = obs_960.reshape(4, 2)

    # 1a. Usar K_640x480 sin reescalar en imagen 1280x960
    _, rv, tv, _ = cv2.solvePnPGeneric(obj_m, obs_960, K_DEFAULT, D_DEFAULT, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    T_unscaled = rvec_tvec_to_T(rv[0], tv[0])

    # 1b. Reescalado isotrópico correcto x2
    _, rv, tv, _ = cv2.solvePnPGeneric(obj_m, obs_960, K_1280_960, D_DEFAULT, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    T_scaled = rvec_tvec_to_T(rv[0], tv[0])

    # 1c. Caso 1280x720 (recorte vertical 16:9 de un sensor 4:3 1280x960): cy cambia por -120 px, fy NO se multiplica por 720/480!
    K_1280_720_true = K_1280_960.copy()
    K_1280_720_true[1, 2] -= 120.0  # recorte centrado verticalmente
    obs_720, _ = cv2.projectPoints(obj_m, r_gt, t_gt, K_1280_720_true, D_DEFAULT)
    obs_720 = obs_720.reshape(4, 2)
    K_wrong_aspect = K_DEFAULT.copy()
    K_wrong_aspect[0, :] *= (1280.0 / 640.0)
    K_wrong_aspect[1, :] *= (720.0 / 480.0)  # ERROR común al reescalar fy por 1.5!
    _, rv, tv, _ = cv2.solvePnPGeneric(obj_m, obs_720, K_wrong_aspect, D_DEFAULT, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    T_wrong_aspect = rvec_tvec_to_T(rv[0], tv[0])

    # --- 2) Error de escala en impresión (94%, típico "Ajustar a página") ---
    chess_true = make_chessboard_obj(9, 6, 0.025)
    chess_94 = make_chessboard_obj(9, 6, 0.025 * 0.94)  # usuario mide o declara mal
    poses_12 = [
        (0.0, 0.0, 0.55, 20.0, -15.0, 5.0),
        (-0.15, -0.10, 0.50, 25.0, 15.0, -10.0),
        (0.15, 0.10, 0.50, -25.0, -15.0, 10.0),
        (0.0, 0.15, 0.48, -28.0, 5.0, 20.0),
        (0.0, -0.15, 0.48, 28.0, -5.0, -20.0),
        (0.18, 0.0, 0.52, 5.0, 28.0, 15.0),
        (-0.18, 0.0, 0.52, -5.0, -28.0, -15.0),
        (0.0, 0.0, 0.72, 15.0, 20.0, 0.0),
    ]
    # Las imágenes observadas vienen del tablero físico encogido (chess_94), pero el usuario declara chess_true (0.025m)
    obj_real, img_obs = project_board_views(chess_94, poses_12, K_DEFAULT, D_DEFAULT, IMG_W, IMG_H, False, 54, 0.0, rng)
    obj_declared = [chess_true for _ in obj_real]
    _, K_scaled_board, D_scaled_board, _, tvecs_calib = cv2.calibrateCamera(
        obj_declared, img_obs, (IMG_W, IMG_H), None, None
    )

    # Error cuando el marcador ArUco se imprime al 94% (0.141 m en vez de 0.150 m) pero el código asume 0.150 m
    obj_marker_94 = marker_object_points(MARKER_SIZE * 0.94)
    obs_marker_94, _ = cv2.projectPoints(obj_marker_94, r_gt, t_gt, K_DEFAULT, D_DEFAULT)
    _, rv, tv, _ = cv2.solvePnPGeneric(obj_m, obs_marker_94.reshape(4, 2), K_DEFAULT, D_DEFAULT, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    T_marker_94 = rvec_tvec_to_T(rv[0], tv[0])

    # --- 3) Desplazamiento de autoenfoque (+5% en fx, fy) ---
    K_af = K_DEFAULT.copy()
    K_af[0, 0] *= 1.05
    K_af[1, 1] *= 1.05
    obs_af, _ = cv2.projectPoints(obj_m, r_gt, t_gt, K_af, D_DEFAULT)
    _, rv, tv, _ = cv2.solvePnPGeneric(obj_m, obs_af.reshape(4, 2), K_DEFAULT, D_DEFAULT, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    T_af = rvec_tvec_to_T(rv[0], tv[0])

    return {
        "resolution_1280x960_unscaled_K": {
            "trans_err_mm": round(float(np.linalg.norm(T_gt[:3, 3] - T_unscaled[:3, 3]) * 1000.0), 1),
            "rot_err_deg": round(rotation_angle_deg(T_gt[:3, :3], T_unscaled[:3, :3]), 2),
        },
        "resolution_1280x960_scaled_2x_K": {
            "trans_err_mm": round(float(np.linalg.norm(T_gt[:3, 3] - T_scaled[:3, 3]) * 1000.0), 4),
            "rot_err_deg": round(rotation_angle_deg(T_gt[:3, :3], T_scaled[:3, :3]), 4),
        },
        "resolution_1280x720_wrong_fy_1_5x": {
            "trans_err_mm": round(float(np.linalg.norm(T_gt[:3, 3] - T_wrong_aspect[:3, 3]) * 1000.0), 1),
            "rot_err_deg": round(rotation_angle_deg(T_gt[:3, :3], T_wrong_aspect[:3, :3]), 2),
        },
        "print_scale_94pct_on_calib_board": {
            "max_K_diff_px": round(float(np.max(np.abs(K_scaled_board - K_DEFAULT))), 5),
            "max_D_diff": round(float(np.max(np.abs(D_scaled_board.ravel() - D_DEFAULT))), 6),
            "calib_tvec_z_ratio": round(float(tvecs_calib[0][2, 0] / poses_12[0][2]), 4),
        },
        "print_scale_94pct_on_aruco_marker": {
            "trans_err_mm": round(float(np.linalg.norm(T_gt[:3, 3] - T_marker_94[:3, 3]) * 1000.0), 2),
            "depth_ratio_est_over_true": round(float(T_marker_94[2, 3] / T_gt[2, 3]), 4),
            "rot_err_deg": round(rotation_angle_deg(T_gt[:3, :3], T_marker_94[:3, :3]), 3),
        },
        "autofocus_plus5pct_focal": {
            "trans_err_mm": round(float(np.linalg.norm(T_gt[:3, 3] - T_af[:3, 3]) * 1000.0), 2),
            "depth_ratio_est_over_true": round(float(T_af[2, 3] / T_gt[2, 3]), 4),
            "rot_err_deg": round(rotation_angle_deg(T_gt[:3, :3], T_af[:3, :3]), 3),
        },
    }


def write_and_validate_ros_yaml(K: np.ndarray, D: np.ndarray) -> str:
    """Genera un archivo YAML 100% compatible con ROS 2 camera_info_manager."""
    P = np.zeros((3, 4), dtype=np.float64)
    P[:3, :3] = K
    data = {
        "image_width": IMG_W,
        "image_height": IMG_H,
        "camera_name": "anda_webcam_640x480",
        "camera_matrix": {
            "rows": 3,
            "cols": 3,
            "data": [round(float(x), 6) for x in K.ravel()],
        },
        "distortion_model": "plumb_bob",
        "distortion_coefficients": {
            "rows": 1,
            "cols": 5,
            "data": [round(float(x), 6) for x in D.ravel()],
        },
        "rectification_matrix": {
            "rows": 3,
            "cols": 3,
            "data": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        },
        "projection_matrix": {
            "rows": 3,
            "cols": 4,
            "data": [round(float(x), 6) for x in P.ravel()],
        },
    }
    yaml_path = OUT_DIR / "sample_camera_info.yaml"
    yaml_path.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
    loaded = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
    assert loaded["distortion_model"] == "plumb_bob"
    assert len(loaded["camera_matrix"]["data"]) == 9
    assert len(loaded["distortion_coefficients"]["data"]) == 5
    assert len(loaded["projection_matrix"]["data"]) == 12
    return str(yaml_path)


def main() -> None:
    rng = np.random.default_rng(42)
    patterns = experiment_patterns_and_diversity(rng)
    charuco_real = test_real_charuco_image_pipeline()
    res_scale_af = test_resolution_scale_and_autofocus(rng)
    yaml_path = write_and_validate_ros_yaml(K_DEFAULT, D_DEFAULT)

    payload = {
        "ground_truth": {"width": IMG_W, "height": IMG_H, "K": K_DEFAULT.tolist(), "D": D_DEFAULT.tolist()},
        "patterns_and_diversity": patterns,
        "real_charuco_image_pipeline": charuco_real,
        "resolution_scale_and_autofocus": res_scale_af,
        "sample_ros_yaml_path": yaml_path,
    }
    out_path = OUT_DIR / "exp3_results.json"
    out_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    print(f"[exp3] Guardado {out_path}")
    print("[exp3] Comparativa patrones/diversidad:")
    for k, v in patterns.items():
        print(f"  {k}: views={v['views_used']}, rms_in={v['rms_in_sample_px']}px, out_rmse={v['out_of_sample_rmse_px']}px, periph={v['periphery_rmse_px']}px, aruco_trans={v['aruco_periph_trans_err_mm']}mm")
    print("[exp3] ChArUco real:", charuco_real)
    print("[exp3] Resolución/Escala/AF:", json.dumps(res_scale_af, indent=2))


if __name__ == "__main__":
    main()

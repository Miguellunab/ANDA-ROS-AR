"""Experimento 1: Validación matemática de estimación de pose ArUco (ANDA-ROS-AR).

Evalúa:
1. Orden exacto de esquinas de detectMarkers() vs marker_object_points().
2. Identidades SE(3), Rodrigues <-> Matriz <-> Cuaternión, OpenCV <-> ROS REP-103.
3. solvePnP / solvePnPGeneric (SOLVEPNP_IPPE_SQUARE) vs ITERATIVE vs SQPNP.
4. Ambigüedad planar frontal (0-5 deg), razón de error e2/e1 y desambiguación temporal/normal.
5. Barridos de ángulo, distancia y ruido de esquinas (semilla fija).
6. Pipeline completo sobre imagen sintética 640x480 con distorsión Brown-Conrady y
   refinamiento de esquinas (NONE, SUBPIX, CONTOUR, APRILTAG).
"""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
from typing import Dict, List, Tuple

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from aruco_compat import (
    R_CV_FROM_ROS,
    R_ROS_FROM_CV,
    create_aruco_detector,
    create_detector_parameters,
    detect_markers_compat,
    get_dictionary,
    invert_se3,
    marker_object_points,
    render_synthetic_distorted_scene,
    reprojection_error_px,
    rotation_angle_deg,
    rotmat_to_quat_xyzw,
    rvec_tvec_to_T,
    T_to_rvec_tvec,
)

OUT_DIR = Path("/home/miguel/Documentos/anda-aruco-research/outputs")
OUT_DIR.mkdir(parents=True, exist_ok=True)

MARKER_SIZE = 0.15
K_DEFAULT = np.array(
    [
        [615.0, 0.0, 318.0],
        [0.0, 617.0, 242.0],
        [0.0, 0.0, 1.0],
    ],
    dtype=np.float64,
)
D_DEFAULT = np.array([-0.28, 0.09, 0.001, -0.001, -0.02], dtype=np.float64)


def make_pose_cam_marker(tilt_deg: float, yaw_deg: float, distance_m: float, lateral_x: float = 0.0) -> np.ndarray:
    """Construye T_cam_marker: marcador mirando hacia la cámara (+Z_marker hacia -Z_cam) con tilt y yaw."""
    # En pose base frontal: ejes del marcador alineados con imagen (+X der, +Y arriba, +Z hacia cámara)
    # Eso corresponde a rotar 180 deg respecto a X para pasar de marco marcador (+Y arriba, +Z sale)
    # a marco cámara (+Y abajo, +Z entra).
    R_base = np.diag([1.0, -1.0, -1.0])
    # Rotar el marcador alrededor de su eje X (inclinación respecto a cámara) y Z/Y
    R_tilt = Rotation.from_euler("yx", [yaw_deg, tilt_deg], degrees=True).as_matrix()
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R_base @ R_tilt
    T[:3, 3] = np.array([lateral_x, 0.0, distance_m], dtype=np.float64)
    return T


def verify_corner_order_and_identities() -> Dict:
    """Verifica orden de esquinas detectMarkers e identidades matemáticas SE(3)/REP-103."""
    T_cam_marker = make_pose_cam_marker(tilt_deg=0.0, yaw_deg=0.0, distance_m=1.0)
    img, gt_corners = render_synthetic_distorted_scene(
        640, 480, K_DEFAULT, np.zeros(5), T_cam_marker, marker_size=MARKER_SIZE, marker_id=0
    )
    dictionary = get_dictionary(cv2.aruco.DICT_4X4_50)
    params = create_detector_parameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    detector = create_aruco_detector(dictionary, params)
    corners, ids, _ = detect_markers_compat(img, detector)
    assert ids is not None and int(ids[0][0]) == 0, "No se detectó el marcador ID 0"
    det = corners[0].reshape(4, 2)
    corner_errors = np.linalg.norm(det - gt_corners, axis=1)
    assert np.all(corner_errors < 0.8), f"Orden de esquinas no coincide: {corner_errors}"

    # Verificar estimatePoseSingleMarkers (si existe en 4.6) vs solvePnPGeneric IPPE_SQUARE
    obj_pts = marker_object_points(MARKER_SIZE)
    ret, rvecs, tvecs, reproj_errs = cv2.solvePnPGeneric(
        obj_pts, det.astype(np.float64), K_DEFAULT, np.zeros(5), flags=cv2.SOLVEPNP_IPPE_SQUARE
    )
    assert ret >= 1
    T_est = rvec_tvec_to_T(rvecs[0], tvecs[0])
    T_inv = invert_se3(T_est)
    inv_err = float(np.max(np.abs(T_est @ T_inv - np.eye(4))))
    assert inv_err < 1e-12

    # Verificar Rodrigues <-> Matriz <-> Cuaternión (Shepperd vs SciPy)
    q_shep = rotmat_to_quat_xyzw(T_est[:3, :3])
    q_scipy = Rotation.from_matrix(T_est[:3, :3]).as_quat()
    quat_diff = min(float(np.linalg.norm(q_shep - q_scipy)), float(np.linalg.norm(q_shep + q_scipy)))
    assert quat_diff < 1e-12

    # Verificar convención REP-103 vs OpenCV: punto delante de cámara (+Z_cv = 1.5 m, +X_cv = 0.2 m, +Y_cv = -0.1 m)
    p_cv = np.array([0.2, -0.1, 1.5], dtype=np.float64)
    p_ros = R_ROS_FROM_CV @ p_cv
    # En REP-103: +X frente (=1.5), +Y izquierda (=-0.2), +Z arriba (=0.1)
    assert np.allclose(p_ros, [1.5, -0.2, 0.1], atol=1e-12)
    assert np.allclose(R_CV_FROM_ROS @ p_ros, p_cv, atol=1e-12)

    legacy_info = {}
    if hasattr(cv2.aruco, "estimatePoseSingleMarkers"):
        r_leg, t_leg, _ = cv2.aruco.estimatePoseSingleMarkers(
            corners, MARKER_SIZE, K_DEFAULT, np.zeros(5)
        )
        T_leg = rvec_tvec_to_T(r_leg[0], t_leg[0])
        legacy_info = {
            "has_estimatePoseSingleMarkers": True,
            "diff_rot_deg_vs_ippe": float(rotation_angle_deg(T_est[:3, :3], T_leg[:3, :3])),
            "diff_trans_mm_vs_ippe": float(np.linalg.norm(T_est[:3, 3] - T_leg[:3, 3]) * 1000.0),
        }
    else:
        legacy_info = {"has_estimatePoseSingleMarkers": False}

    return {
        "corner_order_labels": ["TL (-L/2,+L/2,0)", "TR (+L/2,+L/2,0)", "BR (+L/2,-L/2,0)", "BL (-L/2,-L/2,0)"],
        "detected_corners_px": np.round(det, 3).tolist(),
        "gt_corners_px": np.round(gt_corners, 3).tolist(),
        "corner_errors_px": np.round(corner_errors, 4).tolist(),
        "se3_inversion_max_err": inv_err,
        "quat_shepperd_vs_scipy_diff": quat_diff,
        "rep103_check_passed": True,
        "legacy_api_comparison": legacy_info,
    }


def select_ippe_disambiguated(
    rvecs: List[np.ndarray],
    tvecs: List[np.ndarray],
    reproj_errs: np.ndarray,
    T_prev: np.ndarray | None,
    expected_normal_cam: np.ndarray | None = None,
) -> Tuple[np.ndarray, int]:
    """Desambigua las 2 soluciones de SOLVEPNP_IPPE_SQUARE usando:
    1) Cheiralidad (Z > 0).
    2) Si la razón de error e2/e1 < 2.0 (zona ambigua), prioriza continuidad rotacional con T_prev
       o coherencia con normal esperada del plano (ej. plano del suelo conocido).
    """
    candidates = []
    for idx, (rv, tv) in enumerate(zip(rvecs, tvecs)):
        if float(tv.reshape(3)[2]) <= 0.0:
            continue
        T_cand = rvec_tvec_to_T(rv, tv)
        err = float(reproj_errs.ravel()[idx])
        candidates.append((idx, T_cand, err))
    if not candidates:
        return rvec_tvec_to_T(rvecs[0], tvecs[0]), 0
    if len(candidates) == 1:
        return candidates[0][1], candidates[0][0]

    e1 = max(candidates[0][2], 1e-9)
    e2 = candidates[1][2]
    ratio = e2 / e1

    if ratio < 2.2:
        best_cand = candidates[0]
        best_score = float("inf")
        for idx, T_cand, err in candidates:
            score = 0.0
            if T_prev is not None:
                score += rotation_angle_deg(T_prev[:3, :3], T_cand[:3, :3])
            if expected_normal_cam is not None:
                n_cand = T_cand[:3, 2]  # eje +Z del marcador en cámara
                cos_n = np.clip(float(np.dot(n_cand, expected_normal_cam)), -1.0, 1.0)
                score += 0.5 * math.degrees(math.acos(cos_n))
            if T_prev is None and expected_normal_cam is None:
                score = err
            if score < best_score:
                best_score = score
                best_cand = (idx, T_cand, err)
        return best_cand[1], best_cand[0]
    return candidates[0][1], candidates[0][0]


def run_pnp_sweep(
    tilts_deg: List[float],
    distances_m: List[float],
    noises_px: List[float],
    trials: int = 200,
    seed: int = 42,
) -> Dict:
    rng = np.random.default_rng(seed)
    obj_pts = marker_object_points(MARKER_SIZE)

    def eval_condition(tilt: float, dist: float, noise_px: float) -> Dict:
        T_gt = make_pose_cam_marker(tilt_deg=tilt, yaw_deg=5.0 if tilt > 0 else 0.0, distance_m=dist)
        r_gt, t_gt = T_to_rvec_tvec(T_gt)
        img_pts_clean, _ = cv2.projectPoints(obj_pts, r_gt, t_gt, K_DEFAULT, D_DEFAULT)
        img_pts_clean = img_pts_clean.reshape(4, 2)

        stats = {
            "ippe_sol0": {"rot": [], "trans": [], "reproj": [], "flips": 0},
            "ippe_disambig": {"rot": [], "trans": [], "reproj": [], "flips": 0},
            "iterative": {"rot": [], "trans": [], "reproj": [], "flips": 0},
            "sqpnp": {"rot": [], "trans": [], "reproj": [], "flips": 0},
        }
        ratios = []
        # Simulamos que existe un frame previo cercano (e.g. perturbado 1.5 deg del GT) para probar desambiguación
        dR_prev = Rotation.from_euler("xyz", [0.8, -0.6, 0.5], degrees=True).as_matrix()
        T_prev = T_gt.copy()
        T_prev[:3, :3] = T_gt[:3, :3] @ dR_prev

        for _ in range(trials):
            noisy = img_pts_clean + rng.normal(0.0, noise_px, size=(4, 2))
            ret, rvecs, tvecs, reproj = cv2.solvePnPGeneric(
                obj_pts, noisy, K_DEFAULT, D_DEFAULT, flags=cv2.SOLVEPNP_IPPE_SQUARE
            )
            if ret >= 2:
                e1 = max(float(reproj.ravel()[0]), 1e-9)
                e2 = float(reproj.ravel()[1])
                ratios.append(e2 / e1)
            elif ret == 1:
                ratios.append(999.0)

            T0 = rvec_tvec_to_T(rvecs[0], tvecs[0])
            rot0 = rotation_angle_deg(T_gt[:3, :3], T0[:3, :3])
            tr0 = float(np.linalg.norm(T_gt[:3, 3] - T0[:3, 3]) * 1000.0)
            stats["ippe_sol0"]["rot"].append(rot0)
            stats["ippe_sol0"]["trans"].append(tr0)
            stats["ippe_sol0"]["reproj"].append(float(reproj.ravel()[0]))
            if rot0 > 20.0:
                stats["ippe_sol0"]["flips"] += 1

            T_dis, chosen_idx = select_ippe_disambiguated(rvecs, tvecs, reproj, T_prev=T_prev)
            rot_d = rotation_angle_deg(T_gt[:3, :3], T_dis[:3, :3])
            tr_d = float(np.linalg.norm(T_gt[:3, 3] - T_dis[:3, 3]) * 1000.0)
            stats["ippe_disambig"]["rot"].append(rot_d)
            stats["ippe_disambig"]["trans"].append(tr_d)
            stats["ippe_disambig"]["reproj"].append(float(reproj.ravel()[chosen_idx]))
            if rot_d > 20.0:
                stats["ippe_disambig"]["flips"] += 1

            for key, flag in [("iterative", cv2.SOLVEPNP_ITERATIVE), ("sqpnp", cv2.SOLVEPNP_SQPNP)]:
                ok, rv, tv = cv2.solvePnP(obj_pts, noisy, K_DEFAULT, D_DEFAULT, flags=flag)
                if ok:
                    Tm = rvec_tvec_to_T(rv, tv)
                    rm = rotation_angle_deg(T_gt[:3, :3], Tm[:3, :3])
                    tm = float(np.linalg.norm(T_gt[:3, 3] - Tm[:3, 3]) * 1000.0)
                    epx = reprojection_error_px(obj_pts, noisy, rv, tv, K_DEFAULT, D_DEFAULT)
                    stats[key]["rot"].append(rm)
                    stats[key]["trans"].append(tm)
                    stats[key]["reproj"].append(epx)
                    if rm > 20.0:
                        stats[key]["flips"] += 1

        summary = {"tilt_deg": tilt, "distance_m": dist, "noise_px": noise_px, "trials": trials}
        summary["ippe_ratio_e2_e1_median"] = float(np.median(ratios)) if ratios else None
        for key, d in stats.items():
            summary[key] = {
                "flip_rate_pct": round(100.0 * d["flips"] / trials, 2),
                "rot_median_deg": round(float(np.median(d["rot"])), 3),
                "rot_p95_deg": round(float(np.percentile(d["rot"], 95)), 3),
                "trans_median_mm": round(float(np.median(d["trans"])), 2),
                "trans_p95_mm": round(float(np.percentile(d["trans"], 95)), 2),
                "reproj_median_px": round(float(np.median(d["reproj"])), 4),
            }
        return summary

    angle_sweep = [eval_condition(t, 1.2, 0.35) for t in tilts_deg]
    dist_sweep_25 = [eval_condition(25.0, d, 0.35) for d in distances_m]
    dist_sweep_2 = [eval_condition(2.0, d, 0.35) for d in distances_m]
    noise_sweep_25 = [eval_condition(25.0, 1.2, n) for n in noises_px]
    noise_sweep_2 = [eval_condition(2.0, 1.2, n) for n in noises_px]

    return {
        "angle_sweep_1_2m_0_35px": angle_sweep,
        "distance_sweep_25deg_0_35px": dist_sweep_25,
        "distance_sweep_2deg_0_35px": dist_sweep_2,
        "noise_sweep_25deg_1_2m": noise_sweep_25,
        "noise_sweep_2deg_1_2m": noise_sweep_2,
    }


def run_synthetic_image_pipeline_test() -> Dict:
    """Evalúa el pipeline completo imagen 640x480 distorsionada -> detectMarkers -> solvePnPGeneric."""
    dictionary = get_dictionary(cv2.aruco.DICT_4X4_50)
    obj_pts = marker_object_points(MARKER_SIZE)
    poses = [
        ("frontal_2deg", make_pose_cam_marker(2.0, 0.0, 1.1, lateral_x=0.05)),
        ("oblicua_25deg", make_pose_cam_marker(25.0, 8.0, 1.2, lateral_x=-0.10)),
        ("rasante_45deg", make_pose_cam_marker(45.0, -10.0, 1.4, lateral_x=0.15)),
    ]
    refine_modes = [
        ("NONE", cv2.aruco.CORNER_REFINE_NONE),
        ("SUBPIX", cv2.aruco.CORNER_REFINE_SUBPIX),
        ("CONTOUR", cv2.aruco.CORNER_REFINE_CONTOUR),
        ("APRILTAG", cv2.aruco.CORNER_REFINE_APRILTAG),
    ]
    results = []
    for pose_name, T_gt in poses:
        img, gt_corners = render_synthetic_distorted_scene(
            640, 480, K_DEFAULT, D_DEFAULT, T_gt, marker_size=MARKER_SIZE, marker_id=0
        )
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        for mode_name, mode_flag in refine_modes:
            params = create_detector_parameters()
            params.cornerRefinementMethod = mode_flag
            detector = create_aruco_detector(dictionary, params)
            corners, ids, _ = detect_markers_compat(gray, detector)
            if ids is None or 0 not in ids.ravel():
                results.append(
                    {"pose": pose_name, "refine": mode_name, "detected": False}
                )
                continue
            idx = int(np.where(ids.ravel() == 0)[0][0])
            det = corners[idx].reshape(4, 2).astype(np.float64)
            corner_rmse = float(np.sqrt(np.mean(np.sum((det - gt_corners) ** 2, axis=1))))
            ret, rvecs, tvecs, reproj = cv2.solvePnPGeneric(
                obj_pts, det, K_DEFAULT, D_DEFAULT, flags=cv2.SOLVEPNP_IPPE_SQUARE
            )
            T_est = rvec_tvec_to_T(rvecs[0], tvecs[0])
            rot_err = rotation_angle_deg(T_gt[:3, :3], T_est[:3, :3])
            trans_err_mm = float(np.linalg.norm(T_gt[:3, 3] - T_est[:3, 3]) * 1000.0)
            results.append(
                {
                    "pose": pose_name,
                    "refine": mode_name,
                    "detected": True,
                    "corner_rmse_px": round(corner_rmse, 4),
                    "rot_err_deg": round(rot_err, 3),
                    "trans_err_mm": round(trans_err_mm, 2),
                    "reproj_err_px": round(float(reproj.ravel()[0]), 4),
                }
            )
    return {"image_pipeline_640x480_distorted": results}


def main() -> None:
    identities = verify_corner_order_and_identities()
    sweeps = run_pnp_sweep(
        tilts_deg=[0.0, 2.0, 5.0, 10.0, 20.0, 30.0, 45.0, 60.0],
        distances_m=[0.6, 1.2, 2.0, 3.0],
        noises_px=[0.0, 0.15, 0.35, 0.75, 1.5],
        trials=200,
        seed=42,
    )
    pipeline = run_synthetic_image_pipeline_test()
    payload = {
        "opencv_version": cv2.__version__,
        "marker_size_m": MARKER_SIZE,
        "K": K_DEFAULT.tolist(),
        "D": D_DEFAULT.tolist(),
        "identities_and_order": identities,
        "sweeps": sweeps,
        "synthetic_image_pipeline": pipeline,
    }
    out_path = OUT_DIR / "exp1_results.json"
    out_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    print(f"[exp1] Guardado {out_path}")
    print("[exp1] Resumen ángulo (1.2m, ruido=0.35px):")
    for row in sweeps["angle_sweep_1_2m_0_35px"]:
        print(
            f"  tilt={row['tilt_deg']:4.1f}° | e2/e1={row['ippe_ratio_e2_e1_median']:6.2f} | "
            f"IPPE_0 flips={row['ippe_sol0']['flip_rate_pct']:5.1f}% rot_p95={row['ippe_sol0']['rot_p95_deg']:6.2f}° | "
            f"Disambig flips={row['ippe_disambig']['flip_rate_pct']:5.1f}% rot_p95={row['ippe_disambig']['rot_p95_deg']:6.2f}° | "
            f"ITER flips={row['iterative']['flip_rate_pct']:5.1f}%"
        )
    print("[exp1] Pipeline 640x480 distorsionada:")
    for row in pipeline["image_pipeline_640x480_distorted"]:
        print(f"  {row}")


if __name__ == "__main__":
    main()

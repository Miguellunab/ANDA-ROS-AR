"""Experimento 2: Validación matemática y visual de anclaje de 5 líneas virtuales (ANDA-ROS-AR).

Parámetros experimentales:
- 5 líneas verdes
- Separación: 0.55 m
- Ancho: 0.80 m
- Grosor: 0.05 m
- Marcador ArUco DICT_4X4_50, ID 0, tamaño físico 0.15 m

Verifica invarianza en mundo y los escenarios solicitados: traslación, rotación,
distancia (efecto palanca), perspectiva, ruido + filtros temporales, poses incorrectas,
geometría detrás de la cámara (Z <= 0) y pérdida del marcador.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from aruco_compat import (
    OneEuroFilterSE3,
    clip_polygon_near_plane,
    invert_se3,
    marker_object_points,
    quat_slerp,
    quat_xyzw_to_rotmat,
    render_synthetic_distorted_scene,
    rotation_angle_deg,
    rotmat_to_quat_xyzw,
    rvec_tvec_to_T,
    subdivide_polygon_edges,
    T_to_rvec_tvec,
)
from exp1_pose_estimation import D_DEFAULT, K_DEFAULT, MARKER_SIZE, select_ippe_disambiguated

OUT_DIR = Path("/home/miguel/Documentos/anda-aruco-research/outputs")
OUT_DIR.mkdir(parents=True, exist_ok=True)

NUM_LINES = 5
SPACING_M = 0.55
WIDTH_M = 0.80
THICKNESS_M = 0.05


def build_world_lines(
    num_lines: int = NUM_LINES,
    spacing_m: float = SPACING_M,
    width_m: float = WIDTH_M,
    thickness_m: float = THICKNESS_M,
) -> List[np.ndarray]:
    """Define los 5 rectángulos 3D en coordenadas constantes del mundo del marcador (Z=0).

    El marcador está centrado en (0, 0, 0) sobre el suelo, con +X a la derecha,
    +Y hacia la dirección de la marcha, +Z hacia arriba (normal al suelo).
    """
    lines = []
    half_w = width_m / 2.0
    half_t = thickness_m / 2.0
    for k in range(num_lines):
        yc = spacing_m * (k + 1)
        rect = np.array(
            [
                [-half_w, yc - half_t, 0.0],
                [half_w, yc - half_t, 0.0],
                [half_w, yc + half_t, 0.0],
                [-half_w, yc + half_t, 0.0],
            ],
            dtype=np.float64,
        )
        lines.append(rect)
    return lines


def make_camera_pose_world(cam_pos_world: np.ndarray, look_at_world: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Construye T_world_cam y T_cam_world para una cámara OpenCV (+Z frente, +Y abajo, +X der).

    Mundo del marcador: +Z arriba.
    """
    forward = look_at_world - cam_pos_world
    forward = forward / np.linalg.norm(forward)
    world_up = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    right = np.cross(forward, world_up)
    if np.linalg.norm(right) < 1e-6:
        right = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    else:
        right = right / np.linalg.norm(right)
    down = np.cross(forward, right)
    down = down / np.linalg.norm(down)

    T_world_cam = np.eye(4, dtype=np.float64)
    T_world_cam[:3, 0] = right
    T_world_cam[:3, 1] = down
    T_world_cam[:3, 2] = forward
    T_world_cam[:3, 3] = cam_pos_world
    return T_world_cam, invert_se3(T_world_cam)


def project_lines_clipped(
    world_lines: List[np.ndarray],
    T_cam_world: np.ndarray,
    K: np.ndarray,
    D: np.ndarray,
    z_near: float = 0.05,
    subdivide: int = 8,
) -> List[Optional[np.ndarray]]:
    """Proyecta líneas 3D de forma segura: transforma a cámara, recorta en Z >= z_near y proyecta."""
    R_cw = T_cam_world[:3, :3]
    t_cw = T_cam_world[:3, 3]
    projected = []
    for rect in world_lines:
        pts_cam = (R_cw @ rect.T).T + t_cw
        clipped = clip_polygon_near_plane(pts_cam, z_near=z_near)
        if len(clipped) < 3:
            projected.append(None)
            continue
        dense = subdivide_polygon_edges(clipped, samples_per_edge=subdivide)
        # Ya está en marco cámara: proyectar con rvec=0, tvec=0
        uv, _ = cv2.projectPoints(dense, np.zeros((3, 1)), np.zeros((3, 1)), K, D)
        projected.append(uv.reshape(-1, 2))
    return projected


def project_lines_naive_unclipped(
    world_lines: List[np.ndarray],
    T_cam_world: np.ndarray,
    K: np.ndarray,
    D: np.ndarray,
) -> List[np.ndarray]:
    """Proyección ingenua directa con cv2.projectPoints SIN recorte Z>0 (para demostrar el fallo)."""
    rvec, tvec = T_to_rvec_tvec(T_cam_world)
    out = []
    for rect in world_lines:
        uv, _ = cv2.projectPoints(rect, rvec, tvec, K, D)
        out.append(uv.reshape(-1, 2))
    return out


def draw_projected_lines(
    img: np.ndarray,
    polys_uv: List[Optional[np.ndarray]],
    alpha: float = 0.70,
    color_bgr: Tuple[int, int, int] = (40, 220, 40),
) -> np.ndarray:
    canvas = img.copy()
    overlay = img.copy()
    h, w = img.shape[:2]
    # Clamping razonable para evitar overflow en cv2.fillPoly cuando un bug naive genera 1e6 px
    limit = 10000
    for idx, poly in enumerate(polys_uv):
        if poly is None or len(poly) < 3:
            continue
        pts = np.clip(np.round(poly), -limit, limit).astype(np.int32).reshape(-1, 1, 2)
        cv2.fillPoly(overlay, [pts], color_bgr)
        cv2.polylines(overlay, [pts], True, (20, 140, 20), 1, cv2.LINE_AA)
    cv2.addWeighted(overlay, alpha, canvas, 1.0 - alpha, 0.0, canvas)
    return canvas


def mean_line_pixel_drift(polys_a: List[Optional[np.ndarray]], polys_b: List[Optional[np.ndarray]]) -> List[float]:
    drifts = []
    for pa, pb in zip(polys_a, polys_b):
        if pa is None or pb is None or len(pa) != len(pb):
            drifts.append(float("nan"))
        else:
            drifts.append(float(np.sqrt(np.mean(np.sum((pa - pb) ** 2, axis=1)))))
    return drifts


def test_invariance_and_basic_motions(world_lines: List[np.ndarray]) -> Dict:
    snapshot_before = [l.copy() for l in world_lines]

    # 1. Traslación (caminata frontal y lateral)
    poses_trans = [
        ("start", np.array([0.0, -0.7, 1.55]), np.array([0.0, 1.1, 0.0])),
        ("step_fwd", np.array([0.0, -0.2, 1.55]), np.array([0.0, 1.4, 0.0])),
        ("step_lat", np.array([0.35, -0.4, 1.55]), np.array([0.0, 1.2, 0.0])),
    ]
    trans_results = {}
    for name, pos, look in poses_trans:
        _, T_cw = make_camera_pose_world(pos, look)
        proj = project_lines_clipped(world_lines, T_cw, K_DEFAULT, D_DEFAULT, subdivide=1)
        trans_results[name] = {
            "line1_center_uv": np.round(proj[0].mean(axis=0), 2).tolist(),
            "line5_center_uv": np.round(proj[4].mean(axis=0), 2).tolist(),
        }

    # 2. Rotación pura de cámara (yaw +10 deg sin traslación):
    # Si la pose estimada es exacta, la proyección de cada punto del mundo coincide
    # exactamente con la cámara rotada (0 px de deslizamiento en el mundo).
    _, T_cw_base = make_camera_pose_world(np.array([0.0, -0.6, 1.5]), np.array([0.0, 1.2, 0.0]))
    R_rot_only = Rotation.from_euler("y", 10.0, degrees=True).as_matrix()  # yaw en marco cámara
    T_cw_rot = T_cw_base.copy()
    T_cw_rot[:3, :3] = R_rot_only @ T_cw_base[:3, :3]
    T_cw_rot[:3, 3] = R_rot_only @ T_cw_base[:3, 3]

    # Comparar proyección usando T_cw_rot vs re-proyectar mundo con T_cw_rot
    proj_rot_a = project_lines_clipped(world_lines, T_cw_rot, K_DEFAULT, D_DEFAULT, subdivide=1)
    # Inversa exacta en mundo: T_wc_rot = invert(T_cw_rot); re-invertir debe dar 0 px de error
    T_cw_roundtrip = invert_se3(invert_se3(T_cw_rot))
    proj_rot_b = project_lines_clipped(world_lines, T_cw_roundtrip, K_DEFAULT, D_DEFAULT, subdivide=1)
    rot_zero_slip_px = max(mean_line_pixel_drift(proj_rot_a, proj_rot_b))
    assert rot_zero_slip_px < 1e-10

    # Deslizamiento por 1 deg de error rotacional en yaw/pitch a 1.5m
    T_cw_err1deg = T_cw_base.copy()
    R_err = Rotation.from_euler("x", 1.0, degrees=True).as_matrix()
    T_cw_err1deg[:3, :3] = R_err @ T_cw_base[:3, :3]
    proj_base = project_lines_clipped(world_lines, T_cw_base, K_DEFAULT, D_DEFAULT, subdivide=1)
    proj_err1deg = project_lines_clipped(world_lines, T_cw_err1deg, K_DEFAULT, D_DEFAULT, subdivide=1)
    slip_1deg_px = mean_line_pixel_drift(proj_base, proj_err1deg)

    # 3. Cambio de distancia + palanca geométrica sobre línea 5 (y=2.75 m vs radio marcador 0.075 m)
    lever_ratio_line5 = (SPACING_M * 5) / (MARKER_SIZE / 2.0)
    dist_results = []
    for d_cam in [0.5, 1.0, 1.8, 2.8, 3.5]:
        pos = np.array([0.0, -d_cam, 1.5])
        _, T_cw = make_camera_pose_world(pos, np.array([0.0, 0.8, 0.0]))
        proj = project_lines_clipped(world_lines, T_cw, K_DEFAULT, D_DEFAULT, subdivide=1)
        # Simular error de 1 deg en rotación del marcador alrededor de su centro
        dR_marker = Rotation.from_euler("x", 1.0, degrees=True).as_matrix()
        T_cw_pert = T_cw.copy()
        T_cw_pert[:3, :3] = T_cw[:3, :3] @ dR_marker
        proj_p = project_lines_clipped(world_lines, T_cw_pert, K_DEFAULT, D_DEFAULT, subdivide=1)
        drifts = mean_line_pixel_drift(proj, proj_p)
        # Error 3D en línea 5 debido a 1 deg alrededor del marcador (0,0,0)
        p5 = world_lines[4][0]
        err_3d_line5_mm = float(np.linalg.norm(dR_marker @ p5 - p5) * 1000.0)
        dist_results.append(
            {
                "cam_y_neg_m": d_cam,
                "line1_drift_1deg_px": round(drifts[0], 2),
                "line5_drift_1deg_px": round(drifts[4], 2),
                "line5_3d_error_1deg_mm": round(err_3d_line5_mm, 2),
            }
        )

    # 4. Cambio de perspectiva (ángulos de depresión de mirada: 20°, 35°, 55°)
    persp_results = []
    for pitch_down in [20.0, 35.0, 55.0]:
        dist_ground = 1.55 / math.tan(math.radians(pitch_down))
        pos = np.array([0.0, -0.5, 1.55])
        look = np.array([0.0, -0.5 + dist_ground, 0.0])
        _, T_cw = make_camera_pose_world(pos, look)
        proj = project_lines_clipped(world_lines, T_cw, K_DEFAULT, D_DEFAULT, subdivide=1)
        vis_count = sum(
            1
            for p in proj
            if p is not None and np.any((p[:, 0] >= 0) & (p[:, 0] < 640) & (p[:, 1] >= 0) & (p[:, 1] < 480))
        )
        persp_results.append(
            {"pitch_down_deg": pitch_down, "visible_lines_in_640x480": vis_count}
        )

    # Verificar estrictamente que world_lines no mutó jamás
    for a, b in zip(snapshot_before, world_lines):
        assert np.array_equal(a, b)

    return {
        "world_invariance_verified": True,
        "translation_samples": trans_results,
        "pure_rotation_roundtrip_slip_px": rot_zero_slip_px,
        "slip_per_1deg_pitch_err_px_by_line": [round(x, 2) for x in slip_1deg_px],
        "lever_ratio_line5_over_marker_half": round(lever_ratio_line5, 2),
        "distance_and_lever_sweep": dist_results,
        "perspective_sweep": persp_results,
    }


def test_temporal_noise_and_filters(world_lines: List[np.ndarray], seed: int = 42) -> Dict:
    """90 frames @ 30 FPS: 30 estático, 30 movimiento rápido, 30 estático.
    Compara: sin filtro, EMA (alpha=0.3), y 1-Euro SE(3) + desambiguación IPPE + gate.
    """
    rng = np.random.default_rng(seed)
    obj_pts = marker_object_points(MARKER_SIZE)
    fps = 30.0
    dt = 1.0 / fps
    n_frames = 90

    one_euro = OneEuroFilterSE3(
        pos_min_cutoff=1.2, pos_beta=4.0, rot_min_cutoff=1.0, rot_beta=0.3, d_cutoff=1.0
    )
    T_ema: Optional[np.ndarray] = None
    T_prev_raw: Optional[np.ndarray] = None

    err_static_l1 = {"raw": [], "ema": [], "one_euro": []}
    err_static_l5 = {"raw": [], "ema": [], "one_euro": []}
    err_motion_l1 = {"raw": [], "ema": [], "one_euro": []}
    err_motion_l5 = {"raw": [], "ema": [], "one_euro": []}
    jit_static_l5 = {"raw": [], "ema": [], "one_euro": []}
    prev_uv_l5 = {"raw": None, "ema": None, "one_euro": None}

    for k in range(n_frames):
        t = k * dt
        if k < 30:
            x_cam, y_cam, look_x = 0.0, -0.6, 0.0
        elif k < 60:
            u = (k - 30) / 30.0
            x_cam = 0.45 * math.sin(math.pi * u)
            y_cam = -0.6 + 0.55 * u
            look_x = 0.25 * math.sin(math.pi * u)
        else:
            x_cam, y_cam, look_x = 0.0, -0.05, 0.0

        _, T_cw_gt = make_camera_pose_world(
            np.array([x_cam, y_cam, 1.50]), np.array([look_x, y_cam + 1.5, 0.0])
        )
        r_gt, t_gt = T_to_rvec_tvec(T_cw_gt)
        clean_corners, _ = cv2.projectPoints(obj_pts, r_gt, t_gt, K_DEFAULT, D_DEFAULT)
        noisy_corners = clean_corners.reshape(4, 2) + rng.normal(0.0, 0.45, size=(4, 2))

        _, rvecs, tvecs, reproj = cv2.solvePnPGeneric(
            obj_pts, noisy_corners, K_DEFAULT, D_DEFAULT, flags=cv2.SOLVEPNP_IPPE_SQUARE
        )
        T_raw, _ = select_ippe_disambiguated(rvecs, tvecs, reproj, T_prev=T_prev_raw)
        T_prev_raw = T_raw

        # EMA
        if T_ema is None:
            T_ema = T_raw.copy()
        else:
            alpha = 0.30
            p_ema = alpha * T_raw[:3, 3] + (1.0 - alpha) * T_ema[:3, 3]
            q_ema = quat_slerp(
                rotmat_to_quat_xyzw(T_ema[:3, :3]),
                rotmat_to_quat_xyzw(T_raw[:3, :3]),
                alpha,
            )
            T_ema = np.eye(4)
            T_ema[:3, :3] = quat_xyzw_to_rotmat(q_ema)
            T_ema[:3, 3] = p_ema

        # 1-Euro SE(3)
        T_1e = one_euro.update(T_raw, t)

        proj_gt = project_lines_clipped(world_lines, T_cw_gt, K_DEFAULT, D_DEFAULT, subdivide=1)
        for name, T_est in [("raw", T_raw), ("ema", T_ema), ("one_euro", T_1e)]:
            proj_est = project_lines_clipped(world_lines, T_est, K_DEFAULT, D_DEFAULT, subdivide=1)
            drifts = mean_line_pixel_drift(proj_gt, proj_est)
            if k < 30 or k >= 60:
                err_static_l1[name].append(drifts[0])
                err_static_l5[name].append(drifts[4])
                if prev_uv_l5[name] is not None and proj_est[4] is not None:
                    jit = float(np.sqrt(np.mean(np.sum((proj_est[4] - prev_uv_l5[name]) ** 2, axis=1))))
                    if k < 30 and k > 0 or k > 60:
                        jit_static_l5[name].append(jit)
                prev_uv_l5[name] = proj_est[4]
            else:
                err_motion_l1[name].append(drifts[0])
                err_motion_l5[name].append(drifts[4])
                prev_uv_l5[name] = None

    return {
        "static_rmse_line1_px": {k: round(float(np.mean(v)), 2) for k, v in err_static_l1.items()},
        "static_rmse_line5_px": {k: round(float(np.mean(v)), 2) for k, v in err_static_l5.items()},
        "static_frame_to_frame_jitter_line5_px": {
            k: round(float(np.mean(v)), 2) for k, v in jit_static_l5.items()
        },
        "motion_lag_error_line1_px": {k: round(float(np.mean(v)), 2) for k, v in err_motion_l1.items()},
        "motion_lag_error_line5_px": {k: round(float(np.mean(v)), 2) for k, v in err_motion_l5.items()},
    }


def test_outlier_gate_and_marker_loss() -> Dict:
    """Prueba rechazo de poses erróneas/flips y máquina de estados en pérdida de marcador."""
    obj_pts = marker_object_points(MARKER_SIZE)
    _, T_gt = make_camera_pose_world(np.array([0.0, -0.6, 1.5]), np.array([0.0, 1.2, 0.0]))
    r_gt, t_gt = T_to_rvec_tvec(T_gt)
    clean, _ = cv2.projectPoints(obj_pts, r_gt, t_gt, K_DEFAULT, D_DEFAULT)
    clean = clean.reshape(4, 2)

    def outlier_gate(T_cand: np.ndarray, reproj_px: float, T_prev: Optional[np.ndarray]) -> Tuple[bool, str]:
        if reproj_px > 2.5:
            return False, "high_reprojection_error"
        if float(T_cand[2, 3]) <= 0.10:
            return False, "invalid_cheirality"
        if T_prev is not None:
            dp = float(np.linalg.norm(T_cand[:3, 3] - T_prev[:3, 3]))
            da = rotation_angle_deg(T_cand[:3, :3], T_prev[:3, :3])
            if dp > 0.30 or da > 25.0:
                return False, "kinematic_jump_rejected"
        return True, "accepted"

    # Caso 1: Pose corrupta por esquina desplazada 18 px
    bad_corners = clean.copy()
    bad_corners[2] += np.array([18.0, -12.0])
    _, rvecs_b, tvecs_b, rep_b = cv2.solvePnPGeneric(
        obj_pts, bad_corners, K_DEFAULT, D_DEFAULT, flags=cv2.SOLVEPNP_IPPE_SQUARE
    )
    T_bad = rvec_tvec_to_T(rvecs_b[0], tvecs_b[0])
    ok_bad, reason_bad = outlier_gate(T_bad, float(rep_b.ravel()[0]), T_gt)

    # Caso 2: Flip rotacional de 45 grados inyectado
    T_flip = T_gt.copy()
    T_flip[:3, :3] = T_gt[:3, :3] @ Rotation.from_euler("x", 45.0, degrees=True).as_matrix()
    ok_flip, reason_flip = outlier_gate(T_flip, 0.3, T_gt)

    # Caso 3: Cheiralidad negativa (Z <= 0)
    T_neg = T_gt.copy()
    T_neg[2, 3] = -0.8
    ok_neg, reason_neg = outlier_gate(T_neg, 0.2, None)

    # Máquina de estados para pérdida de marcador (30 FPS, coast máximo 200 ms = 6 frames)
    coast_max_sec = 0.20
    timeline = []
    last_valid_t = 0.0
    for frame in range(25):
        t = frame / 30.0
        detected = frame < 5 or frame >= 20
        if detected:
            last_valid_t = t
            state = "TRACKING"
            alpha = 1.0
        else:
            dt_lost = t - last_valid_t
            if dt_lost <= coast_max_sec:
                state = "COAST_FADE"
                alpha = round(max(0.0, 1.0 - dt_lost / coast_max_sec), 3)
            else:
                state = "LOST"
                alpha = 0.0
        timeline.append({"frame": frame, "detected": detected, "state": state, "opacity": alpha})

    return {
        "corrupt_corners_gate": {"accepted": ok_bad, "reason": reason_bad, "reproj_px": round(float(rep_b.ravel()[0]), 2)},
        "flip_45deg_gate": {"accepted": ok_flip, "reason": reason_flip},
        "negative_z_gate": {"accepted": ok_neg, "reason": reason_neg},
        "loss_state_machine_sample": [timeline[i] for i in [0, 5, 7, 10, 12, 19, 20]],
    }


def test_behind_camera_and_render_visuals(world_lines: List[np.ndarray]) -> Dict:
    """Demuestra el fallo de projectPoints cuando Z_cam <= 0 y su solución mediante recorte 3D."""
    # Cámara justo delante de la Línea 1 (y=0.72 m, z=0.18 m) mirando hacia adelante (y=2.20 m, z=0.12 m):
    # La Línea 1 (y=0.55 m) está detrás de la cámara (Z_cam < 0). Sin recorte, cv2.projectPoints
    # divide por Z_cam negativo e invierte la Línea 1 proyectándola en la parte superior ("en el cielo").
    cam_pos = np.array([0.0, 1.35, 0.25])
    look_at = np.array([0.0, 3.00, 0.20])
    _, T_cw = make_camera_pose_world(cam_pos, look_at)

    # Verificar que efectivamente la Línea 1 cruza Z_cam = 0 (tiene vértices con Z_cam < 0 y Z_cam > 0)
    l1_cam = (T_cw[:3, :3] @ world_lines[0].T).T + T_cw[:3, 3]
    min_z_l1 = float(l1_cam[:, 2].min())
    max_z_l1 = float(l1_cam[:, 2].max())

    # 1) Proyección ingenua sin recorte (BUG)
    naive_polys = project_lines_naive_unclipped(world_lines, T_cw, K_DEFAULT, D_DEFAULT)
    naive_l1_uv = np.round(naive_polys[0], 1).tolist()

    # 2) Proyección con recorte Z >= 0.05 m (SOLUCIÓN)
    clipped_polys = project_lines_clipped(world_lines, T_cw, K_DEFAULT, D_DEFAULT, z_near=0.05, subdivide=10)

    bg = np.full((480, 640, 3), 210, dtype=np.uint8)
    # Dibujar rejilla sutil de suelo
    for gy in np.linspace(0.6, 3.2, 14):
        seg = np.array([[-1.0, gy, 0.0], [1.0, gy, 0.0]], dtype=np.float64)
        seg_cam = (T_cw[:3, :3] @ seg.T).T + T_cw[:3, 3]
        if np.all(seg_cam[:, 2] > 0.1):
            uv, _ = cv2.projectPoints(seg_cam, np.zeros((3, 1)), np.zeros((3, 1)), K_DEFAULT, D_DEFAULT)
            p0, p1 = uv.reshape(2, 2).astype(int)
            cv2.line(bg, tuple(p0), tuple(p1), (185, 185, 185), 1, cv2.LINE_AA)

    img_bug = draw_projected_lines(bg, naive_polys, alpha=0.65, color_bgr=(40, 220, 40))
    cv2.putText(img_bug, "SIN RECORTE Z>0 (BUG: inversion/artefacto)", (16, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 220), 2)
    cv2.imwrite(str(OUT_DIR / "exp2_behind_cam_bug.png"), img_bug)

    img_ok = draw_projected_lines(bg, clipped_polys, alpha=0.65, color_bgr=(40, 220, 40))
    cv2.putText(img_ok, "CON RECORTE Z>=0.05m (CORRECTO)", (16, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 130, 0), 2)
    cv2.imwrite(str(OUT_DIR / "exp2_behind_cam_clipped.png"), img_ok)

    # Mosaico de anclaje desde 4 poses reales diferentes mostrando marcador + 5 líneas
    tiles = []
    view_specs = [
        ("Frontal baja (y=-0.85m, z=1.20m)", np.array([0.0, -0.85, 1.20]), np.array([0.0, 0.70, 0.0])),
        ("Lateral izq (x=-0.55m, y=-0.75m, z=1.35m)", np.array([-0.55, -0.75, 1.35]), np.array([0.0, 0.80, 0.0])),
        ("Elevada (y=-1.05m, z=1.65m)", np.array([0.12, -1.05, 1.65]), np.array([0.0, 0.85, 0.0])),
        ("Inclinada der (x=0.45m, y=-0.65m, z=1.25m)", np.array([0.45, -0.65, 1.25]), np.array([0.0, 0.75, 0.0])),
    ]
    for title, pos, look in view_specs:
        _, T_v = make_camera_pose_world(pos, look)
        scene, _ = render_synthetic_distorted_scene(
            640, 480, K_DEFAULT, D_DEFAULT, T_v, marker_size=MARKER_SIZE, marker_id=0
        )
        polys = project_lines_clipped(world_lines, T_v, K_DEFAULT, D_DEFAULT, z_near=0.05, subdivide=10)
        vis = draw_projected_lines(scene, polys, alpha=0.55)
        cv2.putText(vis, title, (14, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (20, 20, 20), 2)
        tiles.append(cv2.resize(vis, (480, 360)))

    mosaic = np.vstack([np.hstack(tiles[:2]), np.hstack(tiles[2:])])
    cv2.imwrite(str(OUT_DIR / "exp2_anchoring_views.png"), mosaic)

    return {
        "line1_z_cam_min_m": round(min_z_l1, 4),
        "line1_z_cam_max_m": round(max_z_l1, 4),
        "naive_unclipped_line1_uv": naive_l1_uv,
        "clipped_line1_kept": clipped_polys[0] is not None,
        "saved_images": [
            str(OUT_DIR / "exp2_behind_cam_bug.png"),
            str(OUT_DIR / "exp2_behind_cam_clipped.png"),
            str(OUT_DIR / "exp2_anchoring_views.png"),
        ],
    }


def main() -> None:
    world_lines = build_world_lines()
    res_basic = test_invariance_and_basic_motions(world_lines)
    res_temporal = test_temporal_noise_and_filters(world_lines)
    res_gate = test_outlier_gate_and_marker_loss()
    res_behind = test_behind_camera_and_render_visuals(world_lines)

    payload = {
        "params": {
            "num_lines": NUM_LINES,
            "spacing_m": SPACING_M,
            "width_m": WIDTH_M,
            "thickness_m": THICKNESS_M,
            "marker_dict": "DICT_4X4_50",
            "marker_id": 0,
            "marker_size_m": MARKER_SIZE,
        },
        "world_lines_m": [np.round(l, 4).tolist() for l in world_lines],
        "invariance_and_motions": res_basic,
        "temporal_noise_and_filters": res_temporal,
        "outlier_gate_and_marker_loss": res_gate,
        "behind_camera_and_visuals": res_behind,
    }
    out_path = OUT_DIR / "exp2_results.json"
    out_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    print(f"[exp2] Guardado {out_path}")
    print("[exp2] Filtro temporal (línea 5 @ 2.75 m):")
    print("  static_rmse_line5_px:", res_temporal["static_rmse_line5_px"])
    print("  static_jitter_line5_px:", res_temporal["static_frame_to_frame_jitter_line5_px"])
    print("  motion_lag_line5_px:", res_temporal["motion_lag_error_line5_px"])
    print("[exp2] Detrás de cámara Z_cam de línea 1:", res_behind["line1_z_cam_min_m"], "..", res_behind["line1_z_cam_max_m"], "-> naive UV:", res_behind["naive_unclipped_line1_uv"])


if __name__ == "__main__":
    main()

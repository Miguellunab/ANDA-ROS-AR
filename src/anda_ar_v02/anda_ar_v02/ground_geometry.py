"""Geometría proyectiva plana calibrada por altura/inclinación y buffer de homografías."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from typing import Deque, Optional, Tuple

import cv2
import numpy as np

from anda_ar_lines.proyeccion_ar import (
    clip_polygon_frustum,
    compute_frustum_tangents,
    subdivide_polygon_edges,
)

_ZEROS_3X1 = np.zeros((3, 1), dtype=np.float64)


def _has_distortion(D: Optional[np.ndarray]) -> bool:
    return D is not None and len(D) > 0 and bool(np.any(np.abs(np.asarray(D, dtype=np.float64)) > 1e-12))


@dataclass(frozen=True)
class InitialCalibration:
    """Calibración métrica inicial aproximada sin marcador físico."""

    camera_height_m: float = 1.20
    camera_pitch_deg: float = 30.0
    camera_roll_deg: float = 0.0


def build_initial_homography(
    height_m: float,
    pitch_deg: float,
    roll_deg: float = 0.0,
) -> Tuple[np.ndarray, np.ndarray]:
    """Construye (H_g2n, H_n2g) entre el plano del suelo Z=0 y rayos normalizados de cámara.

    Marco de suelo G: origen bajo la cámara inicial, +X derecha, +Y avance, +Z arriba.
    Marco óptico C: +X derecha, +Y abajo, +Z adelante.
    pitch_deg > 0 inclina la cámara hacia abajo; roll_deg rota en torno a +Z_c.
    """
    h = max(0.20, float(height_m))
    theta = math.radians(float(np.clip(pitch_deg, 5.0, 85.0)))
    phi = math.radians(float(np.clip(roll_deg, -45.0, 45.0)))

    st, ct = math.sin(theta), math.cos(theta)
    r_pitch = np.array(
        [
            [1.0, 0.0, 0.0],
            [0.0, -st, -ct],
            [0.0, ct, -st],
        ],
        dtype=np.float64,
    )
    if abs(phi) > 1e-9:
        sp, cp = math.sin(phi), math.cos(phi)
        r_roll = np.array(
            [
                [cp, -sp, 0.0],
                [sp, cp, 0.0],
                [0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )
        r_cg = r_roll @ r_pitch
    else:
        r_cg = r_pitch

    t_cg = -r_cg @ np.array([0.0, 0.0, h], dtype=np.float64)
    h_g2n = np.column_stack([r_cg[:, 0], r_cg[:, 1], t_cg]).astype(np.float64)
    h_n2g = np.linalg.inv(h_g2n)
    return h_g2n, h_n2g


def normalize_homography_g2n(
    H_g2n: Optional[np.ndarray],
    ref_ground_xy: Optional[np.ndarray] = None,
) -> Optional[np.ndarray]:
    """Normaliza la escala y el signo quiral (Z_c > 0 frente a cámara) de H_g2n."""
    if H_g2n is None:
        return None
    H = np.asarray(H_g2n, dtype=np.float64)
    if H.shape != (3, 3) or not np.all(np.isfinite(H)):
        return None
    det = float(np.linalg.det(H))
    if abs(det) <= 1e-10:
        return None

    n1 = float(np.linalg.norm(H[:, 0]))
    n2 = float(np.linalg.norm(H[:, 1]))
    scale = 0.5 * (n1 + n2)
    if not math.isfinite(scale) or scale < 1e-9:
        return None
    H = H / scale

    if ref_ground_xy is not None and len(ref_ground_xy) > 0:
        pts = np.asarray(ref_ground_xy, dtype=np.float64).reshape(-1, 2)
        homog = np.column_stack([pts, np.ones(len(pts), dtype=np.float64)])
        zc = (H @ homog.T)[2]
        if float(np.median(zc)) < 0.0:
            H = -H
    else:
        test = H @ np.array([0.0, 1.5, 1.0], dtype=np.float64)
        if float(test[2]) < 0.0:
            H = -H

    return H


def invert_homography(H: np.ndarray) -> Optional[np.ndarray]:
    """Invierte una homografía 3x3 validando condicionamiento."""
    H_arr = np.asarray(H, dtype=np.float64)
    if H_arr.shape != (3, 3) or not np.all(np.isfinite(H_arr)):
        return None
    if abs(float(np.linalg.det(H_arr))) <= 1e-11:
        return None
    try:
        H_inv = np.linalg.inv(H_arr)
    except np.linalg.LinAlgError:
        return None
    if not np.all(np.isfinite(H_inv)):
        return None
    return H_inv


def project_homography_to_se3(
    H_g2n: Optional[np.ndarray],
    ref_ground_xy: Optional[np.ndarray] = None,
) -> Optional[Tuple[np.ndarray, np.ndarray, np.ndarray]]:
    """Proyecta una homografía 8-DOF suelo->cámara al grupo métrico rígido SE(3) (R ∈ SO(3), t ∈ R^3)."""
    H = normalize_homography_g2n(H_g2n, ref_ground_xy=ref_ground_xy)
    if H is None:
        return None

    h1 = H[:, 0]
    h2 = H[:, 1]
    h3 = H[:, 2]
    n1 = float(np.linalg.norm(h1))
    n2 = float(np.linalg.norm(h2))
    if n1 < 1e-8 or n2 < 1e-8:
        return None
    scale = 0.5 * (n1 + n2)

    r1 = h1 / n1
    r2 = h2 / n2
    r3 = np.cross(r1, r2)
    M = np.column_stack([r1, r2, r3])
    try:
        U, _, Vt = np.linalg.svd(M)
    except np.linalg.LinAlgError:
        return None
    R = U @ Vt
    if float(np.linalg.det(R)) < 0.0:
        U[:, -1] *= -1.0
        R = U @ Vt

    t = (h3 / scale).astype(np.float64)
    H_se3 = np.column_stack([R[:, 0], R[:, 1], t]).astype(np.float64)
    if not np.all(np.isfinite(H_se3)) or abs(float(np.linalg.det(H_se3))) <= 1e-10:
        return None

    if ref_ground_xy is not None and len(ref_ground_xy) > 0:
        pts = np.asarray(ref_ground_xy, dtype=np.float64).reshape(-1, 2)
        homog = np.column_stack([pts, np.ones(len(pts), dtype=np.float64)])
        zc = (H_se3 @ homog.T)[2]
        if float(np.median(zc)) < 0.0:
            return None
    else:
        if float((H_se3 @ np.array([0.0, 1.5, 1.0], dtype=np.float64))[2]) < 0.0:
            return None

    return H_se3, R.astype(np.float64), t


def refine_planar_pose_se3(
    ground_xy: np.ndarray,
    curr_px: np.ndarray,
    K: np.ndarray,
    D: Optional[np.ndarray],
    H_init: np.ndarray,
) -> Optional[Tuple[np.ndarray, np.ndarray, np.ndarray]]:
    """Refina la pose 6-DOF sobre el plano Z=0 mediante Levenberg-Marquardt (solvePnPRefineLM)."""
    g_pts = np.asarray(ground_xy, dtype=np.float64).reshape(-1, 2)
    px_pts = np.asarray(curr_px, dtype=np.float64).reshape(-1, 2)
    if len(g_pts) < 4 or len(g_pts) != len(px_pts):
        return None

    proj = project_homography_to_se3(H_init, ref_ground_xy=g_pts)
    if proj is None:
        return None
    _, R_init, t_init = proj

    K_arr = np.asarray(K, dtype=np.float64).reshape(3, 3)
    D_arr = (
        np.zeros(5, dtype=np.float64)
        if D is None or len(D) == 0
        else np.asarray(D, dtype=np.float64).reshape(-1)
    )
    pts_3d = np.column_stack([g_pts, np.zeros(len(g_pts), dtype=np.float64)]).astype(np.float64)

    try:
        rvec, _ = cv2.Rodrigues(R_init)
        tvec = t_init.reshape(3, 1).astype(np.float64)
        rvec_ref, tvec_ref = cv2.solvePnPRefineLM(
            pts_3d,
            px_pts,
            K_arr,
            D_arr,
            rvec.copy(),
            tvec.copy(),
        )
        R_ref, _ = cv2.Rodrigues(rvec_ref)
        t_ref = tvec_ref.reshape(3).astype(np.float64)
    except cv2.error:
        return None

    H_ref = np.column_stack([R_ref[:, 0], R_ref[:, 1], t_ref]).astype(np.float64)
    if not np.all(np.isfinite(H_ref)) or abs(float(np.linalg.det(H_ref))) <= 1e-10:
        return None

    homog = np.column_stack([g_pts, np.ones(len(g_pts), dtype=np.float64)])
    zc = (H_ref @ homog.T)[2]
    if float(np.median(zc)) <= 0.05:
        return None

    return H_ref, R_ref.astype(np.float64), t_ref


def extract_camera_angles_deg(H_g2n: np.ndarray) -> Tuple[float, float, float]:
    """Extrae (pitch_deg, roll_deg, cam_height_m) desde una homografía suelo->cámara."""
    proj = project_homography_to_se3(H_g2n)
    if proj is None:
        return 30.0, 0.0, 1.20
    _, R, t = proj
    cam_g = -R.T @ t
    cam_h = float(abs(cam_g[2]))
    sin_pitch = float(np.clip(-R[2, 2], -1.0, 1.0))
    pitch_deg = math.degrees(math.asin(sin_pitch))
    roll_deg = math.degrees(math.atan2(float(R[0, 2]), float(-R[1, 2])))
    return pitch_deg, roll_deg, cam_h


def estimate_initial_pitch_deg(
    semantic_mask: Optional[np.ndarray],
    K: np.ndarray,
    default_pitch_deg: float = 30.0,
    floor_class_id: int = 1,
) -> float:
    """Estima la inclinación inicial (pitch) desde el borde superior de la componente principal de suelo."""
    if semantic_mask is None or semantic_mask.ndim != 2:
        return float(default_pitch_deg)
    h, w = semantic_mask.shape[:2]
    if h < 16 or w < 16:
        return float(default_pitch_deg)

    floor_u8 = (semantic_mask == int(floor_class_id)).astype(np.uint8)
    n_labels, labels, stats, _ = cv2.connectedComponentsWithStats(floor_u8, connectivity=8)
    min_area = max(300, int(0.05 * h * w))
    chosen_mask = np.zeros((h, w), dtype=bool)
    for lbl in range(1, n_labels):
        area = int(stats[lbl, cv2.CC_STAT_AREA])
        top = int(stats[lbl, cv2.CC_STAT_TOP])
        height_bb = int(stats[lbl, cv2.CC_STAT_HEIGHT])
        bottom = top + height_bb
        if area >= min_area and bottom >= h // 2 and height_bb >= int(0.15 * h):
            chosen_mask |= (labels == lbl)

    bot_ctr_floor = float(
        np.mean(floor_u8[int(0.82 * h) :, int(0.25 * w) : int(0.75 * w)])
    ) if (h >= 16 and w >= 16) else 1.0
    ys_raw = np.flatnonzero(np.any(chosen_mask, axis=1))
    has_raw_ys = len(ys_raw) >= max(10, int(0.15 * h))
    v_top_raw = float(np.percentile(ys_raw, 4.0)) if has_raw_ys else float(h)
    portrait_feet_view = (h > w) and (
        (bot_ctr_floor < 0.72 and bool(np.any(floor_u8[int(0.75 * h) :, :])))
        or (has_raw_ys and v_top_raw <= 0.42 * float(h) and float(np.percentile(ys_raw, 96.0)) >= 0.75 * float(h))
    )

    ys = ys_raw
    if not has_raw_ys:
        if portrait_feet_view:
            return float(max(44.0, default_pitch_deg))
        return float(default_pitch_deg)

    v_top = v_top_raw
    v_bot = float(np.percentile(ys, 96.0))
    K_arr = np.asarray(K, dtype=np.float64).reshape(3, 3)
    fy = max(50.0, float(K_arr[1, 1]))
    cy = float(K_arr[1, 2])
    horizon_angle_deg = math.degrees(math.atan2(cy - v_top, fy))
    if portrait_feet_view and v_bot >= 0.75 * float(h):
        if v_top <= 0.35 * float(h):
            # En cámara vertical mirando hacia los pies, el borde superior del suelo suele ser pared/mueble cercano (~3-4 m)
            offset_deg = 12.0 + 6.0 * max(0.0, 1.0 - v_top / (0.35 * float(h)))
            return float(np.clip(horizon_angle_deg + offset_deg, 38.0, 54.0))
        # Si muebles cercanos ocultan el suelo superior pero el suelo llega hasta los pies, v_top no es horizonte
        return float(max(44.0, default_pitch_deg))
    offset_deg = 4.5 if v_top <= 0.06 * float(h) else 7.5
    pitch_est = float(np.clip(horizon_angle_deg + offset_deg, 8.0, 34.0))
    return pitch_est


def regularize_homography_height(
    H_g2n: Optional[np.ndarray],
    ref_height_m: float,
    min_ratio: float = 0.84,
    max_ratio: float = 1.18,
    blend: float = 0.25,
    ref_ground_xy: Optional[np.ndarray] = None,
) -> Optional[np.ndarray]:
    """Aplica regularización suave de altura de cámara sobre la proyección SE(3) de H_g2n."""
    proj = project_homography_to_se3(H_g2n, ref_ground_xy=ref_ground_xy)
    if proj is None:
        return None
    _, R, t = proj
    cam_g = -R.T @ t
    cam_h = float(abs(cam_g[2]))
    h_ref = max(0.20, float(ref_height_m))
    h_min = float(min_ratio) * h_ref
    h_max = float(max_ratio) * h_ref
    if h_min <= cam_h <= h_max:
        return None

    h_clamped = float(np.clip(cam_h, h_min, h_max))
    h_new = cam_h + float(np.clip(blend, 0.0, 1.0)) * (h_clamped - cam_h)
    sign_z = 1.0 if cam_g[2] >= 0.0 else -1.0
    cam_g_new = np.array([cam_g[0], cam_g[1], sign_z * h_new], dtype=np.float64)
    t_new = (-R @ cam_g_new).astype(np.float64)
    H_reg = np.column_stack([R[:, 0], R[:, 1], t_new]).astype(np.float64)
    if not np.all(np.isfinite(H_reg)) or abs(float(np.linalg.det(H_reg))) <= 1e-10:
        return None

    if ref_ground_xy is not None and len(ref_ground_xy) > 0:
        pts = np.asarray(ref_ground_xy, dtype=np.float64).reshape(-1, 2)
        homog = np.column_stack([pts, np.ones(len(pts), dtype=np.float64)])
        zc = (H_reg @ homog.T)[2]
        if float(np.median(zc)) <= 0.05:
            return None
    else:
        if float((H_reg @ np.array([0.0, 1.5, 1.0], dtype=np.float64))[2]) <= 0.05:
            return None

    return H_reg


def regularize_homography_roll(
    H_g2n: Optional[np.ndarray],
    ref_roll_deg: float = 0.0,
    max_abs_roll_deg: float = 10.0,
    blend: float = 0.25,
    ref_ground_xy: Optional[np.ndarray] = None,
) -> Optional[np.ndarray]:
    """Atenúa suavemente la deriva de alabeo (roll) preservando pitch, yaw y posición 3D."""
    proj = project_homography_to_se3(H_g2n, ref_ground_xy=ref_ground_xy)
    if proj is None:
        return None
    H_se3, R, t = proj
    _, roll_deg, _ = extract_camera_angles_deg(H_se3)
    diff = (roll_deg - float(ref_roll_deg) + 180.0) % 360.0 - 180.0
    max_roll = max(0.5, float(max_abs_roll_deg))
    if abs(diff) <= max_roll:
        return None

    target_diff = float(np.clip(diff, -max_roll, max_roll))
    dphi = math.radians(float(np.clip(blend, 0.0, 1.0)) * (target_diff - diff))
    c, s = math.cos(dphi), math.sin(dphi)
    R_z = np.array(
        [
            [c, -s, 0.0],
            [s, c, 0.0],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    R_new = R_z @ R
    cam_g = -R.T @ t
    t_new = (-R_new @ cam_g).astype(np.float64)
    H_reg = np.column_stack([R_new[:, 0], R_new[:, 1], t_new]).astype(np.float64)
    if not np.all(np.isfinite(H_reg)) or abs(float(np.linalg.det(H_reg))) <= 1e-10:
        return None

    if ref_ground_xy is not None and len(ref_ground_xy) > 0:
        pts = np.asarray(ref_ground_xy, dtype=np.float64).reshape(-1, 2)
        homog = np.column_stack([pts, np.ones(len(pts), dtype=np.float64)])
        zc = (H_reg @ homog.T)[2]
        if float(np.median(zc)) <= 0.05:
            return None
    else:
        if float((H_reg @ np.array([0.0, 1.5, 1.0], dtype=np.float64))[2]) <= 0.05:
            return None

    return H_reg


def undistort_points_norm(
    pts_px: np.ndarray,
    K: np.ndarray,
    D: Optional[np.ndarray],
) -> np.ndarray:
    """Convierte puntos (N, 2) en píxeles a coordenadas normalizadas sin distorsión (N, 2)."""
    pts = np.asarray(pts_px, dtype=np.float64).reshape(-1, 2)
    if len(pts) == 0:
        return np.empty((0, 2), dtype=np.float64)
    K_arr = np.asarray(K, dtype=np.float64).reshape(3, 3)
    D_arr = (
        np.zeros(5, dtype=np.float64)
        if D is None or len(D) == 0
        else np.asarray(D, dtype=np.float64).reshape(-1)
    )
    if np.any(np.abs(D_arr) > 1e-12):
        und = cv2.undistortPoints(pts.reshape(-1, 1, 2), K_arr, D_arr).reshape(-1, 2)
        return und.astype(np.float64)
    fx, fy = float(K_arr[0, 0]), float(K_arr[1, 1])
    cx, cy = float(K_arr[0, 2]), float(K_arr[1, 2])
    return np.column_stack([(pts[:, 0] - cx) / fx, (pts[:, 1] - cy) / fy]).astype(np.float64)


def map_norm_to_ground(pts_norm: np.ndarray, H_n2g: np.ndarray, min_w: float = 1e-4) -> Tuple[np.ndarray, np.ndarray]:
    """Proyecta puntos normalizados (N, 2) al plano del suelo (X_g, Y_g) mediante H_n2g."""
    pts = np.asarray(pts_norm, dtype=np.float64).reshape(-1, 2)
    if len(pts) == 0:
        return np.empty((0, 2), dtype=np.float64), np.empty((0,), dtype=bool)
    homog = np.column_stack([pts, np.ones(len(pts), dtype=np.float64)])
    proj = (np.asarray(H_n2g, dtype=np.float64) @ homog.T).T
    w = proj[:, 2]
    valid = np.isfinite(w) & (np.abs(w) > float(min_w))
    xy = np.zeros((len(pts), 2), dtype=np.float64)
    if np.any(valid):
        xy[valid] = proj[valid, :2] / w[valid, None]
    valid &= np.all(np.isfinite(xy), axis=1)
    return xy, valid


def project_ground_points_to_px(
    ground_xy: np.ndarray,
    H_g2n: np.ndarray,
    K: np.ndarray,
    D: Optional[np.ndarray],
    z_near: float = 0.08,
) -> Tuple[np.ndarray, np.ndarray]:
    """Proyecta puntos del suelo (N, 2) a píxeles raw aplicando distorsión (K, D)."""
    pts = np.asarray(ground_xy, dtype=np.float64).reshape(-1, 2)
    if len(pts) == 0:
        return np.empty((0, 2), dtype=np.float64), np.empty((0,), dtype=bool)

    homog = np.column_stack([pts, np.ones(len(pts), dtype=np.float64)])
    pts_cam = (np.asarray(H_g2n, dtype=np.float64) @ homog.T).T
    valid = np.all(np.isfinite(pts_cam), axis=1) & (pts_cam[:, 2] > float(z_near))

    uv_out = np.zeros((len(pts), 2), dtype=np.float64)
    if not np.any(valid):
        return uv_out, valid

    K_arr = np.asarray(K, dtype=np.float64).reshape(3, 3)
    valid_cam = pts_cam[valid]
    if _has_distortion(D):
        D_arr = np.asarray(D, dtype=np.float64).reshape(-1)
        uv_proj, _ = cv2.projectPoints(valid_cam, _ZEROS_3X1, _ZEROS_3X1, K_arr, D_arr)
        uv_flat = uv_proj.reshape(-1, 2)
    else:
        fx, fy = float(K_arr[0, 0]), float(K_arr[1, 1])
        cx, cy = float(K_arr[0, 2]), float(K_arr[1, 2])
        inv_z = 1.0 / valid_cam[:, 2]
        uv_flat = np.column_stack([fx * valid_cam[:, 0] * inv_z + cx, fy * valid_cam[:, 1] * inv_z + cy])
    uv_out[valid] = uv_flat
    valid[valid] &= np.all(np.isfinite(uv_flat), axis=1)
    return uv_out, valid


def project_ground_polygon(
    corners_xy: np.ndarray,
    H_g2n: np.ndarray,
    K: np.ndarray,
    D: Optional[np.ndarray],
    width: int,
    height: int,
    z_near: float = 0.08,
    samples_per_edge: int = 6,
    frustum_bounds: Optional[Tuple[float, float, float, float]] = None,
) -> Optional[np.ndarray]:
    """Proyecta un polígono 2D del suelo sobre la imagen recortando primero contra el frustum."""
    pts_g = np.asarray(corners_xy, dtype=np.float64).reshape(-1, 2)
    if len(pts_g) < 3:
        return None
    homog = np.column_stack([pts_g, np.ones(len(pts_g), dtype=np.float64)])
    pts_cam = (np.asarray(H_g2n, dtype=np.float64) @ homog.T).T
    if not np.all(np.isfinite(pts_cam)):
        return None

    K_arr = np.asarray(K, dtype=np.float64).reshape(3, 3)
    D_arr = (
        np.zeros(5, dtype=np.float64)
        if D is None or len(D) == 0
        else np.asarray(D, dtype=np.float64).reshape(-1)
    )
    bounds = (
        frustum_bounds
        if frustum_bounds is not None
        else compute_frustum_tangents(K_arr, D_arr, width, height)
    )
    clipped = clip_polygon_frustum(pts_cam, bounds, z_near=z_near)
    if len(clipped) < 3:
        return None

    dense = subdivide_polygon_edges(clipped, samples_per_edge=samples_per_edge)
    if _has_distortion(D):
        uv, _ = cv2.projectPoints(dense, _ZEROS_3X1, _ZEROS_3X1, K_arr, D_arr)
        uv_pts = uv.reshape(-1, 2)
    else:
        fx, fy = float(K_arr[0, 0]), float(K_arr[1, 1])
        cx, cy = float(K_arr[0, 2]), float(K_arr[1, 2])
        inv_z = 1.0 / dense[:, 2]
        uv_pts = np.column_stack([fx * dense[:, 0] * inv_z + cx, fy * dense[:, 1] * inv_z + cy])
    if len(uv_pts) < 3 or not np.all(np.isfinite(uv_pts)):
        return None
    return uv_pts


def estimate_camera_ground_pose(
    H_g2n: np.ndarray,
    H_n2g: Optional[np.ndarray] = None,
) -> Tuple[np.ndarray, float, np.ndarray, float]:
    """Estima (cam_xy, cam_height_m, fwd_xy, yaw_deg) en el marco del suelo desde H_g2n."""
    _ = H_n2g
    H = np.asarray(H_g2n, dtype=np.float64)
    h1 = H[:, 0]
    h2 = H[:, 1]
    h3 = H[:, 2]
    scale = max(1e-9, 0.5 * (float(np.linalg.norm(h1)) + float(np.linalg.norm(h2))))
    r1 = h1 / max(1e-9, float(np.linalg.norm(h1)))
    r2 = h2 / max(1e-9, float(np.linalg.norm(h2)))
    r3 = np.cross(r1, r2)
    M = np.column_stack([r1, r2, r3])
    U, _, Vt = np.linalg.svd(M)
    R = U @ Vt
    if float(np.linalg.det(R)) < 0.0:
        U[:, -1] *= -1.0
        R = U @ Vt

    t_cg = h3 / scale
    cam_g = -R.T @ t_cg
    cam_xy = cam_g[:2].astype(np.float64)
    cam_height_m = float(abs(cam_g[2]))

    # Proyección directa del eje óptico +Z_c sobre el plano del suelo (X_g, Y_g)
    z_cam_in_g = R[2, :]
    cand = z_cam_in_g[:2]
    if float(np.linalg.norm(cand)) < 0.18:
        # Si la cámara mira casi verticalmente hacia abajo, usar el borde superior (-Y_c)
        cand = -R[1, :2]
    nrm = float(np.linalg.norm(cand))
    fwd_xy = (cand / nrm) if nrm > 1e-6 else np.array([0.0, 1.0], dtype=np.float64)

    yaw_deg = math.degrees(math.atan2(float(fwd_xy[1]), float(fwd_xy[0])))
    return cam_xy, cam_height_m, fwd_xy.astype(np.float64), yaw_deg


def warp_mask_between_frames(
    mask_u8: np.ndarray,
    H_g2n_now: np.ndarray,
    H_n2g_seg: np.ndarray,
    K: np.ndarray,
    width: int,
    height: int,
) -> Tuple[np.ndarray, np.ndarray]:
    """Proyecta una máscara semántica del instante t_seg al instante t_now vía homografía."""
    w = int(width)
    h = int(height)
    if mask_u8.shape[0] != h or mask_u8.shape[1] != w:
        src = cv2.resize(mask_u8, (w, h), interpolation=cv2.INTER_NEAREST)
    else:
        src = mask_u8

    K_arr = np.asarray(K, dtype=np.float64).reshape(3, 3)
    try:
        K_inv = np.linalg.inv(K_arr)
    except np.linalg.LinAlgError:
        return np.zeros((h, w), dtype=np.uint8), np.zeros((h, w), dtype=bool)

    H_px = K_arr @ np.asarray(H_g2n_now, dtype=np.float64) @ np.asarray(H_n2g_seg, dtype=np.float64) @ K_inv
    if not np.all(np.isfinite(H_px)) or abs(float(np.linalg.det(H_px))) < 1e-12:
        return np.zeros((h, w), dtype=np.uint8), np.zeros((h, w), dtype=bool)

    warped_mask = cv2.warpPerspective(
        src,
        H_px,
        (w, h),
        flags=cv2.INTER_NEAREST,
        borderMode=cv2.BORDER_CONSTANT,
        borderValue=0,
    )
    ones = np.full((h, w), 255, dtype=np.uint8)
    warped_fov_u8 = cv2.warpPerspective(
        ones,
        H_px,
        (w, h),
        flags=cv2.INTER_NEAREST,
        borderMode=cv2.BORDER_CONSTANT,
        borderValue=0,
    )
    return warped_mask, warped_fov_u8 > 0


def compute_frame_homography_px(
    H_g2n_dst: np.ndarray,
    H_n2g_src: np.ndarray,
    K: np.ndarray,
    K_inv: Optional[np.ndarray] = None,
) -> Optional[np.ndarray]:
    """Calcula la homografía en píxeles H_px = K @ H_g2n_dst @ H_n2g_src @ K^-1."""
    K_arr = np.asarray(K, dtype=np.float64).reshape(3, 3)
    if K_inv is None:
        try:
            K_inv_arr = np.linalg.inv(K_arr)
        except np.linalg.LinAlgError:
            return None
    else:
        K_inv_arr = np.asarray(K_inv, dtype=np.float64).reshape(3, 3)

    H_px = K_arr @ np.asarray(H_g2n_dst, dtype=np.float64) @ np.asarray(H_n2g_src, dtype=np.float64) @ K_inv_arr
    if not np.all(np.isfinite(H_px)) or abs(float(np.linalg.det(H_px))) < 1e-12:
        return None
    return H_px


def warp_binary_mask_between_frames(
    mask_u8: np.ndarray,
    H_g2n_now: np.ndarray,
    H_n2g_seg: np.ndarray,
    K: np.ndarray,
    width: int,
    height: int,
    K_inv: Optional[np.ndarray] = None,
    border_value: int = 0,
) -> np.ndarray:
    """Proyecta una máscara binaria uint8 con una sola llamada a cv2.warpPerspective."""
    w = int(width)
    h = int(height)
    if mask_u8.shape[0] != h or mask_u8.shape[1] != w:
        src = cv2.resize(mask_u8, (w, h), interpolation=cv2.INTER_NEAREST)
    else:
        src = mask_u8

    H_px = compute_frame_homography_px(H_g2n_now, H_n2g_seg, K, K_inv=K_inv)
    if H_px is None:
        return np.zeros((h, w), dtype=np.uint8)

    return cv2.warpPerspective(
        src,
        H_px,
        (w, h),
        flags=cv2.INTER_NEAREST,
        borderMode=cv2.BORDER_CONSTANT,
        borderValue=int(border_value),
    )


def sample_mask_via_homography(
    mask_u8: np.ndarray,
    pts_px: np.ndarray,
    H_now_to_seg_px: Optional[np.ndarray],
    outside_value: int = 255,
) -> np.ndarray:
    """Muestrea clases de `mask_u8` en puntos (N, 2) proyectándolos en O(N) con H_now_to_seg_px."""
    pts = np.asarray(pts_px, dtype=np.float64).reshape(-1, 2)
    n = len(pts)
    out = np.full(n, int(outside_value), dtype=np.uint8)
    if n == 0 or H_now_to_seg_px is None or mask_u8 is None:
        return out

    h, w = mask_u8.shape[:2]
    homog = np.column_stack([pts, np.ones(n, dtype=np.float64)])
    proj = (np.asarray(H_now_to_seg_px, dtype=np.float64) @ homog.T).T
    wz = proj[:, 2]
    valid = np.isfinite(wz) & (np.abs(wz) > 1e-6)
    if not np.any(valid):
        return out

    us = np.round(proj[valid, 0] / wz[valid]).astype(np.int32)
    vs = np.round(proj[valid, 1] / wz[valid]).astype(np.int32)
    in_bounds = (us >= 0) & (us < w) & (vs >= 0) & (vs < h)
    if np.any(in_bounds):
        valid_idx = np.flatnonzero(valid)[in_bounds]
        out[valid_idx] = mask_u8[vs[in_bounds], us[in_bounds]]
    return out


class HomographyHistory:
    """Buffer circular temporal para emparejar máscaras tardías con su homografía exacta."""

    def __init__(self, max_entries: int = 90) -> None:
        self._entries: Deque[Tuple[int, float, np.ndarray, np.ndarray]] = deque(maxlen=max(10, int(max_entries)))

    def clear(self) -> None:
        self._entries.clear()

    def add(self, stamp_ns: int, mono_s: float, H_g2n: np.ndarray, H_n2g: np.ndarray) -> None:
        self._entries.append((int(stamp_ns), float(mono_s), H_g2n.copy(), H_n2g.copy()))

    def latest(self) -> Optional[Tuple[int, float, np.ndarray, np.ndarray]]:
        if not self._entries:
            return None
        return self._entries[-1]

    def lookup(
        self,
        target_stamp_ns: int,
        max_diff_ms: float = 80.0,
    ) -> Optional[Tuple[int, np.ndarray, np.ndarray]]:
        if not self._entries:
            return None
        target = int(target_stamp_ns)
        max_ns = int(float(max_diff_ms) * 1_000_000.0)

        before = None
        after = None
        best_entry = None
        best_diff_ns = None
        for stamp_ns, _mono_s, H_g2n, H_n2g in self._entries:
            diff = abs(stamp_ns - target)
            if best_diff_ns is None or diff < best_diff_ns:
                best_diff_ns = diff
                best_entry = (stamp_ns, H_g2n, H_n2g)
            if stamp_ns <= target and (before is None or stamp_ns > before[0]):
                before = (stamp_ns, H_g2n, H_n2g)
            if stamp_ns >= target and (after is None or stamp_ns < after[0]):
                after = (stamp_ns, H_g2n, H_n2g)

        if before is not None and after is not None and before[0] < target < after[0]:
            span = after[0] - before[0]
            if span <= max_ns:
                alpha = float(target - before[0]) / float(span)
                H_blend = (1.0 - alpha) * before[1] + alpha * after[1]
                proj = project_homography_to_se3(H_blend)
                if proj is not None:
                    H_se3, _, _ = proj
                    H_inv = invert_homography(H_se3)
                    if H_inv is not None:
                        return target, H_se3, H_inv

        if best_entry is None or best_diff_ns is None or best_diff_ns > max_ns:
            return None
        return best_entry

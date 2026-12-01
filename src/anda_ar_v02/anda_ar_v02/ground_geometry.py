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

    fwd_xy: Optional[np.ndarray] = None
    inv_h = H_n2g if H_n2g is not None else invert_homography(H)
    if inv_h is not None:
        # Proyecta dos puntos del eje central vertical de imagen (cercano y más lejano)
        for y_far, y_near in ((0.08, 0.25), (0.20, 0.35), (-0.05, 0.15)):
            probe_n = np.array([[0.0, y_near], [0.0, y_far]], dtype=np.float64)
            probe_g, ok = map_norm_to_ground(probe_n, inv_h)
            if bool(ok[0] and ok[1]):
                vec = probe_g[1] - probe_g[0]
                # Verificar que el rayo cercano apunte hacia adelante respecto al plano
                p_near_cam = H @ np.array([probe_g[0, 0], probe_g[0, 1], 1.0], dtype=np.float64)
                p_far_cam = H @ np.array([probe_g[1, 0], probe_g[1, 1], 1.0], dtype=np.float64)
                if p_near_cam[2] > 0.05 and p_far_cam[2] > 0.05:
                    nrm = float(np.linalg.norm(vec))
                    if nrm > 1e-4:
                        fwd_xy = vec / nrm
                        break

    if fwd_xy is None:
        # Fallback usando el eje óptico +Z_c proyectado en el plano del suelo (X_g, Y_g)
        z_cam_in_g = R.T @ np.array([0.0, 0.0, 1.0], dtype=np.float64)
        cand = z_cam_in_g[:2]
        if float(np.linalg.norm(cand)) < 0.15:
            y_cam_in_g = R.T @ np.array([0.0, -1.0, 0.0], dtype=np.float64)
            cand = y_cam_in_g[:2]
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
        best_entry = None
        best_diff_ns = None
        target = int(target_stamp_ns)
        max_ns = int(float(max_diff_ms) * 1_000_000.0)
        for stamp_ns, _mono_s, H_g2n, H_n2g in self._entries:
            diff = abs(stamp_ns - target)
            if best_diff_ns is None or diff < best_diff_ns:
                best_diff_ns = diff
                best_entry = (stamp_ns, H_g2n, H_n2g)
        if best_entry is None or best_diff_ns is None or best_diff_ns > max_ns:
            return None
        return best_entry

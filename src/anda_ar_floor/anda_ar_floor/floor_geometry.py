"""Geometría de cámara calibrada e intersección rayo-plano para reconstrucción del suelo."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional, Tuple

import cv2
import numpy as np

CLASS_FLOOR_DEFAULT = 1


@dataclass(frozen=True)
class RayTable:
    """Tabla precalculada de rayos normalizados en el marco óptico de la cámara."""

    width: int
    height: int
    stride: int
    undistorted_mask: bool
    calib_key: Tuple[int, int, int, bool, bytes, bytes]
    rays_cam: np.ndarray
    ray_norms: np.ndarray


@dataclass(frozen=True)
class FloorProjectionResult:
    """Resultado métrico de proyectar píxeles de suelo sobre el plano Z = ground_plane_z."""

    valid: bool
    reason: str
    points_xyz: np.ndarray
    raw_floor_pixels: int
    eroded_floor_pixels: int
    projected_points: int
    rejected_upward_or_horizon: int
    rejected_range: int


def build_ray_table(
    K: np.ndarray,
    D: Optional[np.ndarray],
    width: int,
    height: int,
    sample_stride: int = 2,
    mask_is_undistorted: bool = False,
) -> RayTable:
    """Construye la malla de rayos `[x_n, y_n, 1]` para la resolución y distorsión activas."""
    w = int(width)
    h = int(height)
    stride = max(1, int(sample_stride))
    K_arr = np.asarray(K, dtype=np.float64).reshape(3, 3)
    D_arr = (
        np.zeros(5, dtype=np.float64)
        if D is None or len(D) == 0
        else np.asarray(D, dtype=np.float64).reshape(-1)
    )
    calib_key = (w, h, stride, bool(mask_is_undistorted), K_arr.tobytes(), D_arr.tobytes())

    us = np.arange(0, w, stride, dtype=np.float64)
    vs = np.arange(0, h, stride, dtype=np.float64)
    grid_u, grid_v = np.meshgrid(us, vs)
    pts = np.stack([grid_u.ravel(), grid_v.ravel()], axis=1).reshape(-1, 1, 2)

    if mask_is_undistorted:
        new_k, _ = cv2.getOptimalNewCameraMatrix(K_arr, D_arr, (w, h), 0.0, (w, h))
        und = cv2.undistortPoints(pts, new_k, None).reshape(len(vs), len(us), 2)
    else:
        und = cv2.undistortPoints(pts, K_arr, D_arr).reshape(len(vs), len(us), 2)

    rays = np.empty((len(vs), len(us), 3), dtype=np.float32)
    rays[:, :, :2] = und.astype(np.float32)
    rays[:, :, 2] = 1.0
    norms = np.linalg.norm(rays, axis=2).astype(np.float32)

    return RayTable(
        width=w,
        height=h,
        stride=stride,
        undistorted_mask=bool(mask_is_undistorted),
        calib_key=calib_key,
        rays_cam=rays,
        ray_norms=norms,
    )


def erode_floor_mask(
    mask: np.ndarray,
    floor_class_id: int = CLASS_FLOOR_DEFAULT,
    erode_px: int = 4,
) -> Tuple[np.ndarray, int]:
    """Aísla únicamente la clase suelo y erosiona bordes para evitar proyectar objetos elevados."""
    raw_floor = mask == int(floor_class_id)
    raw_count = int(np.count_nonzero(raw_floor))
    px = max(0, int(erode_px))
    if px == 0 or raw_count == 0:
        return raw_floor, raw_count

    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * px + 1, 2 * px + 1))
    eroded_u8 = cv2.erode(
        raw_floor.astype(np.uint8),
        kernel,
        borderType=cv2.BORDER_REPLICATE,
    )
    return eroded_u8.astype(bool), raw_count


def _empty_projection(
    valid: bool,
    reason: str,
    raw_floor_pixels: int = 0,
    eroded_floor_pixels: int = 0,
) -> FloorProjectionResult:
    return FloorProjectionResult(
        valid=valid,
        reason=reason,
        points_xyz=np.empty((0, 3), dtype=np.float32),
        raw_floor_pixels=raw_floor_pixels,
        eroded_floor_pixels=eroded_floor_pixels,
        projected_points=0,
        rejected_upward_or_horizon=0,
        rejected_range=0,
    )


def project_floor_pixels_to_ground(
    mask: np.ndarray,
    ray_table: RayTable,
    T_world_cam: np.ndarray,
    ground_plane_z: float = 0.0,
    floor_class_id: int = CLASS_FLOOR_DEFAULT,
    erode_px: int = 4,
    min_camera_height_m: float = 0.08,
    min_grazing_angle_deg: float = 6.0,
    min_range_m: float = 0.15,
    max_range_m: float = 3.5,
) -> FloorProjectionResult:
    """Intersecta rayos de píxeles de suelo con el plano Z = ground_plane_z en mundo."""
    if mask.ndim != 2:
        raise ValueError(f"La máscara debe ser 2D mono8, recibido shape={mask.shape}")
    if mask.shape[0] != ray_table.height or mask.shape[1] != ray_table.width:
        raise ValueError(
            f"Resolución incompatible: máscara={mask.shape[1]}x{mask.shape[0]}, "
            f"ray_table={ray_table.width}x{ray_table.height}"
        )

    cam_pos = np.asarray(T_world_cam[:3, 3], dtype=np.float64)
    cam_height = float(cam_pos[2]) - float(ground_plane_z)
    if cam_height < float(min_camera_height_m):
        return _empty_projection(False, "camera_below_ground")

    eroded_floor, raw_count = erode_floor_mask(mask, floor_class_id=floor_class_id, erode_px=erode_px)
    if raw_count == 0:
        return _empty_projection(True, "no_floor_pixels", raw_floor_pixels=0, eroded_floor_pixels=0)

    stride = ray_table.stride
    floor_sub = eroded_floor[::stride, ::stride]
    eroded_sub_count = int(np.count_nonzero(floor_sub))
    if eroded_sub_count == 0:
        return _empty_projection(
            True,
            "eroded_to_empty",
            raw_floor_pixels=raw_count,
            eroded_floor_pixels=0,
        )

    rays_cam = ray_table.rays_cam[floor_sub].astype(np.float64, copy=False)
    norms = ray_table.ray_norms[floor_sub].astype(np.float64, copy=False)

    R = np.asarray(T_world_cam[:3, :3], dtype=np.float64)
    d_world = rays_cam @ R.T

    sin_min = math.sin(math.radians(max(0.5, float(min_grazing_angle_deg))))
    downward_cos = -d_world[:, 2] / norms
    down_mask = downward_cos >= sin_min
    rejected_horizon = int(len(down_mask) - np.count_nonzero(down_mask))
    if not np.any(down_mask):
        return FloorProjectionResult(
            valid=True,
            reason="no_downward_floor_rays",
            points_xyz=np.empty((0, 3), dtype=np.float32),
            raw_floor_pixels=raw_count,
            eroded_floor_pixels=eroded_sub_count,
            projected_points=0,
            rejected_upward_or_horizon=rejected_horizon,
            rejected_range=0,
        )

    d_down = d_world[down_mask]
    norms_down = norms[down_mask]
    lam = -cam_height / d_down[:, 2]
    range_3d = lam * norms_down
    range_mask = (lam >= 0.05) & (range_3d >= float(min_range_m)) & (range_3d <= float(max_range_m))
    rejected_range = int(len(range_mask) - np.count_nonzero(range_mask))

    if not np.any(range_mask):
        return FloorProjectionResult(
            valid=True,
            reason="floor_out_of_range",
            points_xyz=np.empty((0, 3), dtype=np.float32),
            raw_floor_pixels=raw_count,
            eroded_floor_pixels=eroded_sub_count,
            projected_points=0,
            rejected_upward_or_horizon=rejected_horizon,
            rejected_range=rejected_range,
        )

    lam_ok = lam[range_mask]
    d_ok = d_down[range_mask]
    xy = cam_pos[:2] + lam_ok[:, None] * d_ok[:, :2]
    z = np.full((len(xy), 1), float(ground_plane_z), dtype=np.float32)
    pts_xyz = np.hstack([xy.astype(np.float32), z])

    return FloorProjectionResult(
        valid=True,
        reason="ok",
        points_xyz=pts_xyz,
        raw_floor_pixels=raw_count,
        eroded_floor_pixels=eroded_sub_count,
        projected_points=int(len(pts_xyz)),
        rejected_upward_or_horizon=rejected_horizon,
        rejected_range=rejected_range,
    )


def project_camera_fov_on_ground(
    K: np.ndarray,
    D: Optional[np.ndarray],
    width: int,
    height: int,
    T_world_cam: np.ndarray,
    ground_plane_z: float = 0.0,
    min_camera_height_m: float = 0.08,
    min_grazing_angle_deg: float = 6.0,
    max_range_m: float = 3.5,
    samples_per_edge: int = 12,
    mask_is_undistorted: bool = False,
) -> np.ndarray:
    """Proyecta el perímetro del campo de visión sobre el plano del suelo (N, 2) acotado."""
    cam_pos = np.asarray(T_world_cam[:3, 3], dtype=np.float64)
    cam_height = float(cam_pos[2]) - float(ground_plane_z)
    if cam_height < float(min_camera_height_m):
        return np.empty((0, 2), dtype=np.float64)

    w_max = float(max(1, int(width) - 1))
    h_max = float(max(1, int(height) - 1))
    n = max(2, int(samples_per_edge))
    ts = np.linspace(0.0, 1.0, n, endpoint=False)

    top = np.stack([ts * w_max, np.zeros_like(ts)], axis=1)
    right = np.stack([np.full_like(ts, w_max), ts * h_max], axis=1)
    bottom = np.stack([(1.0 - ts) * w_max, np.full_like(ts, h_max)], axis=1)
    left = np.stack([np.zeros_like(ts), (1.0 - ts) * h_max], axis=1)
    border = np.vstack([top, right, bottom, left]).reshape(-1, 1, 2)

    K_arr = np.asarray(K, dtype=np.float64).reshape(3, 3)
    D_arr = (
        np.zeros(5, dtype=np.float64)
        if D is None or len(D) == 0
        else np.asarray(D, dtype=np.float64).reshape(-1)
    )
    if mask_is_undistorted:
        new_k, _ = cv2.getOptimalNewCameraMatrix(K_arr, D_arr, (int(width), int(height)), 0.0, (int(width), int(height)))
        und = cv2.undistortPoints(border, new_k, None).reshape(-1, 2)
    else:
        und = cv2.undistortPoints(border, K_arr, D_arr).reshape(-1, 2)

    rays_cam = np.hstack([und, np.ones((len(und), 1), dtype=np.float64)])
    d_world = rays_cam @ np.asarray(T_world_cam[:3, :3], dtype=np.float64).T
    sin_min = math.sin(math.radians(max(1.0, float(min_grazing_angle_deg))))
    horiz_cap = math.sqrt(max(0.05, float(max_range_m) ** 2 - cam_height ** 2))

    poly_pts = []
    for d in d_world:
        norm = float(np.linalg.norm(d))
        if norm <= 1e-9:
            continue
        xy_dir = d[:2]
        xy_norm = float(np.linalg.norm(xy_dir))
        if (-d[2] / norm) >= sin_min and -d[2] > 1e-6:
            lam = -cam_height / d[2]
            step_xy = lam * xy_dir
            dist_xy = float(np.linalg.norm(step_xy))
            if dist_xy > horiz_cap and dist_xy > 1e-9:
                step_xy = step_xy * (horiz_cap / dist_xy)
            poly_pts.append(cam_pos[:2] + step_xy)
        elif xy_norm > 1e-6:
            poly_pts.append(cam_pos[:2] + (xy_dir / xy_norm) * horiz_cap)

    if len(poly_pts) < 3:
        return np.empty((0, 2), dtype=np.float64)
    return np.asarray(poly_pts, dtype=np.float64)


def camera_forward_xy(T_world_cam: np.ndarray) -> Tuple[Tuple[float, float], float]:
    """Calcula la dirección horizontal (+Z cámara en mundo) y el ángulo yaw en grados."""
    R = np.asarray(T_world_cam[:3, :3], dtype=np.float64)
    fwd_xy = R[:2, 2].copy()
    norm = float(np.linalg.norm(fwd_xy))
    if norm < 0.15:
        fwd_xy = -R[:2, 1].copy()
        norm = float(np.linalg.norm(fwd_xy))
    if norm < 1e-6:
        return (0.0, 1.0), 90.0
    unit = fwd_xy / norm
    yaw_deg = math.degrees(math.atan2(float(unit[1]), float(unit[0])))
    return (float(unit[0]), float(unit[1])), yaw_deg

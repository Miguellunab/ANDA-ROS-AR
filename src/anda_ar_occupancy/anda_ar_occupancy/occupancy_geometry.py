"""Geometría monocular honesta para contactos con el suelo y visibilidad/oclusión."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Dict, Optional, Tuple

import cv2
import numpy as np

from anda_ar_floor.floor_geometry import (
    RayTable,
    erode_floor_mask,
    project_floor_pixels_to_ground,
)
from anda_ar_occupancy.observations import (
    CLASS_FLOOR,
    CLASS_OBSTACLE,
    CLASS_PERSON,
    CLASS_UNKNOWN,
    CLASS_WALL,
    OccupancyObservation,
)


@dataclass(frozen=True)
class GroundContactResult:
    """Puntos 3D de contacto con el plano del suelo extraídos por clase semántica."""

    valid: bool
    reason: str
    wall_contact_xyz: np.ndarray
    obstacle_contact_xyz: np.ndarray
    person_contact_xyz: np.ndarray
    rejected_horizon: int
    rejected_range: int


@dataclass(frozen=True)
class VisibilityResult:
    """Visibilidad reproyectada de celdas activas sobre la máscara semántica actual."""

    visible_floor_mask: np.ndarray
    occluded_class_grid: np.ndarray
    visible_unknown_mask: np.ndarray
    checked_cells: int
    in_fov_cells: int


def _camera_upright_ok(T_world_cam: np.ndarray) -> bool:
    """Verifica que el eje vertical de la cámara no esté volcado ni lateral."""
    R = np.asarray(T_world_cam[:3, :3], dtype=np.float64)
    # En marco óptico ROS (+X der, +Y abajo, +Z adelante), -R[2, 1] es cos(image_down, -Z_world).
    return float(-R[2, 1]) >= 0.25 and abs(float(R[2, 0])) <= 0.65


def _prefix_sum_rows(cond: np.ndarray) -> np.ndarray:
    """Suma acumulada vertical con fila inicial de ceros para ventanas O(1)."""
    hs, ws = cond.shape
    out = np.zeros((hs + 1, ws), dtype=np.int32)
    np.cumsum(cond.astype(np.int32), axis=0, out=out[1:])
    return out


def _extract_class_ground_contacts(
    m_sub: np.ndarray,
    cs_floor: np.ndarray,
    cs_unk: np.ndarray,
    target_class: int,
    ray_table: RayTable,
    cam_pos: np.ndarray,
    R_world_cam: np.ndarray,
    cam_height: float,
    ground_plane_z: float,
    sin_min: float,
    min_range_m: float,
    contact_max_range_m: float,
    obj_support_rows: int,
    floor_support_rows: int,
    gap_rows: int,
    border_rows: int,
) -> Tuple[np.ndarray, int, int]:
    """Extrae puntos 3D donde el borde inferior de `target_class` toca suelo."""
    hs, ws = m_sub.shape
    empty = np.empty((0, 3), dtype=np.float32)
    if hs < obj_support_rows + floor_support_rows + 1 or ws <= 2 * border_rows:
        return empty, 0, 0

    is_cls = m_sub == int(target_class)
    if not np.any(is_cls):
        return empty, 0, 0

    cs_cls = _prefix_sum_rows(is_cls)
    bottom_edge = np.zeros((hs, ws), dtype=bool)
    r_start = obj_support_rows - 1
    r_end = hs - 1  # Se requiere fila r+1 dentro de imagen.
    if r_end <= r_start:
        return empty, 0, 0

    has_obj = (
        cs_cls[r_start + 1 : r_end + 1] - cs_cls[r_start + 1 - obj_support_rows : r_end + 1 - obj_support_rows]
    ) == obj_support_rows
    not_same_below = m_sub[r_start + 1 : r_end + 1] != int(target_class)
    bottom_edge[r_start:r_end] = has_obj & not_same_below

    if not np.any(bottom_edge):
        return empty, 0, 0

    matched = np.zeros((hs, ws), dtype=bool)
    contact_rows_list = []
    contact_cols_list = []

    for k in range(1, gap_rows + 2):
        valid_h = hs - k - floor_support_rows + 1
        if valid_h <= r_start:
            break
        unk_ok = (cs_unk[k : valid_h + k] - cs_unk[1 : valid_h + 1]) == (k - 1)
        floor_ok = (
            cs_floor[k + floor_support_rows : valid_h + k + floor_support_rows]
            - cs_floor[k : valid_h + k]
        ) == floor_support_rows
        hit = bottom_edge[:valid_h] & (~matched[:valid_h]) & unk_ok & floor_ok
        if np.any(hit):
            matched[:valid_h] |= hit
            rs, cs_idx = np.where(hit)
            r_contact = np.minimum(hs - 1, rs + (k // 2))
            contact_rows_list.append(r_contact)
            contact_cols_list.append(cs_idx)

    if not contact_rows_list:
        return empty, 0, 0

    rc = np.concatenate(contact_rows_list)
    cc = np.concatenate(contact_cols_list)

    # Descartar bordes inferiores y laterales donde el objeto queda cortado por el encuadre.
    in_inner = (
        (rc >= 0)
        & (rc < hs - border_rows)
        & (cc >= border_rows)
        & (cc < ws - border_rows)
    )
    if not np.any(in_inner):
        return empty, 0, 0
    rc = rc[in_inner]
    cc = cc[in_inner]

    rays_cam = ray_table.rays_cam[rc, cc].astype(np.float64, copy=False)
    norms = ray_table.ray_norms[rc, cc].astype(np.float64, copy=False)
    d_world = rays_cam @ R_world_cam.T

    downward_cos = -d_world[:, 2] / norms
    down_mask = downward_cos >= sin_min
    rejected_horizon = int(len(down_mask) - np.count_nonzero(down_mask))
    if not np.any(down_mask):
        return empty, rejected_horizon, 0

    d_down = d_world[down_mask]
    norms_down = norms[down_mask]
    lam = -cam_height / d_down[:, 2]
    range_3d = lam * norms_down
    range_mask = (lam >= 0.05) & (range_3d >= float(min_range_m)) & (range_3d <= float(contact_max_range_m))
    rejected_range = int(len(range_mask) - np.count_nonzero(range_mask))
    if not np.any(range_mask):
        return empty, rejected_horizon, rejected_range

    lam_ok = lam[range_mask]
    d_ok = d_down[range_mask]
    xy = cam_pos[:2] + lam_ok[:, None] * d_ok[:, :2]
    z = np.full((len(xy), 1), float(ground_plane_z), dtype=np.float32)
    return np.hstack([xy.astype(np.float32), z]), rejected_horizon, rejected_range


def extract_ground_contacts(
    mask: np.ndarray,
    ray_table: RayTable,
    T_world_cam: np.ndarray,
    ground_plane_z: float = 0.0,
    floor_class_id: int = CLASS_FLOOR,
    wall_class_id: int = CLASS_WALL,
    obstacle_class_id: int = CLASS_OBSTACLE,
    person_class_id: int = CLASS_PERSON,
    unknown_class_id: int = CLASS_UNKNOWN,
    min_camera_height_m: float = 0.08,
    contact_min_grazing_angle_deg: float = 8.0,
    min_range_m: float = 0.15,
    contact_max_range_m: float = 3.0,
    contact_unknown_gap_px: int = 10,
    min_contact_object_px: int = 6,
    min_contact_floor_px: int = 4,
    contact_border_margin_px: int = 6,
) -> GroundContactResult:
    """Extrae únicamente puntos de contacto en suelo (nunca cuerpos elevados)."""
    empty = np.empty((0, 3), dtype=np.float32)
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
        return GroundContactResult(False, "camera_below_ground", empty, empty, empty, 0, 0)

    if not _camera_upright_ok(T_world_cam):
        return GroundContactResult(True, "camera_roll_too_large", empty, empty, empty, 0, 0)

    stride = ray_table.stride
    m_sub = mask[::stride, ::stride]
    gap_rows = max(1, int(round(float(contact_unknown_gap_px) / stride)))
    obj_support_rows = max(1, int(round(float(min_contact_object_px) / stride)))
    floor_support_rows = max(1, int(round(float(min_contact_floor_px) / stride)))
    border_rows = max(1, int(round(float(contact_border_margin_px) / stride)))

    is_floor = m_sub == int(floor_class_id)
    if not np.any(is_floor):
        return GroundContactResult(True, "no_floor_for_contacts", empty, empty, empty, 0, 0)

    cs_floor = _prefix_sum_rows(is_floor)
    cs_unk = _prefix_sum_rows(m_sub == int(unknown_class_id))
    R_world_cam = np.asarray(T_world_cam[:3, :3], dtype=np.float64)
    sin_min = math.sin(math.radians(max(0.5, float(contact_min_grazing_angle_deg))))

    wall_pts, rh_w, rr_w = _extract_class_ground_contacts(
        m_sub, cs_floor, cs_unk, wall_class_id, ray_table, cam_pos, R_world_cam, cam_height,
        ground_plane_z, sin_min, min_range_m, contact_max_range_m,
        obj_support_rows, floor_support_rows, gap_rows, border_rows,
    )
    obs_pts, rh_o, rr_o = _extract_class_ground_contacts(
        m_sub, cs_floor, cs_unk, obstacle_class_id, ray_table, cam_pos, R_world_cam, cam_height,
        ground_plane_z, sin_min, min_range_m, contact_max_range_m,
        obj_support_rows, floor_support_rows, gap_rows, border_rows,
    )
    per_pts, rh_p, rr_p = _extract_class_ground_contacts(
        m_sub, cs_floor, cs_unk, person_class_id, ray_table, cam_pos, R_world_cam, cam_height,
        ground_plane_z, sin_min, min_range_m, contact_max_range_m,
        obj_support_rows, floor_support_rows, gap_rows, border_rows,
    )

    return GroundContactResult(
        valid=True,
        reason="ok",
        wall_contact_xyz=wall_pts,
        obstacle_contact_xyz=obs_pts,
        person_contact_xyz=per_pts,
        rejected_horizon=rh_w + rh_o + rh_p,
        rejected_range=rr_w + rr_o + rr_p,
    )


def evaluate_cell_visibility(
    cell_centers_xy: np.ndarray,
    active_mask: np.ndarray,
    mask: np.ndarray,
    eroded_floor: np.ndarray,
    ray_table: RayTable,
    K: np.ndarray,
    D: Optional[np.ndarray],
    T_world_cam: np.ndarray,
    ground_plane_z: float = 0.0,
    wall_class_id: int = CLASS_WALL,
    obstacle_class_id: int = CLASS_OBSTACLE,
    person_class_id: int = CLASS_PERSON,
    unknown_class_id: int = CLASS_UNKNOWN,
    min_camera_height_m: float = 0.08,
    min_grazing_angle_deg: float = 6.0,
    min_range_m: float = 0.15,
    max_range_m: float = 3.5,
    border_margin_px: int = 4,
    mask_is_undistorted: bool = False,
) -> VisibilityResult:
    """Reproyecta celdas activas del mapa sobre la máscara actual para detectar oclusión o despeje."""
    rows, cols = active_mask.shape
    vis_floor = np.zeros((rows, cols), dtype=bool)
    occ_cls = np.zeros((rows, cols), dtype=np.uint8)
    vis_unk = np.zeros((rows, cols), dtype=bool)

    cam_pos = np.asarray(T_world_cam[:3, 3], dtype=np.float64)
    cam_height = float(cam_pos[2]) - float(ground_plane_z)
    if cam_height < float(min_camera_height_m) or not np.any(active_mask):
        return VisibilityResult(vis_floor, occ_cls, vis_unk, 0, 0)

    rc_y, rc_x = np.where(active_mask)
    checked = int(len(rc_y))

    pts_world = np.empty((checked, 3), dtype=np.float64)
    pts_world[:, 0] = cell_centers_xy[rc_y, rc_x, 0]
    pts_world[:, 1] = cell_centers_xy[rc_y, rc_x, 1]
    pts_world[:, 2] = float(ground_plane_z)

    T_cam_world = np.linalg.inv(np.asarray(T_world_cam, dtype=np.float64))
    pts_cam = (pts_world @ T_cam_world[:3, :3].T) + T_cam_world[:3, 3]

    zc = pts_cam[:, 2]
    r3d = np.linalg.norm(pts_cam, axis=1)
    safe_zc = np.where(zc > 1e-6, zc, 1.0)
    safe_r3d = np.where(r3d > 1e-6, r3d, 1.0)

    sin_min = math.sin(math.radians(max(0.5, float(min_grazing_angle_deg))))
    xn = pts_cam[:, 0] / safe_zc
    yn = pts_cam[:, 1] / safe_zc

    # Acotar al frustum normalizado real para evitar plegamiento radial en distorsión alta (k2 < 0).
    xn_min = float(np.min(ray_table.rays_cam[:, :, 0]))
    xn_max = float(np.max(ray_table.rays_cam[:, :, 0]))
    yn_min = float(np.min(ray_table.rays_cam[:, :, 1]))
    yn_max = float(np.max(ray_table.rays_cam[:, :, 1]))

    valid = (
        (zc >= float(min_range_m))
        & (r3d <= float(max_range_m))
        & (r3d > 1e-6)
        & ((cam_height / safe_r3d) >= sin_min)
        & (xn >= xn_min)
        & (xn <= xn_max)
        & (yn >= yn_min)
        & (yn <= yn_max)
    )
    if not np.any(valid):
        return VisibilityResult(vis_floor, occ_cls, vis_unk, checked, 0)

    pts_ok = pts_cam[valid].reshape(-1, 1, 3)
    ry_ok = rc_y[valid]
    rx_ok = rc_x[valid]

    h_img, w_img = mask.shape[:2]
    K_arr = np.asarray(K, dtype=np.float64).reshape(3, 3)
    D_arr = (
        np.zeros(5, dtype=np.float64)
        if D is None or len(D) == 0
        else np.asarray(D, dtype=np.float64).reshape(-1)
    )
    if mask_is_undistorted:
        proj_K, _ = cv2.getOptimalNewCameraMatrix(K_arr, D_arr, (w_img, h_img), 0.0, (w_img, h_img))
        proj_D = None
    else:
        proj_K = K_arr
        proj_D = D_arr

    zeros = np.zeros((3, 1), dtype=np.float64)
    uv_f, _ = cv2.projectPoints(pts_ok, zeros, zeros, proj_K, proj_D)
    uv = np.round(uv_f.reshape(-1, 2)).astype(np.int64)

    margin = max(0, int(border_margin_px))
    in_img = (
        (uv[:, 0] >= margin)
        & (uv[:, 0] < w_img - margin)
        & (uv[:, 1] >= margin)
        & (uv[:, 1] < h_img - margin)
    )
    if not np.any(in_img):
        return VisibilityResult(vis_floor, occ_cls, vis_unk, checked, 0)

    u = uv[in_img, 0]
    v = uv[in_img, 1]
    ry = ry_ok[in_img]
    rx = rx_ok[in_img]

    cls_vals = mask[v, u]
    er_floor_vals = eroded_floor[v, u]

    is_occ = (
        (cls_vals == int(wall_class_id))
        | (cls_vals == int(obstacle_class_id))
        | (cls_vals == int(person_class_id))
    )
    if np.any(is_occ):
        occ_cls[ry[is_occ], rx[is_occ]] = cls_vals[is_occ]

    is_unk = cls_vals == int(unknown_class_id)
    if np.any(is_unk):
        vis_unk[ry[is_unk], rx[is_unk]] = True

    if np.any(er_floor_vals):
        vis_floor[ry[er_floor_vals], rx[er_floor_vals]] = True

    return VisibilityResult(
        visible_floor_mask=vis_floor,
        occluded_class_grid=occ_cls,
        visible_unknown_mask=vis_unk,
        checked_cells=checked,
        in_fov_cells=int(len(u)),
    )


def extract_monocular_observation(
    stamp_ns: int,
    arrival_mono: float,
    mask: np.ndarray,
    ray_table: RayTable,
    K: np.ndarray,
    D: Optional[np.ndarray],
    T_world_cam: np.ndarray,
    cell_centers_xy: np.ndarray,
    active_mask: np.ndarray,
    ground_plane_z: float = 0.0,
    floor_class_id: int = CLASS_FLOOR,
    wall_class_id: int = CLASS_WALL,
    obstacle_class_id: int = CLASS_OBSTACLE,
    person_class_id: int = CLASS_PERSON,
    unknown_class_id: int = CLASS_UNKNOWN,
    erode_px: int = 4,
    min_camera_height_m: float = 0.08,
    min_grazing_angle_deg: float = 6.0,
    contact_min_grazing_angle_deg: float = 8.0,
    min_range_m: float = 0.15,
    max_range_m: float = 3.5,
    contact_max_range_m: float = 3.0,
    contact_unknown_gap_px: int = 10,
    min_contact_object_px: int = 6,
    min_contact_floor_px: int = 4,
    contact_border_margin_px: int = 6,
    visibility_border_margin_px: int = 4,
    mask_is_undistorted: bool = False,
) -> Tuple[bool, str, Optional[OccupancyObservation], Dict[str, int]]:
    """Orquesta proyección de suelo, contactos en suelo y visibilidad/oclusión de celdas."""
    floor_res = project_floor_pixels_to_ground(
        mask=mask,
        ray_table=ray_table,
        T_world_cam=T_world_cam,
        ground_plane_z=ground_plane_z,
        floor_class_id=floor_class_id,
        erode_px=erode_px,
        min_camera_height_m=min_camera_height_m,
        min_grazing_angle_deg=min_grazing_angle_deg,
        min_range_m=min_range_m,
        max_range_m=max_range_m,
    )
    if not floor_res.valid:
        return False, floor_res.reason, None, {}

    contacts = extract_ground_contacts(
        mask=mask,
        ray_table=ray_table,
        T_world_cam=T_world_cam,
        ground_plane_z=ground_plane_z,
        floor_class_id=floor_class_id,
        wall_class_id=wall_class_id,
        obstacle_class_id=obstacle_class_id,
        person_class_id=person_class_id,
        unknown_class_id=unknown_class_id,
        min_camera_height_m=min_camera_height_m,
        contact_min_grazing_angle_deg=contact_min_grazing_angle_deg,
        min_range_m=min_range_m,
        contact_max_range_m=contact_max_range_m,
        contact_unknown_gap_px=contact_unknown_gap_px,
        min_contact_object_px=min_contact_object_px,
        min_contact_floor_px=min_contact_floor_px,
        contact_border_margin_px=contact_border_margin_px,
    )

    eroded_floor, _ = erode_floor_mask(mask, floor_class_id=floor_class_id, erode_px=erode_px)
    vis = evaluate_cell_visibility(
        cell_centers_xy=cell_centers_xy,
        active_mask=active_mask,
        mask=mask,
        eroded_floor=eroded_floor,
        ray_table=ray_table,
        K=K,
        D=D,
        T_world_cam=T_world_cam,
        ground_plane_z=ground_plane_z,
        wall_class_id=wall_class_id,
        obstacle_class_id=obstacle_class_id,
        person_class_id=person_class_id,
        unknown_class_id=unknown_class_id,
        min_camera_height_m=min_camera_height_m,
        min_grazing_angle_deg=min_grazing_angle_deg,
        min_range_m=min_range_m,
        max_range_m=max_range_m,
        border_margin_px=visibility_border_margin_px,
        mask_is_undistorted=mask_is_undistorted,
    )

    obs = OccupancyObservation(
        stamp_ns=int(stamp_ns),
        arrival_mono=float(arrival_mono),
        source="monocular_semantic",
        floor_points_xyz=floor_res.points_xyz,
        wall_contact_xyz=contacts.wall_contact_xyz,
        obstacle_contact_xyz=contacts.obstacle_contact_xyz,
        person_contact_xyz=contacts.person_contact_xyz,
        visible_floor_mask=vis.visible_floor_mask,
        occluded_class_grid=vis.occluded_class_grid,
        visible_unknown_mask=vis.visible_unknown_mask,
    )

    stats = {
        "floor_pts": floor_res.projected_points,
        "wall_contacts": int(len(contacts.wall_contact_xyz)),
        "obstacle_contacts": int(len(contacts.obstacle_contact_xyz)),
        "person_contacts": int(len(contacts.person_contact_xyz)),
        "occluded_cells": int(np.count_nonzero(vis.occluded_class_grid > 0)),
        "unknown_cells": int(np.count_nonzero(vis.visible_unknown_mask)),
        "in_fov_checked": vis.in_fov_cells,
        "rejected_horizon": floor_res.rejected_upward_or_horizon + contacts.rejected_horizon,
        "rejected_range": floor_res.rejected_range + contacts.rejected_range,
    }
    reason = "ok" if (floor_res.reason == "ok" or contacts.wall_contact_xyz.size or contacts.obstacle_contact_xyz.size or contacts.person_contact_xyz.size or stats["occluded_cells"] > 0) else floor_res.reason
    return True, reason, obs, stats

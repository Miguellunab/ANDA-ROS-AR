"""Memoria espacial 2D del suelo en coordenadas métricas del plano Z=0."""

from __future__ import annotations

import math
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

from anda_ar_perception.taxonomy import (
    CLASS_FLOOR,
    CLASS_OBSTACLE,
    CLASS_PERSON,
    CLASS_UNKNOWN,
    CLASS_WALL,
)
from anda_ar_lines.proyeccion_ar import compute_frustum_tangents
from anda_ar_v02.ground_geometry import _has_distortion, estimate_camera_ground_pose

CELL_UNKNOWN = 0
CELL_SAFE_FLOOR = 1
CELL_BLOCKED = 2
_ZEROS_3X1 = np.zeros((3, 1), dtype=np.float64)


class FloorMemoryGrid:
    """Rejilla métrica móvil que conserva suelo libre, obstáculos y zonas desconocidas."""

    def __init__(
        self,
        resolution_m: float = 0.05,
        size_cells: int = 200,
        origin_x: float = -5.0,
        origin_y: float = -2.5,
    ) -> None:
        self.resolution_m = float(resolution_m)
        self.size_cells = int(size_cells)
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)

        shape = (self.size_cells, self.size_cells)
        self.floor_score = np.zeros(shape, dtype=np.float32)
        self.blocked_score = np.zeros(shape, dtype=np.float32)
        self.last_class = np.full(shape, CLASS_UNKNOWN, dtype=np.uint8)
        self.last_seen_s = np.zeros(shape, dtype=np.float64)
        self.floor_confirmed_s = np.zeros(shape, dtype=np.float64)
        self.wall_hits = np.zeros(shape, dtype=np.uint8)
        self._summary_cache: Optional[Dict[str, float]] = None
        self._summary_dirty: bool = True
        self._update_grid_coords()

    def _update_grid_coords(self) -> None:
        xs = self.origin_x + (np.arange(self.size_cells, dtype=np.float64) + 0.5) * self.resolution_m
        ys = self.origin_y + (np.arange(self.size_cells, dtype=np.float64) + 0.5) * self.resolution_m
        self._xs = xs
        self._ys = ys
        gx, gy = np.meshgrid(xs, ys)
        self._grid_xy = np.stack([gx, gy], axis=2)
        self._grid_snapshot = (self.origin_x, self.origin_y, self._grid_xy)

    def reset(self, origin_x: Optional[float] = None, origin_y: Optional[float] = None) -> None:
        span = self.size_cells * self.resolution_m
        self.origin_x = float(origin_x) if origin_x is not None else (-0.5 * span)
        self.origin_y = float(origin_y) if origin_y is not None else (-0.25 * span)
        self.floor_score.fill(0.0)
        self.blocked_score.fill(0.0)
        self.last_class.fill(CLASS_UNKNOWN)
        self.last_seen_s.fill(0.0)
        self.floor_confirmed_s.fill(0.0)
        self.wall_hits.fill(0)
        self._summary_dirty = True
        self._update_grid_coords()

    def maybe_recenter(self, cam_xy: np.ndarray, margin_m: float = 1.8) -> bool:
        """Desplaza la ventana de memoria sin perder celdas aprendidas si la cámara se acerca al borde."""
        span = self.size_cells * self.resolution_m
        cx, cy = float(cam_xy[0]), float(cam_xy[1])
        near_edge = (
            cx < self.origin_x + margin_m
            or cx > self.origin_x + span - margin_m
            or cy < self.origin_y + margin_m
            or cy > self.origin_y + span - margin_m
        )
        if not near_edge:
            return False

        target_ox = cx - 0.5 * span
        target_oy = cy - 0.5 * span
        dx_cells = int(round((target_ox - self.origin_x) / self.resolution_m))
        dy_cells = int(round((target_oy - self.origin_y) / self.resolution_m))
        if dx_cells == 0 and dy_cells == 0:
            return False

        self.origin_x += dx_cells * self.resolution_m
        self.origin_y += dy_cells * self.resolution_m

        n = self.size_cells
        new_floor = np.zeros((n, n), dtype=np.float32)
        new_blocked = np.zeros((n, n), dtype=np.float32)
        new_cls = np.full((n, n), CLASS_UNKNOWN, dtype=np.uint8)
        new_seen = np.zeros((n, n), dtype=np.float64)
        new_conf = np.zeros((n, n), dtype=np.float64)
        new_hits = np.zeros((n, n), dtype=np.uint8)

        src_x0 = max(0, dx_cells)
        src_x1 = min(n, n + dx_cells)
        dst_x0 = max(0, -dx_cells)
        dst_x1 = dst_x0 + (src_x1 - src_x0)

        src_y0 = max(0, dy_cells)
        src_y1 = min(n, n + dy_cells)
        dst_y0 = max(0, -dy_cells)
        dst_y1 = dst_y0 + (src_y1 - src_y0)

        if src_x1 > src_x0 and src_y1 > src_y0:
            new_floor[dst_y0:dst_y1, dst_x0:dst_x1] = self.floor_score[src_y0:src_y1, src_x0:src_x1]
            new_blocked[dst_y0:dst_y1, dst_x0:dst_x1] = self.blocked_score[src_y0:src_y1, src_x0:src_x1]
            new_cls[dst_y0:dst_y1, dst_x0:dst_x1] = self.last_class[src_y0:src_y1, src_x0:src_x1]
            new_seen[dst_y0:dst_y1, dst_x0:dst_x1] = self.last_seen_s[src_y0:src_y1, src_x0:src_x1]
            new_conf[dst_y0:dst_y1, dst_x0:dst_x1] = self.floor_confirmed_s[src_y0:src_y1, src_x0:src_x1]
            new_hits[dst_y0:dst_y1, dst_x0:dst_x1] = self.wall_hits[src_y0:src_y1, src_x0:src_x1]

        self.floor_score = new_floor
        self.blocked_score = new_blocked
        self.last_class = new_cls
        self.last_seen_s = new_seen
        self.floor_confirmed_s = new_conf
        self.wall_hits = new_hits
        self._summary_dirty = True
        self._update_grid_coords()
        return True

    def compute_mask_projection(
        self,
        mask: np.ndarray,
        H_g2n_seg: np.ndarray,
        K: np.ndarray,
        D: Optional[np.ndarray],
        floor_erode_px: int = 5,
        obstacle_dilate_px: int = 4,
        max_range_m: float = 4.8,
        min_grazing_deg: float = 5.0,
        safe_floor_img: Optional[np.ndarray] = None,
        blocked_img: Optional[np.ndarray] = None,
        frustum_bounds: Optional[Tuple[float, float, float, float]] = None,
    ) -> Optional[Tuple[float, float, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]]:
        """Calcula proyección rejilla->imagen fuera de lock; devuelve (origin_x, origin_y, rows, cols, is_blk, is_flr, cls_vals)."""
        h_img, w_img = mask.shape[:2]
        cam_xy, cam_h, _, _ = estimate_camera_ground_pose(H_g2n_seg)
        if cam_h < 0.12:
            return None

        if safe_floor_img is None:
            raw_floor = (mask == CLASS_FLOOR).astype(np.uint8)
            if floor_erode_px > 0:
                k_er = cv2.getStructuringElement(
                    cv2.MORPH_ELLIPSE, (2 * int(floor_erode_px) + 1, 2 * int(floor_erode_px) + 1)
                )
                safe_floor_img = cv2.erode(raw_floor, k_er, borderType=cv2.BORDER_CONSTANT, borderValue=0) > 0
            else:
                safe_floor_img = raw_floor > 0

        if blocked_img is None:
            raw_blocked = ((mask == CLASS_WALL) | (mask == CLASS_OBSTACLE) | (mask == CLASS_PERSON)).astype(np.uint8)
            if obstacle_dilate_px > 0:
                k_dil = cv2.getStructuringElement(
                    cv2.MORPH_ELLIPSE, (2 * int(obstacle_dilate_px) + 1, 2 * int(obstacle_dilate_px) + 1)
                )
                blocked_img = cv2.dilate(raw_blocked, k_dil, borderType=cv2.BORDER_CONSTANT, borderValue=0) > 0
            else:
                blocked_img = raw_blocked > 0

        ox, oy, grid_xy = self._grid_snapshot
        r_max = float(max_range_m)
        c0 = max(0, int(math.floor((cam_xy[0] - r_max - ox) / self.resolution_m)))
        c1 = min(self.size_cells, int(math.ceil((cam_xy[0] + r_max - ox) / self.resolution_m)) + 1)
        r0 = max(0, int(math.floor((cam_xy[1] - r_max - oy) / self.resolution_m)))
        r1 = min(self.size_cells, int(math.ceil((cam_xy[1] + r_max - oy) / self.resolution_m)) + 1)
        if c1 <= c0 or r1 <= r0:
            return None

        sub_xy = grid_xy[r0:r1, c0:c1].reshape(-1, 2)
        sub_w = c1 - c0
        dx = sub_xy[:, 0] - cam_xy[0]
        dy = sub_xy[:, 1] - cam_xy[1]
        range_3d = np.sqrt(dx * dx + dy * dy + cam_h * cam_h)
        sin_min = math.sin(math.radians(max(1.0, float(min_grazing_deg))))

        K_arr = np.asarray(K, dtype=np.float64).reshape(3, 3)
        eff_frustum = frustum_bounds
        if eff_frustum is None:
            eff_frustum = compute_frustum_tangents(K_arr, D, w_img, h_img)

        H_arr = np.asarray(H_g2n_seg, dtype=np.float64)
        pts_cam = sub_xy @ H_arr[:, :2].T + H_arr[:, 2]
        cand = (
            (pts_cam[:, 2] > 0.15)
            & (range_3d <= r_max)
            & ((cam_h / np.maximum(range_3d, 1e-6)) >= sin_min)
        )
        if eff_frustum is not None and np.any(cand):
            x_min, x_max, y_min, y_max = eff_frustum
            z_safe = np.where(pts_cam[:, 2] > 0.15, pts_cam[:, 2], 1.0)
            xn = pts_cam[:, 0] / z_safe
            yn = pts_cam[:, 1] / z_safe
            cand &= (xn >= x_min) & (xn <= x_max) & (yn >= y_min) & (yn <= y_max)

        cand_idx = np.flatnonzero(cand)
        if len(cand_idx) == 0:
            return None

        cand_cam = pts_cam[cand_idx]
        if _has_distortion(D):
            D_arr = np.asarray(D, dtype=np.float64).reshape(-1)
            uv, _ = cv2.projectPoints(cand_cam, _ZEROS_3X1, _ZEROS_3X1, K_arr, D_arr)
            uv = uv.reshape(-1, 2)
        else:
            fx, fy = float(K_arr[0, 0]), float(K_arr[1, 1])
            cx, cy = float(K_arr[0, 2]), float(K_arr[1, 2])
            inv_z = 1.0 / cand_cam[:, 2]
            uv = np.column_stack([fx * cand_cam[:, 0] * inv_z + cx, fy * cand_cam[:, 1] * inv_z + cy])

        in_img = (
            np.isfinite(uv[:, 0])
            & np.isfinite(uv[:, 1])
            & (uv[:, 0] >= 0.0)
            & (uv[:, 0] < float(w_img))
            & (uv[:, 1] >= 0.0)
            & (uv[:, 1] < float(h_img))
        )
        obs_local = cand_idx[in_img]
        if len(obs_local) == 0:
            return None

        us = np.clip(np.round(uv[in_img, 0]).astype(np.int32), 0, w_img - 1)
        vs = np.clip(np.round(uv[in_img, 1]).astype(np.int32), 0, h_img - 1)

        rows = r0 + (obs_local // sub_w)
        cols = c0 + (obs_local % sub_w)
        is_blk = blocked_img[vs, us]
        is_flr = safe_floor_img[vs, us] & (~is_blk)
        cls_vals = mask[vs, us]
        return ox, oy, rows, cols, is_blk, is_flr, cls_vals

    def apply_mask_projection(
        self,
        projection: Optional[Tuple[float, float, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]],
        now_s: float,
    ) -> int:
        """Aplica sobre la rejilla una proyección previamente calculada (reajustando si hubo recenter)."""
        if projection is None:
            return 0
        ox, oy, rows, cols, is_blk, is_flr, cls_vals = projection
        if ox != self.origin_x or oy != self.origin_y:
            dx = int(round((ox - self.origin_x) / self.resolution_m))
            dy = int(round((oy - self.origin_y) / self.resolution_m))
            rows = rows + dy
            cols = cols + dx
            valid = (rows >= 0) & (rows < self.size_cells) & (cols >= 0) & (cols < self.size_cells)
            if not np.any(valid):
                return 0
            rows = rows[valid]
            cols = cols[valid]
            is_blk = is_blk[valid]
            is_flr = is_flr[valid]
            cls_vals = cls_vals[valid]

        if np.any(is_blk):
            rb, cb = rows[is_blk], cols[is_blk]
            b_cls = cls_vals[is_blk]
            is_hard_obs = (b_cls == CLASS_OBSTACLE) | (b_cls == CLASS_PERSON)
            if np.any(is_hard_obs):
                rh, ch = rb[is_hard_obs], cb[is_hard_obs]
                self.blocked_score[rh, ch] = np.minimum(1.0, self.blocked_score[rh, ch] + 0.85)
                self.floor_score[rh, ch] *= 0.08
                self.wall_hits[rh, ch] = 0
                self.last_class[rh, ch] = b_cls[is_hard_obs]

            is_soft_wall = ~is_hard_obs
            if np.any(is_soft_wall):
                rs, cs = rb[is_soft_wall], cb[is_soft_wall]
                w_cls = b_cls[is_soft_wall]
                recently_confirmed = (
                    (self.floor_score[rs, cs] >= 0.65)
                    & (self.floor_confirmed_s[rs, cs] > 0.0)
                    & ((float(now_s) - self.floor_confirmed_s[rs, cs]) <= 4.0)
                )
                if np.any(recently_confirmed):
                    r_rec, c_rec = rs[recently_confirmed], cs[recently_confirmed]
                    hits = np.minimum(10, self.wall_hits[r_rec, c_rec].astype(np.int32) + 1).astype(np.uint8)
                    self.wall_hits[r_rec, c_rec] = hits
                    sustained_wall = hits >= 3
                    self.blocked_score[r_rec, c_rec] = np.minimum(
                        1.0, self.blocked_score[r_rec, c_rec] + np.where(sustained_wall, 0.50, 0.12)
                    )
                    self.floor_score[r_rec, c_rec] *= np.where(sustained_wall, 0.35, 0.88)
                if np.any(~recently_confirmed):
                    r_new, c_new = rs[~recently_confirmed], cs[~recently_confirmed]
                    self.blocked_score[r_new, c_new] = np.minimum(1.0, self.blocked_score[r_new, c_new] + 0.80)
                    self.floor_score[r_new, c_new] *= 0.15
                    self.wall_hits[r_new, c_new] = 0
                valid_w = w_cls == CLASS_WALL
                if np.any(valid_w):
                    self.last_class[rs[valid_w], cs[valid_w]] = CLASS_WALL
                if np.any(~valid_w):
                    self.last_class[rs[~valid_w], cs[~valid_w]] = CLASS_OBSTACLE

        if np.any(is_flr):
            rf, cf = rows[is_flr], cols[is_flr]
            was_wall = self.last_class[rf, cf] == CLASS_WALL
            self.floor_score[rf, cf] = np.minimum(1.0, self.floor_score[rf, cf] + 0.65)
            self.blocked_score[rf, cf] *= np.where(was_wall, 0.18, 0.35)
            self.wall_hits[rf, cf] = 0
            self.last_class[rf, cf] = CLASS_FLOOR
            self.floor_confirmed_s[rf, cf] = float(now_s)

        is_unk = (~is_blk) & (~is_flr)
        if np.any(is_unk):
            ru, cu = rows[is_unk], cols[is_unk]
            strong_recent = (
                (self.floor_score[ru, cu] >= 0.75)
                & (self.floor_confirmed_s[ru, cu] > 0.0)
                & ((float(now_s) - self.floor_confirmed_s[ru, cu]) <= 1.5)
            )
            self.floor_score[ru, cu] *= np.where(strong_recent, 0.78, 0.55)

        self.last_seen_s[rows, cols] = float(now_s)
        self._summary_dirty = True
        return int(len(rows))

    def update_from_semantic_mask(
        self,
        mask: np.ndarray,
        H_g2n_seg: np.ndarray,
        K: np.ndarray,
        D: Optional[np.ndarray],
        now_s: float,
        floor_erode_px: int = 5,
        obstacle_dilate_px: int = 4,
        max_range_m: float = 4.8,
        min_grazing_deg: float = 5.0,
        safe_floor_img: Optional[np.ndarray] = None,
        blocked_img: Optional[np.ndarray] = None,
        frustum_bounds: Optional[Tuple[float, float, float, float]] = None,
    ) -> int:
        """Actualiza la memoria espacial proyectando la rejilla activa sobre la máscara semántica."""
        proj = self.compute_mask_projection(
            mask=mask,
            H_g2n_seg=H_g2n_seg,
            K=K,
            D=D,
            floor_erode_px=floor_erode_px,
            obstacle_dilate_px=obstacle_dilate_px,
            max_range_m=max_range_m,
            min_grazing_deg=min_grazing_deg,
            safe_floor_img=safe_floor_img,
            blocked_img=blocked_img,
            frustum_bounds=frustum_bounds,
        )
        return self.apply_mask_projection(proj, now_s)

    def decay(self, now_s: float, cell_ttl_s: float = 8.0) -> None:
        """Atenúa progresivamente celdas no observadas durante más de `cell_ttl_s`."""
        seen = self.last_seen_s > 0.0
        stale = seen & ((float(now_s) - self.last_seen_s) > float(cell_ttl_s))
        if np.any(stale):
            self.floor_score[stale] *= 0.90
            self.blocked_score[stale] *= 0.90
            self._summary_dirty = True

    def state_grid(self) -> np.ndarray:
        """Devuelve matriz uint8 (size_cells, size_cells) con CELL_UNKNOWN/CELL_SAFE_FLOOR/CELL_BLOCKED."""
        out = np.full((self.size_cells, self.size_cells), CELL_UNKNOWN, dtype=np.uint8)
        blocked = self.blocked_score >= 0.35
        safe = (~blocked) & (self.floor_score >= 0.50)
        out[safe] = CELL_SAFE_FLOOR
        out[blocked] = CELL_BLOCKED
        return out

    def classify_cells_xy(self, pts_xy: np.ndarray) -> np.ndarray:
        """Clasifica un arreglo (N, 2) de coordenadas en suelo."""
        pts = np.asarray(pts_xy, dtype=np.float64).reshape(-1, 2)
        out = np.full(len(pts), CELL_UNKNOWN, dtype=np.uint8)
        if len(pts) == 0:
            return out

        cols = np.floor((pts[:, 0] - self.origin_x) / self.resolution_m).astype(np.int32)
        rows = np.floor((pts[:, 1] - self.origin_y) / self.resolution_m).astype(np.int32)
        inside = (cols >= 0) & (cols < self.size_cells) & (rows >= 0) & (rows < self.size_cells)
        if not np.any(inside):
            return out

        ri, ci = rows[inside], cols[inside]
        blk = self.blocked_score[ri, ci] >= 0.35
        flr = (~blk) & (self.floor_score[ri, ci] >= 0.50)
        res = np.full(len(ri), CELL_UNKNOWN, dtype=np.uint8)
        res[flr] = CELL_SAFE_FLOOR
        res[blk] = CELL_BLOCKED
        out[inside] = res
        return out

    def project_memory_masks(
        self,
        H_g2n: np.ndarray,
        K: np.ndarray,
        width: int,
        height: int,
        now_s: float,
        max_floor_age_s: float = 1.2,
        K_inv: Optional[np.ndarray] = None,
    ) -> Tuple[np.ndarray, np.ndarray]:
        """Proyecta máscaras de suelo recientemente confirmado y celdas bloqueadas a coordenadas de imagen."""
        _ = K_inv
        w, h = int(width), int(height)
        empty = np.zeros((h, w), dtype=np.uint8)
        if w <= 0 or h <= 0 or H_g2n is None or K is None:
            return empty, empty

        blocked_mask = self.blocked_score >= 0.35
        confirmed_floor = (
            (~blocked_mask)
            & (self.floor_score >= 0.55)
            & (self.floor_confirmed_s > 0.0)
            & ((float(now_s) - self.floor_confirmed_s) <= float(max_floor_age_s))
        )
        if not np.any(confirmed_floor) and not np.any(blocked_mask):
            return empty, empty

        res = self.resolution_m
        M_cell2g = np.array(
            [
                [res, 0.0, self.origin_x + 0.5 * res],
                [0.0, res, self.origin_y + 0.5 * res],
                [0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )
        H_mem2px = np.asarray(K, dtype=np.float64).reshape(3, 3) @ np.asarray(H_g2n, dtype=np.float64) @ M_cell2g
        if not np.all(np.isfinite(H_mem2px)) or abs(float(np.linalg.det(H_mem2px))) < 1e-12:
            return empty, empty

        if np.any(confirmed_floor) or np.any(blocked_mask):
            state_u8 = np.zeros((self.size_cells, self.size_cells), dtype=np.uint8)
            state_u8[confirmed_floor] = 1
            state_u8[blocked_mask] = 2
            proj_state = cv2.warpPerspective(
                state_u8, H_mem2px, (w, h), flags=cv2.INTER_NEAREST, borderMode=cv2.BORDER_CONSTANT, borderValue=0,
            )
            proj_floor = np.where(proj_state == 1, np.uint8(255), np.uint8(0))
            proj_blocked = np.where(proj_state == 2, np.uint8(255), np.uint8(0))
        else:
            proj_floor = empty
            proj_blocked = empty.copy()

        return proj_floor, proj_blocked

    def measure_lateral_corridor(
        self,
        center_xy: np.ndarray,
        tangent_xy: np.ndarray,
        normal_xy: np.ndarray,
        max_half_width_m: float,
        half_thick_m: float,
        safety_margin_m: float = 0.08,
        step_m: float = 0.03,
        longitudinal_margin_m: float = 0.04,
    ) -> Tuple[float, float]:
        """Mide el ancho libre seguro hacia izquierda (-tangent) y derecha (+tangent)."""
        c = np.asarray(center_xy, dtype=np.float64).reshape(2)
        t = np.asarray(tangent_xy, dtype=np.float64).reshape(2)
        n = np.asarray(normal_xy, dtype=np.float64).reshape(2)
        step = max(0.015, float(step_m))
        max_h = max(step, float(max_half_width_m))

        lat_half = float(half_thick_m) + max(0.0, float(longitudinal_margin_m))
        offsets_n = np.array([-lat_half, 0.0, lat_half], dtype=np.float64)
        ds = np.arange(0.0, max_h + 0.5 * step, step, dtype=np.float64)

        def _scan_side(sign: float) -> float:
            pts = (
                c[None, None, :]
                + (sign * ds[:, None, None]) * t[None, None, :]
                + offsets_n[None, :, None] * n[None, None, :]
            )
            states = self.classify_cells_xy(pts.reshape(-1, 2)).reshape(len(ds), len(offsets_n))
            row_ok = np.all(states == CELL_SAFE_FLOOR, axis=1)
            bad = np.flatnonzero(~row_ok)
            if len(bad) == 0:
                raw_dist = float(ds[-1])
            elif int(bad[0]) == 0:
                return 0.0
            else:
                raw_dist = float(ds[int(bad[0]) - 1])
            return max(0.0, raw_dist - float(safety_margin_m))

        return _scan_side(-1.0), _scan_side(+1.0)

    def scan_lateral_band(
        self,
        base_xy: np.ndarray,
        tangent_xy: np.ndarray,
        normal_xy: np.ndarray,
        search_half_m: float,
        half_thick_m: float,
        lateral_margin_m: float = 0.10,
        unknown_margin_m: float = 0.06,
        longitudinal_margin_m: float = 0.05,
        step_m: float = 0.04,
    ) -> List[Tuple[float, float]]:
        """Escanea la banda [-search_half_m, +search_half_m] y devuelve intervalos libres (s_left, s_right)."""
        b = np.asarray(base_xy, dtype=np.float64).reshape(2)
        t = np.asarray(tangent_xy, dtype=np.float64).reshape(2)
        n = np.asarray(normal_xy, dtype=np.float64).reshape(2)
        step = max(0.02, float(step_m))
        half_span = max(step, float(search_half_m))

        ss = np.arange(-half_span, half_span + 0.5 * step, step, dtype=np.float64)
        lat_half = float(half_thick_m) + max(0.0, float(longitudinal_margin_m))
        offsets_n = np.array([-lat_half, 0.0, lat_half], dtype=np.float64)

        pts = (
            b[None, None, :]
            + ss[:, None, None] * t[None, None, :]
            + offsets_n[None, :, None] * n[None, None, :]
        )
        states = self.classify_cells_xy(pts.reshape(-1, 2)).reshape(len(ss), len(offsets_n))
        blk_row = np.any(states == CELL_BLOCKED, axis=1)
        safe_row = (states[:, 1] == CELL_SAFE_FLOOR) & (~blk_row)

        segments: List[Tuple[float, float]] = []
        n_samples = len(ss)
        idx = 0
        while idx < n_samples:
            if not safe_row[idx]:
                idx += 1
                continue
            end = idx
            while end + 1 < n_samples and safe_row[end + 1]:
                end += 1

            if idx == 0:
                margin_l = float(unknown_margin_m)
            elif blk_row[idx - 1]:
                margin_l = float(lateral_margin_m)
            else:
                margin_l = float(unknown_margin_m)

            if end == n_samples - 1:
                margin_r = float(unknown_margin_m)
            elif blk_row[end + 1]:
                margin_r = float(lateral_margin_m)
            else:
                margin_r = float(unknown_margin_m)

            s_left = float(ss[idx]) - 0.5 * step + margin_l
            s_right = float(ss[end]) + 0.5 * step - margin_r
            if s_right > s_left:
                segments.append((s_left, s_right))
            idx = end + 1

        return segments

    def scan_corridor_grid(
        self,
        origin_xy: np.ndarray,
        heading_xy: np.ndarray,
        tangent_xy: np.ndarray,
        s_values: np.ndarray,
        u_values: np.ndarray,
    ) -> np.ndarray:
        """Consulta vectorizada de estados de celda (len(s_values), len(u_values)) en el marco del trayecto."""
        o = np.asarray(origin_xy, dtype=np.float64).reshape(2)
        h = np.asarray(heading_xy, dtype=np.float64).reshape(2)
        t = np.asarray(tangent_xy, dtype=np.float64).reshape(2)
        ss = np.asarray(s_values, dtype=np.float64).reshape(-1)
        uu = np.asarray(u_values, dtype=np.float64).reshape(-1)
        pts = (
            o[None, None, :]
            + ss[:, None, None] * h[None, None, :]
            + uu[None, :, None] * t[None, None, :]
        )
        return self.classify_cells_xy(pts.reshape(-1, 2)).reshape(len(ss), len(uu))

    def summary(self) -> Dict[str, float]:
        if not self._summary_dirty and self._summary_cache is not None:
            return dict(self._summary_cache)
        grid = self.state_grid()
        free_cells = int(np.count_nonzero(grid == CELL_SAFE_FLOOR))
        blocked_cells = int(np.count_nonzero(grid == CELL_BLOCKED))
        unknown_cells = int(grid.size - free_cells - blocked_cells)
        cell_area = self.resolution_m * self.resolution_m
        self._summary_cache = {
            "free_cells": free_cells,
            "blocked_cells": blocked_cells,
            "unknown_cells": unknown_cells,
            "free_area_m2": round(free_cells * cell_area, 3),
        }
        self._summary_dirty = False
        return dict(self._summary_cache)

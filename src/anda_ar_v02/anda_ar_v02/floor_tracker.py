"""Seguimiento visual natural sobre el plano del suelo mediante flujo óptico, homografía directa y keyframes ORB."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from typing import Deque, List, Optional, Tuple

import cv2
import numpy as np

from anda_ar_perception.taxonomy import (
    CLASS_FLOOR,
    CLASS_OBSTACLE,
    CLASS_PERSON,
    CLASS_UNKNOWN,
    CLASS_WALL,
)
from anda_ar_v02.ground_geometry import (
    InitialCalibration,
    build_initial_homography,
    estimate_camera_ground_pose,
    estimate_initial_pitch_deg,
    extract_camera_angles_deg,
    invert_homography,
    map_norm_to_ground,
    normalize_homography_g2n,
    project_ground_points_to_px,
    project_homography_to_se3,
    refine_planar_pose_se3,
    regularize_homography_height,
    regularize_homography_roll,
    sample_mask_via_homography,
    undistort_points_norm,
)


@dataclass
class Keyframe:
    """Instantánea visual de suelo para relocalización tras pérdida de seguimiento."""

    kf_id: int
    stamp_s: float
    H_g2n: np.ndarray
    H_n2g: np.ndarray
    ground_xy: np.ndarray
    descriptors: np.ndarray
    cam_xy: np.ndarray
    yaw_deg: float


@dataclass
class TrackingSnapshot:
    """Estado de seguimiento visual en un fotograma."""

    state: str  # "INIT" | "TRACKING" | "RELOCALIZED" | "LOST"
    reason: str
    valid: bool
    H_g2n: Optional[np.ndarray]
    H_n2g: Optional[np.ndarray]
    cam_xy: Optional[np.ndarray]
    cam_height_m: Optional[float]
    fwd_xy: Optional[np.ndarray]
    yaw_deg: Optional[float]
    num_tracked: int
    num_inliers: int
    inlier_ratio: float
    reproj_err_px: float
    median_flow_px: float
    keyframe_count: int
    confidence: float
    tracked_px: np.ndarray
    prev_px: np.ndarray
    inlier_mask: np.ndarray
    reset_world: bool = False


def _angle_diff_deg(a: float, b: float) -> float:
    return (a - b + 180.0) % 360.0 - 180.0


class FloorTracker:
    """Rastrea la homografía suelo->cámara a frecuencia completa de cámara sin ArUco."""

    def __init__(
        self,
        calibration: Optional[InitialCalibration] = None,
        max_features: int = 120,
        min_init_features: int = 12,
        min_inliers: int = 12,
        min_inlier_ratio: float = 0.35,
        replenish_threshold: int = 65,
        floor_erode_px: int = 3,
        min_floor_ratio: float = 0.045,
        reinit_timeout_s: float = 0.15,
        max_keyframes: int = 12,
        track_scale: float = 0.5,
        auto_pitch_estimation: bool = False,
    ) -> None:
        self.calibration = calibration or InitialCalibration()
        self.max_features = int(max_features)
        self.min_init_features = int(min_init_features)
        self.min_inliers = int(min_inliers)
        self.min_inlier_ratio = float(min_inlier_ratio)
        self.replenish_threshold = int(replenish_threshold)
        self.floor_erode_px = int(floor_erode_px)
        self.min_floor_ratio = float(min_floor_ratio)
        self.reinit_timeout_s = float(reinit_timeout_s)
        self.track_scale = float(np.clip(track_scale, 0.25, 1.0))
        self.auto_pitch_estimation = bool(auto_pitch_estimation)

        self._clahe = cv2.createCLAHE(clipLimit=2.5, tileGridSize=(8, 8))
        self._orb = cv2.ORB_create(nfeatures=280, fastThreshold=8)
        self._matcher = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=False)
        self._lk_params = dict(
            winSize=(21, 21),
            maxLevel=3,
            criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 20, 0.02),
        )

        self._state: str = "INIT"
        self._prev_gray: Optional[np.ndarray] = None
        self._prev_scale: float = 1.0
        self._active_px: np.ndarray = np.empty((0, 2), dtype=np.float32)
        self._active_ground_xy: np.ndarray = np.empty((0, 2), dtype=np.float64)
        self._H_g2n: Optional[np.ndarray] = None
        self._H_n2g: Optional[np.ndarray] = None
        self._keyframes: Deque[Keyframe] = deque(maxlen=max(2, int(max_keyframes)))
        self._next_kf_id = 0
        self._last_kf_stamp_s = 0.0
        self._lost_since_s: Optional[float] = None
        self._lost_frame_counter: int = 0
        self._consecutive_floor_masks = 0
        self._last_init_mask_id: Optional[int] = None
        self._last_median_flow_px: float = 0.0

    def set_calibration(self, calibration: InitialCalibration) -> None:
        self.calibration = calibration

    def reset(self) -> None:
        self._state = "INIT"
        self._prev_gray = None
        self._prev_scale = 1.0
        self._active_px = np.empty((0, 2), dtype=np.float32)
        self._active_ground_xy = np.empty((0, 2), dtype=np.float64)
        self._H_g2n = None
        self._H_n2g = None
        self._keyframes.clear()
        self._next_kf_id = 0
        self._last_kf_stamp_s = 0.0
        self._lost_since_s = None
        self._lost_frame_counter = 0
        self._consecutive_floor_masks = 0
        self._last_init_mask_id = None
        self._last_median_flow_px = 0.0

    def _preprocess(self, gray: np.ndarray) -> Tuple[np.ndarray, float]:
        if gray.ndim == 3:
            gray = cv2.cvtColor(gray, cv2.COLOR_BGR2GRAY)
        h, w = gray.shape[:2]
        min_dim = min(w, h)
        eff_scale = self.track_scale if (w >= 400 and h >= 300 and self.track_scale < 0.99) or (h > w and min_dim >= 320 and self.track_scale < 0.99) else 1.0
        min_target = 260.0 if min_dim >= 320 else 180.0
        if eff_scale < 0.99 and min_dim * eff_scale < min_target:
            eff_scale = min(1.0, min_target / float(max(1, min_dim)))
        if eff_scale < 0.99:
            tw = max(160, int(round(w * eff_scale)))
            th = max(120, int(round(h * eff_scale)))
            eff_scale = float(tw) / float(w)
            small = cv2.resize(gray, (tw, th), interpolation=cv2.INTER_AREA)
            return self._clahe.apply(small), eff_scale
        return self._clahe.apply(gray), 1.0

    def _build_floor_seed_mask(
        self,
        semantic_mask: Optional[np.ndarray],
        width: int,
        height: int,
        border_px: int = 6,
    ) -> Tuple[Optional[np.ndarray], float]:
        if semantic_mask is None:
            return None, 0.0
        if semantic_mask.shape[0] != height or semantic_mask.shape[1] != width:
            mask = cv2.resize(semantic_mask, (width, height), interpolation=cv2.INTER_NEAREST)
        else:
            mask = semantic_mask

        raw_floor = (mask == CLASS_FLOOR).astype(np.uint8)
        floor_ratio = float(np.count_nonzero(raw_floor)) / float(max(1, width * height))
        if floor_ratio < self.min_floor_ratio:
            return None, floor_ratio

        # Descartar islas diminutas aisladas (< 1.0% del frame) para no sembrar en falsos positivos
        n_lbl, labels, stats, _ = cv2.connectedComponentsWithStats(raw_floor, connectivity=8)
        min_comp_area = max(200, int(0.010 * width * height))
        filtered = np.zeros_like(raw_floor)
        kept_any = False
        for lbl in range(1, n_lbl):
            if int(stats[lbl, cv2.CC_STAT_AREA]) >= min_comp_area:
                filtered[labels == lbl] = 1
                kept_any = True
        if not kept_any:
            return None, floor_ratio

        for erode_r in (self.floor_erode_px, max(2, self.floor_erode_px // 2), 1):
            if erode_r > 0:
                k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * erode_r + 1, 2 * erode_r + 1))
                seed = cv2.erode(filtered, k, borderType=cv2.BORDER_CONSTANT, borderValue=0)
            else:
                seed = filtered.copy()
            b = min(border_px, min(width, height) // 8)
            if b > 0:
                seed[:b, :] = 0
                seed[-b:, :] = 0
                seed[:, :b] = 0
                seed[:, -b:] = 0
            if int(np.count_nonzero(seed)) >= 180:
                return (seed * 255).astype(np.uint8), floor_ratio

        return None, floor_ratio

    def _prepare_track_seed_mask(
        self,
        seed_mask_full_u8: Optional[np.ndarray],
        tw: int,
        th: int,
    ) -> Optional[np.ndarray]:
        if seed_mask_full_u8 is None:
            return None
        if seed_mask_full_u8.shape[1] == tw and seed_mask_full_u8.shape[0] == th:
            return seed_mask_full_u8
        return cv2.resize(seed_mask_full_u8, (tw, th), interpolation=cv2.INTER_NEAREST)

    def _detect_ground_features(
        self,
        gray_clahe: np.ndarray,
        seed_mask_u8: np.ndarray,
        H_n2g: np.ndarray,
        H_g2n: np.ndarray,
        K: np.ndarray,
        D: Optional[np.ndarray],
        max_count: int,
        existing_px: Optional[np.ndarray] = None,
        min_distance: int = 12,
        eff_scale: float = 1.0,
    ) -> Tuple[np.ndarray, np.ndarray]:
        if max_count <= 0:
            return np.empty((0, 2), dtype=np.float32), np.empty((0, 2), dtype=np.float64)

        th, tw = gray_clahe.shape[:2]
        mask = self._prepare_track_seed_mask(seed_mask_u8, tw, th)
        if mask is None:
            return np.empty((0, 2), dtype=np.float32), np.empty((0, 2), dtype=np.float64)
        mask = mask.copy()

        scaled_dist = max(5, int(round(float(min_distance) * eff_scale)))
        if existing_px is not None and len(existing_px) > 0:
            r = max(4, scaled_dist)
            for pt in existing_px:
                x = int(round(float(pt[0]) * eff_scale))
                y = int(round(float(pt[1]) * eff_scale))
                if 0 <= x < tw and 0 <= y < th:
                    cv2.circle(mask, (x, y), r, 0, -1)

        # Bucketing espacial 4x3 sobre la máscara de suelo para evitar puntos concentrados
        cols_b, rows_b = 4, 3
        cell_w = max(1, tw // cols_b)
        cell_h = max(1, th // rows_b)
        active_buckets = []
        for br in range(rows_b):
            y0 = br * cell_h
            y1 = th if br == rows_b - 1 else (br + 1) * cell_h
            for bc in range(cols_b):
                x0 = bc * cell_w
                x1 = tw if bc == cols_b - 1 else (bc + 1) * cell_w
                if np.count_nonzero(mask[y0:y1, x0:x1]) >= 40:
                    active_buckets.append((x0, y0, x1, y1))

        picked: List[np.ndarray] = []
        block_sz = 5 if eff_scale < 0.99 else 7
        if active_buckets:
            per_bucket = max(4, int(math.ceil(float(max_count) / float(len(active_buckets)))))
            for x0, y0, x1, y1 in active_buckets:
                sub_mask = mask[y0:y1, x0:x1]
                c_sub = cv2.goodFeaturesToTrack(
                    gray_clahe[y0:y1, x0:x1],
                    maxCorners=per_bucket,
                    qualityLevel=0.004,
                    minDistance=float(scaled_dist),
                    mask=sub_mask,
                    blockSize=block_sz,
                    useHarrisDetector=False,
                )
                if c_sub is not None and len(c_sub) > 0:
                    pts_b = c_sub.reshape(-1, 2)
                    pts_b[:, 0] += float(x0)
                    pts_b[:, 1] += float(y0)
                    picked.append(pts_b)
                    for px, py in pts_b:
                        cv2.circle(mask, (int(round(px)), int(round(py))), max(4, scaled_dist), 0, -1)

        gathered = np.vstack(picked) if picked else np.empty((0, 2), dtype=np.float32)
        if len(gathered) < max_count:
            rem = int(max_count) - len(gathered)
            extra = cv2.goodFeaturesToTrack(
                gray_clahe,
                maxCorners=rem,
                qualityLevel=0.004,
                minDistance=float(scaled_dist),
                mask=mask,
                blockSize=block_sz,
                useHarrisDetector=False,
            )
            if extra is not None and len(extra) > 0:
                pts_e = extra.reshape(-1, 2)
                gathered = np.vstack([gathered, pts_e]) if len(gathered) > 0 else pts_e
                for px, py in pts_e:
                    cv2.circle(mask, (int(round(px)), int(round(py))), max(4, scaled_dist), 0, -1)

        # Segunda pasada más sensible para suelos blancos o con poca textura
        low_tex_thresh = max(self.min_init_features * 2, max_count // 2)
        if len(gathered) < low_tex_thresh:
            rem = int(max_count) - len(gathered)
            low_dist = max(4, scaled_dist - 2)
            extra_low = cv2.goodFeaturesToTrack(
                gray_clahe,
                maxCorners=rem,
                qualityLevel=0.001,
                minDistance=float(low_dist),
                mask=mask,
                blockSize=block_sz,
                useHarrisDetector=False,
            )
            if extra_low is not None and len(extra_low) > 0:
                pts_l = extra_low.reshape(-1, 2)
                gathered = np.vstack([gathered, pts_l]) if len(gathered) > 0 else pts_l

        if len(gathered) == 0:
            return np.empty((0, 2), dtype=np.float32), np.empty((0, 2), dtype=np.float64)

        inv_scale = np.float32(1.0 / max(1e-6, eff_scale))
        pts_px = gathered[:max_count].astype(np.float32) * inv_scale
        pts_norm = undistort_points_norm(pts_px, K, D)
        g_xy, ok = map_norm_to_ground(pts_norm, H_n2g)
        if not np.any(ok):
            return np.empty((0, 2), dtype=np.float32), np.empty((0, 2), dtype=np.float64)

        # Filtrar puntos cercanos al horizonte o demasiado lejanos (> 10 m)
        pts_px = pts_px[ok]
        g_xy = g_xy[ok]
        homog = np.column_stack([g_xy, np.ones(len(g_xy), dtype=np.float64)])
        pts_cam = (H_g2n @ homog.T).T
        cam_xy, _, _, _ = estimate_camera_ground_pose(H_g2n, H_n2g)
        dist = np.linalg.norm(g_xy - cam_xy[None, :], axis=1)
        keep = (pts_cam[:, 2] > 0.15) & (dist <= 10.0)
        return pts_px[keep], g_xy[keep]

    def _add_keyframe(
        self,
        gray_full: np.ndarray,
        seed_mask_u8: Optional[np.ndarray],
        H_g2n: np.ndarray,
        H_n2g: np.ndarray,
        K: np.ndarray,
        D: Optional[np.ndarray],
        now_s: float,
        cam_xy: np.ndarray,
        yaw_deg: float,
    ) -> None:
        if seed_mask_u8 is None:
            return
        gray_kf = self._clahe.apply(gray_full)
        kps, desc = self._orb.detectAndCompute(gray_kf, seed_mask_u8)
        if desc is None or len(kps) < 20:
            return
        pts_px = np.array([kp.pt for kp in kps], dtype=np.float64)
        pts_norm = undistort_points_norm(pts_px, K, D)
        g_xy, ok = map_norm_to_ground(pts_norm, H_n2g)
        if int(np.count_nonzero(ok)) < 16:
            return

        g_xy = g_xy[ok]
        desc = desc[ok]
        homog = np.column_stack([g_xy, np.ones(len(g_xy), dtype=np.float64)])
        pts_cam = (H_g2n @ homog.T).T
        dist = np.linalg.norm(g_xy - cam_xy[None, :], axis=1)
        keep = (pts_cam[:, 2] > 0.15) & (dist <= 10.0)
        if int(np.count_nonzero(keep)) < 16:
            return

        kf = Keyframe(
            kf_id=self._next_kf_id,
            stamp_s=float(now_s),
            H_g2n=H_g2n.copy(),
            H_n2g=H_n2g.copy(),
            ground_xy=g_xy[keep].copy(),
            descriptors=desc[keep].copy(),
            cam_xy=cam_xy.copy(),
            yaw_deg=float(yaw_deg),
        )
        self._next_kf_id += 1
        self._last_kf_stamp_s = float(now_s)
        self._keyframes.append(kf)

    def _check_spatial_spread(self, pts_norm: np.ndarray) -> bool:
        if len(pts_norm) < 4:
            return False
        std_x = float(np.std(pts_norm[:, 0]))
        std_y = float(np.std(pts_norm[:, 1]))
        span_x = float(np.max(pts_norm[:, 0]) - np.min(pts_norm[:, 0]))
        span_y = float(np.max(pts_norm[:, 1]) - np.min(pts_norm[:, 1]))
        return max(std_x, std_y) >= 0.04 and (span_x * span_y) >= 0.008

    def _validate_homography_candidate(
        self,
        H_cand: np.ndarray,
        ground_in: np.ndarray,
        px_in: np.ndarray,
        K: np.ndarray,
        D: Optional[np.ndarray],
        min_inliers_req: int,
        H_prev: Optional[np.ndarray],
        median_flow_px: float,
    ) -> Tuple[bool, str, Optional[np.ndarray], Optional[np.ndarray], float]:
        n1 = float(np.linalg.norm(H_cand[:, 0]))
        n2 = float(np.linalg.norm(H_cand[:, 1]))
        if n1 < 1e-8 or n2 < 1e-8:
            return False, "homografia_invalida", None, None, 999.0
        col_ratio = max(n1 / n2, n2 / n1)
        col_cos = abs(float(np.dot(H_cand[:, 0] / n1, H_cand[:, 1] / n2)))
        if col_ratio > 1.85 or col_cos > 0.45:
            return False, "cizalla_excesiva", None, None, 999.0

        uv_proj, valid_proj = project_ground_points_to_px(ground_in, H_cand, K, D)
        if int(np.count_nonzero(valid_proj)) < min_inliers_req:
            return False, "proyeccion_invalida", None, None, 999.0

        errs = np.linalg.norm(uv_proj[valid_proj] - px_in[valid_proj], axis=1)
        reproj_err_px = float(np.mean(errs)) if len(errs) > 0 else 999.0
        max_reproj = 3.5 if len(ground_in) < self.min_inliers else 6.5
        if not math.isfinite(reproj_err_px) or reproj_err_px > max_reproj:
            return False, "error_reproyeccion_alto", None, None, reproj_err_px

        _pitch_c, roll_curr, cam_h_curr = extract_camera_angles_deg(H_cand)
        if abs(roll_curr) > 30.0:
            return False, "alabeo_fuera_rango", None, None, reproj_err_px

        if H_prev is not None:
            uv_prev_h, ok_prev = project_ground_points_to_px(ground_in, H_prev, K, D)
            if int(np.count_nonzero(ok_prev)) >= max(4, min_inliers_req // 2):
                jump = float(np.median(np.linalg.norm(uv_proj[ok_prev] - uv_prev_h[ok_prev], axis=1)))
                if jump > 26.0 + 3.0 * median_flow_px:
                    return False, "salto_no_fisico", None, None, reproj_err_px

            s_curr = 0.5 * (n1 + n2)
            s_prev = 0.5 * (float(np.linalg.norm(H_prev[:, 0])) + float(np.linalg.norm(H_prev[:, 1])))
            ratio_h = abs(float(np.linalg.det(H_cand[:2, :2]))) / max(1e-9, abs(float(np.linalg.det(H_prev[:2, :2]))))
            if s_curr / max(1e-9, s_prev) > 3.5 or s_prev / max(1e-9, s_curr) > 3.5 or ratio_h > 4.0 or ratio_h < 0.25:
                return False, "cambio_escala_brusco", None, None, reproj_err_px

            _pitch_p, roll_prev, cam_h_prev = extract_camera_angles_deg(H_prev)
            if abs(cam_h_curr - cam_h_prev) / max(0.15, cam_h_prev) > 0.35:
                return False, "salto_altura", None, None, reproj_err_px
            if abs(_angle_diff_deg(roll_curr, roll_prev)) > 18.0:
                return False, "salto_alabeo", None, None, reproj_err_px

        H_norm = H_cand
        if H_prev is not None and median_flow_px < 1.2:
            H_damp = normalize_homography_g2n(0.75 * H_norm + 0.25 * H_prev, ground_in)
            if H_damp is not None:
                uv_c, ok_c = project_ground_points_to_px(ground_in, H_damp, K, D)
                if np.all(ok_c):
                    err_c = float(np.mean(np.linalg.norm(uv_c - px_in, axis=1)))
                    if err_c <= max(6.0, reproj_err_px + 1.0):
                        H_norm = H_damp
                        reproj_err_px = err_c

        H_reg = regularize_homography_height(
            H_norm,
            self.calibration.camera_height_m,
            blend=0.35,
            ref_ground_xy=ground_in,
        )
        if H_reg is not None:
            uv_reg, ok_reg = project_ground_points_to_px(ground_in, H_reg, K, D)
            if np.all(ok_reg):
                err_reg = float(np.mean(np.linalg.norm(uv_reg - px_in, axis=1)))
                if err_reg <= max(6.0, reproj_err_px + 1.4):
                    H_norm = H_reg
                    reproj_err_px = err_reg

        H_roll = regularize_homography_roll(
            H_norm,
            ref_roll_deg=self.calibration.camera_roll_deg,
            max_abs_roll_deg=8.0,
            blend=0.35,
            ref_ground_xy=ground_in,
        )
        if H_roll is not None:
            uv_roll, ok_roll = project_ground_points_to_px(ground_in, H_roll, K, D)
            if np.all(ok_roll):
                err_roll = float(np.mean(np.linalg.norm(uv_roll - px_in, axis=1)))
                if err_roll <= max(6.5, reproj_err_px + 1.8):
                    H_norm = H_roll
                    reproj_err_px = err_roll

        H_inv = invert_homography(H_norm)
        if H_inv is None:
            return False, "homografia_singular", None, None, reproj_err_px

        _, cam_h, _, _ = estimate_camera_ground_pose(H_norm, H_inv)
        h_ref = max(0.25, float(self.calibration.camera_height_m))
        h_lo = max(0.35, 0.55 * h_ref)
        h_hi = min(3.2, 1.55 * h_ref)
        if not (h_lo <= cam_h <= h_hi):
            return False, "altura_fuera_rango", None, None, reproj_err_px

        return True, "ok", H_norm, H_inv, reproj_err_px

    def _estimate_and_validate_homography(
        self,
        ground_xy: np.ndarray,
        curr_px: np.ndarray,
        K: np.ndarray,
        D: Optional[np.ndarray],
        min_inliers_req: int,
        H_prev: Optional[np.ndarray] = None,
        prev_px: Optional[np.ndarray] = None,
        median_flow_px: float = 0.0,
    ) -> Tuple[bool, str, Optional[np.ndarray], Optional[np.ndarray], np.ndarray, float]:
        _ = prev_px
        n_pts = len(ground_xy)
        eff_min_req = max(8, min_inliers_req - 3) if H_prev is not None else min_inliers_req
        if n_pts < eff_min_req:
            return False, "pocas_caracteristicas", None, None, np.zeros(n_pts, dtype=bool), 999.0

        curr_norm = undistort_points_norm(curr_px, K, D)
        fx = max(100.0, float(K[0, 0]))
        thresh_norm = 4.5 / fx
        H_raw, mask = cv2.findHomography(
            ground_xy.astype(np.float64),
            curr_norm.astype(np.float64),
            method=cv2.RANSAC,
            ransacReprojThreshold=thresh_norm,
            maxIters=500,
            confidence=0.995,
        )
        if H_raw is None or mask is None:
            return False, "homografia_nula", None, None, np.zeros(n_pts, dtype=bool), 999.0

        inliers = mask.ravel().astype(bool)
        num_inliers = int(np.count_nonzero(inliers))
        inlier_ratio = float(num_inliers) / float(max(1, n_pts))
        if num_inliers < eff_min_req or inlier_ratio < self.min_inlier_ratio:
            return False, "pocos_inliers", None, None, inliers, 999.0

        if not self._check_spatial_spread(curr_norm[inliers]):
            return False, "geometria_degenerada", None, None, inliers, 999.0

        H_norm = normalize_homography_g2n(H_raw, ground_xy[inliers])
        if H_norm is None:
            return False, "homografia_invalida", None, None, inliers, 999.0

        g_in = ground_xy[inliers]
        px_in = curr_px[inliers]
        n1_8 = float(np.linalg.norm(H_norm[:, 0]))
        n2_8 = float(np.linalg.norm(H_norm[:, 1]))
        col_ratio_8 = max(n1_8 / max(1e-8, n2_8), n2_8 / max(1e-8, n1_8))
        col_cos_8 = abs(float(np.dot(H_norm[:, 0] / max(1e-8, n1_8), H_norm[:, 1] / max(1e-8, n2_8))))
        _, roll_8, cam_h_8 = extract_camera_angles_deg(H_norm)
        h_ref = max(0.25, float(self.calibration.camera_height_m))

        ok, reason, H_out, H_inv, reproj_err = self._validate_homography_candidate(
            H_norm, g_in, px_in, K, D, eff_min_req, H_prev, median_flow_px,
        )
        if ok:
            if (
                col_ratio_8 > 1.15
                or col_cos_8 > 0.10
                or abs(roll_8) > 12.0
                or cam_h_8 < 0.85 * h_ref
                or cam_h_8 > 1.20 * h_ref
            ):
                se3_pro = refine_planar_pose_se3(g_in, px_in, K, D, H_prev if H_prev is not None else H_norm)
                if se3_pro is not None:
                    ok_pro, _, H_out_pro, H_inv_pro, err_pro = self._validate_homography_candidate(
                        se3_pro[0], g_in, px_in, K, D, eff_min_req, H_prev, median_flow_px,
                    )
                    if ok_pro and err_pro <= max(5.5, reproj_err + 1.2):
                        return True, "ok_se3_pro", H_out_pro, H_inv_pro, inliers, err_pro
            return True, reason, H_out, H_inv, inliers, reproj_err

        # Rescate rígido SE(3) ante cizalla o deriva de escala 8-DOF en pasillos estrechos/verticales
        if reason in {
            "cizalla_excesiva",
            "error_reproyeccion_alto",
            "alabeo_fuera_rango",
            "salto_altura",
            "salto_alabeo",
            "cambio_escala_brusco",
            "altura_fuera_rango",
        }:
            H_seed = H_prev if H_prev is not None else H_norm
            se3 = refine_planar_pose_se3(g_in, px_in, K, D, H_seed)
            if se3 is not None:
                ok_se3, _, H_out_se3, H_inv_se3, err_se3 = self._validate_homography_candidate(
                    se3[0], g_in, px_in, K, D, eff_min_req, H_prev, median_flow_px,
                )
                if ok_se3:
                    return True, "ok_se3", H_out_se3, H_inv_se3, inliers, err_se3
                H_se3_roll = regularize_homography_roll(
                    se3[0],
                    ref_roll_deg=self.calibration.camera_roll_deg,
                    max_abs_roll_deg=12.0,
                    blend=0.5,
                    ref_ground_xy=g_in,
                )
                if H_se3_roll is not None:
                    ok_sr, _, H_out_sr, H_inv_sr, err_sr = self._validate_homography_candidate(
                        H_se3_roll, g_in, px_in, K, D, eff_min_req, H_prev, median_flow_px,
                    )
                    if ok_sr:
                        return True, "ok_se3_roll", H_out_sr, H_inv_sr, inliers, err_sr

        return False, reason, None, None, inliers, reproj_err

    def _try_init(
        self,
        gray_clahe: np.ndarray,
        gray_full: np.ndarray,
        semantic_mask: Optional[np.ndarray],
        K: np.ndarray,
        D: Optional[np.ndarray],
        now_s: float,
        reset_world: bool,
        full_w: int,
        full_h: int,
        eff_scale: float,
        precomputed_seed_mask: Optional[np.ndarray] = None,
    ) -> Optional[TrackingSnapshot]:
        if (
            precomputed_seed_mask is not None
            and precomputed_seed_mask.shape[:2] == (full_h, full_w)
            and int(np.count_nonzero(precomputed_seed_mask)) >= 180
        ):
            seed_mask = precomputed_seed_mask
        else:
            seed_mask, _ = self._build_floor_seed_mask(semantic_mask, full_w, full_h)
        if seed_mask is None:
            return None

        init_pitch = self.calibration.camera_pitch_deg
        if self.auto_pitch_estimation and semantic_mask is not None:
            init_pitch = estimate_initial_pitch_deg(
                semantic_mask,
                K,
                default_pitch_deg=self.calibration.camera_pitch_deg,
                floor_class_id=CLASS_FLOOR,
            )

        H_g2n_0, H_n2g_0 = build_initial_homography(
            self.calibration.camera_height_m,
            init_pitch,
            self.calibration.camera_roll_deg,
        )
        pts_px, g_xy = self._detect_ground_features(
            gray_clahe,
            seed_mask,
            H_n2g_0,
            H_g2n_0,
            K,
            D,
            max_count=self.max_features,
            eff_scale=eff_scale,
        )
        if len(pts_px) < self.min_init_features:
            return None

        self._state = "TRACKING"
        self._prev_gray = gray_clahe
        self._prev_scale = eff_scale
        self._active_px = pts_px.astype(np.float32)
        self._active_ground_xy = g_xy.astype(np.float64)
        self._H_g2n = H_g2n_0
        self._H_n2g = H_n2g_0
        self._lost_since_s = None
        self._lost_frame_counter = 0
        self._keyframes.clear()
        self._next_kf_id = 0

        cam_xy, cam_h, fwd_xy, yaw_deg = estimate_camera_ground_pose(H_g2n_0, H_n2g_0)
        self._add_keyframe(
            gray_full, seed_mask, H_g2n_0, H_n2g_0, K, D, now_s, cam_xy, yaw_deg
        )

        inlier_mask = np.ones(len(pts_px), dtype=bool)
        return TrackingSnapshot(
            state="TRACKING",
            reason="inicializado",
            valid=True,
            H_g2n=H_g2n_0.copy(),
            H_n2g=H_n2g_0.copy(),
            cam_xy=cam_xy,
            cam_height_m=cam_h,
            fwd_xy=fwd_xy,
            yaw_deg=yaw_deg,
            num_tracked=len(pts_px),
            num_inliers=len(pts_px),
            inlier_ratio=1.0,
            reproj_err_px=0.0,
            median_flow_px=0.0,
            keyframe_count=len(self._keyframes),
            confidence=min(1.0, len(pts_px) / 60.0),
            tracked_px=pts_px.copy(),
            prev_px=pts_px.copy(),
            inlier_mask=inlier_mask,
            reset_world=reset_world,
        )

    def _try_relocalize(
        self,
        gray_clahe: np.ndarray,
        gray_full: np.ndarray,
        semantic_mask: Optional[np.ndarray],
        K: np.ndarray,
        D: Optional[np.ndarray],
        now_s: float,
        full_w: int,
        full_h: int,
        eff_scale: float,
        precomputed_seed_mask: Optional[np.ndarray] = None,
    ) -> Optional[TrackingSnapshot]:
        if not self._keyframes or (semantic_mask is None and precomputed_seed_mask is None):
            return None
        if (
            precomputed_seed_mask is not None
            and precomputed_seed_mask.shape[:2] == (full_h, full_w)
            and int(np.count_nonzero(precomputed_seed_mask)) >= 180
        ):
            seed_mask = precomputed_seed_mask
        else:
            seed_mask, _ = self._build_floor_seed_mask(semantic_mask, full_w, full_h)
        if seed_mask is None:
            return None

        gray_reloc = self._clahe.apply(gray_full)
        kps, desc = self._orb.detectAndCompute(gray_reloc, seed_mask)
        if desc is None or len(kps) < 18:
            return None

        curr_kpts_px = np.array([kp.pt for kp in kps], dtype=np.float64)

        for kf in reversed(self._keyframes):
            if len(kf.descriptors) < 14:
                continue
            matches_knn = self._matcher.knnMatch(desc, kf.descriptors, k=2)
            good: List[cv2.DMatch] = []
            for pair in matches_knn:
                if len(pair) < 2:
                    continue
                m, n = pair[0], pair[1]
                if m.distance < 0.75 * n.distance:
                    good.append(m)

            if len(good) < 14:
                continue

            # Desduplicar por trainIdx conservando la menor distancia
            best_by_train = {}
            for m in good:
                prev = best_by_train.get(m.trainIdx)
                if prev is None or m.distance < prev.distance:
                    best_by_train[m.trainIdx] = m
            unique = list(best_by_train.values())
            if len(unique) < 14:
                continue

            g_pts = np.array([kf.ground_xy[m.trainIdx] for m in unique], dtype=np.float64)
            px_pts = np.array([curr_kpts_px[m.queryIdx] for m in unique], dtype=np.float64)
            ok, _reason, H_g2n, H_n2g, inliers, reproj_err = self._estimate_and_validate_homography(
                g_pts,
                px_pts,
                K,
                D,
                min_inliers_req=14,
                H_prev=None,
            )
            if not ok or H_g2n is None or H_n2g is None:
                continue

            pts_px, g_xy = self._detect_ground_features(
                gray_clahe,
                seed_mask,
                H_n2g,
                H_g2n,
                K,
                D,
                max_count=self.max_features,
                eff_scale=eff_scale,
            )
            if len(pts_px) < self.min_init_features:
                continue

            self._state = "TRACKING"
            self._prev_gray = gray_clahe
            self._prev_scale = eff_scale
            self._active_px = pts_px.astype(np.float32)
            self._active_ground_xy = g_xy.astype(np.float64)
            self._H_g2n = H_g2n
            self._H_n2g = H_n2g
            self._lost_since_s = None
            self._lost_frame_counter = 0

            cam_xy, cam_h, fwd_xy, yaw_deg = estimate_camera_ground_pose(H_g2n, H_n2g)
            num_inliers = int(np.count_nonzero(inliers))
            return TrackingSnapshot(
                state="RELOCALIZED",
                reason=f"relocalizado_kf_{kf.kf_id}",
                valid=True,
                H_g2n=H_g2n.copy(),
                H_n2g=H_n2g.copy(),
                cam_xy=cam_xy,
                cam_height_m=cam_h,
                fwd_xy=fwd_xy,
                yaw_deg=yaw_deg,
                num_tracked=len(g_pts),
                num_inliers=num_inliers,
                inlier_ratio=float(num_inliers) / float(len(g_pts)),
                reproj_err_px=reproj_err,
                median_flow_px=0.0,
                keyframe_count=len(self._keyframes),
                confidence=min(1.0, num_inliers / 45.0),
                tracked_px=pts_px.copy(),
                prev_px=pts_px.copy(),
                inlier_mask=np.ones(len(pts_px), dtype=bool),
                reset_world=False,
            )

        return None

    def _lost_snapshot(
        self,
        reason: str,
        gray_clahe: np.ndarray,
        now_s: float,
        eff_scale: float = 1.0,
    ) -> TrackingSnapshot:
        if self._state != "LOST":
            self._lost_since_s = float(now_s)
            self._lost_frame_counter = 0
        else:
            self._lost_frame_counter += 1
        self._state = "LOST"
        self._prev_gray = gray_clahe
        self._prev_scale = eff_scale
        self._active_px = np.empty((0, 2), dtype=np.float32)
        self._active_ground_xy = np.empty((0, 2), dtype=np.float64)
        return TrackingSnapshot(
            state="LOST",
            reason=reason,
            valid=False,
            H_g2n=None,
            H_n2g=None,
            cam_xy=None,
            cam_height_m=None,
            fwd_xy=None,
            yaw_deg=None,
            num_tracked=0,
            num_inliers=0,
            inlier_ratio=0.0,
            reproj_err_px=0.0,
            median_flow_px=0.0,
            keyframe_count=len(self._keyframes),
            confidence=0.0,
            tracked_px=np.empty((0, 2), dtype=np.float32),
            prev_px=np.empty((0, 2), dtype=np.float32),
            inlier_mask=np.empty((0,), dtype=bool),
            reset_world=False,
        )

    def process_frame(
        self,
        gray_or_bgr: np.ndarray,
        K: np.ndarray,
        D: Optional[np.ndarray],
        now_s: float,
        semantic_mask_for_seed: Optional[np.ndarray] = None,
        warped_mask_for_filter: Optional[np.ndarray] = None,
        seg_mask_for_filter: Optional[np.ndarray] = None,
        H_now_to_seg_px: Optional[np.ndarray] = None,
        precomputed_seed_mask: Optional[np.ndarray] = None,
    ) -> TrackingSnapshot:
        """Procesa un fotograma de cámara y devuelve el estado actualizado de anclaje al suelo."""
        full_h, full_w = gray_or_bgr.shape[:2]
        gray_full = (
            cv2.cvtColor(gray_or_bgr, cv2.COLOR_BGR2GRAY)
            if gray_or_bgr.ndim == 3
            else gray_or_bgr
        )
        gray_clahe, eff_scale = self._preprocess(gray_full)

        # Contabilizar máscaras nuevas con suelo suficiente para reinicialización controlada
        if semantic_mask_for_seed is not None:
            mask_id = id(semantic_mask_for_seed)
            if mask_id != self._last_init_mask_id:
                self._last_init_mask_id = mask_id
                ratio = float(np.count_nonzero(semantic_mask_for_seed == CLASS_FLOOR)) / float(
                    max(1, semantic_mask_for_seed.size)
                )
                if ratio >= self.min_floor_ratio:
                    self._consecutive_floor_masks += 1
                else:
                    self._consecutive_floor_masks = 0

        if self._state == "INIT":
            snap = self._try_init(
                gray_clahe,
                gray_full,
                semantic_mask_for_seed,
                K,
                D,
                now_s,
                reset_world=True,
                full_w=full_w,
                full_h=full_h,
                eff_scale=eff_scale,
                precomputed_seed_mask=precomputed_seed_mask,
            )
            if snap is not None:
                return snap
            return TrackingSnapshot(
                state="INIT",
                reason="esperando_suelo_texturizado",
                valid=False,
                H_g2n=None,
                H_n2g=None,
                cam_xy=None,
                cam_height_m=None,
                fwd_xy=None,
                yaw_deg=None,
                num_tracked=0,
                num_inliers=0,
                inlier_ratio=0.0,
                reproj_err_px=0.0,
                median_flow_px=0.0,
                keyframe_count=len(self._keyframes),
                confidence=0.0,
                tracked_px=np.empty((0, 2), dtype=np.float32),
                prev_px=np.empty((0, 2), dtype=np.float32),
                inlier_mask=np.empty((0,), dtype=bool),
                reset_world=False,
            )

        if self._state == "LOST":
            if self._lost_frame_counter % 2 == 0:
                reloc = self._try_relocalize(
                    gray_clahe,
                    gray_full,
                    semantic_mask_for_seed,
                    K,
                    D,
                    now_s,
                    full_w=full_w,
                    full_h=full_h,
                    eff_scale=eff_scale,
                    precomputed_seed_mask=precomputed_seed_mask,
                )
                if reloc is not None:
                    return reloc
            lost_elapsed = (float(now_s) - self._lost_since_s) if self._lost_since_s is not None else 0.0
            if lost_elapsed >= self.reinit_timeout_s and self._consecutive_floor_masks >= 1:
                reinit = self._try_init(
                    gray_clahe,
                    gray_full,
                    semantic_mask_for_seed,
                    K,
                    D,
                    now_s,
                    reset_world=True,
                    full_w=full_w,
                    full_h=full_h,
                    eff_scale=eff_scale,
                    precomputed_seed_mask=precomputed_seed_mask,
                )
                if reinit is not None:
                    return reinit
            return self._lost_snapshot("esperando_relocalizacion", gray_clahe, now_s, eff_scale=eff_scale)

        # Estado TRACKING
        min_active_req = max(8, self.min_inliers - 3) if self._H_g2n is not None else self.min_inliers
        if (
            self._prev_gray is None
            or self._prev_gray.shape != gray_clahe.shape
            or len(self._active_px) < min_active_req
        ):
            return self._lost_snapshot("sin_puntos_activos", gray_clahe, now_s, eff_scale=eff_scale)

        scale_f = np.float32(eff_scale)
        inv_scale_f = np.float32(1.0 / max(1e-6, eff_scale))
        p0_scaled = (self._active_px * scale_f).reshape(-1, 1, 2)
        p1_scaled, st_f, _ = cv2.calcOpticalFlowPyrLK(self._prev_gray, gray_clahe, p0_scaled, None, **self._lk_params)
        if p1_scaled is None or st_f is None:
            return self._lost_snapshot("fallo_flujo_optico", gray_clahe, now_s, eff_scale=eff_scale)

        p0_back_scaled, st_b, _ = cv2.calcOpticalFlowPyrLK(gray_clahe, self._prev_gray, p1_scaled, None, **self._lk_params)
        if p0_back_scaled is None or st_b is None:
            return self._lost_snapshot("fallo_flujo_inverso", gray_clahe, now_s, eff_scale=eff_scale)

        p0_flat = self._active_px
        p1_flat = p1_scaled.reshape(-1, 2) * inv_scale_f
        p0_back_flat = p0_back_scaled.reshape(-1, 2) * inv_scale_f
        fb_err = np.linalg.norm(p0_flat - p0_back_flat, axis=1)

        in_bounds = (
            (p1_flat[:, 0] >= 4.0)
            & (p1_flat[:, 0] < float(full_w - 4))
            & (p1_flat[:, 1] >= 4.0)
            & (p1_flat[:, 1] < float(full_h - 4))
        )
        max_fb_base = 2.2 if eff_scale < 0.99 else 2.0
        max_fb_px = min(3.8, max(max_fb_base, 1.8 + 0.08 * self._last_median_flow_px))
        good_lk = (st_f.ravel() == 1) & (st_b.ravel() == 1) & (fb_err <= max_fb_px) & in_bounds

        if np.any(good_lk):
            cls_vals = None
            if seg_mask_for_filter is not None and H_now_to_seg_px is not None:
                cls_vals = sample_mask_via_homography(seg_mask_for_filter, p1_flat, H_now_to_seg_px, outside_value=255)
            elif warped_mask_for_filter is not None:
                wm = warped_mask_for_filter
                if wm.shape[0] == full_h and wm.shape[1] == full_w:
                    xs = np.clip(np.round(p1_flat[:, 0]).astype(np.int32), 0, full_w - 1)
                    ys = np.clip(np.round(p1_flat[:, 1]).astype(np.int32), 0, full_h - 1)
                    cls_vals = wm[ys, xs]

            if cls_vals is not None:
                person_obs = (cls_vals == CLASS_OBSTACLE) | (cls_vals == CLASS_PERSON)
                good_lk &= ~person_obs
                non_wall = good_lk & (cls_vals != CLASS_WALL)
                # Evitar matar el odómetro visual cuando SegFormer confunde brevemente suelo blanco con pared
                if int(np.count_nonzero(non_wall)) >= min_active_req:
                    good_lk = non_wall

        if int(np.count_nonzero(good_lk)) < min_active_req:
            rescue = self._try_relocalize(
                gray_clahe,
                gray_full,
                semantic_mask_for_seed,
                K,
                D,
                now_s,
                full_w=full_w,
                full_h=full_h,
                eff_scale=eff_scale,
                precomputed_seed_mask=precomputed_seed_mask,
            )
            if rescue is not None:
                return rescue
            return self._lost_snapshot("flujo_insuficiente", gray_clahe, now_s, eff_scale=eff_scale)

        prev_kept = p0_flat[good_lk]
        curr_kept = p1_flat[good_lk]
        g_kept = self._active_ground_xy[good_lk]
        median_flow = float(np.median(np.linalg.norm(curr_kept - prev_kept, axis=1)))

        ok, reason, H_g2n, H_n2g, inliers, reproj_err = self._estimate_and_validate_homography(
            g_kept,
            curr_kept,
            K,
            D,
            min_inliers_req=self.min_inliers,
            H_prev=self._H_g2n,
            prev_px=prev_kept,
            median_flow_px=median_flow,
        )
        if not ok or H_g2n is None or H_n2g is None:
            rescue = self._try_relocalize(
                gray_clahe,
                gray_full,
                semantic_mask_for_seed,
                K,
                D,
                now_s,
                full_w=full_w,
                full_h=full_h,
                eff_scale=eff_scale,
                precomputed_seed_mask=precomputed_seed_mask,
            )
            if rescue is not None:
                return rescue
            return self._lost_snapshot(reason, gray_clahe, now_s, eff_scale=eff_scale)

        active_px_in = curr_kept[inliers].astype(np.float32)
        active_g_in = g_kept[inliers].astype(np.float64)
        num_inliers = len(active_px_in)
        inlier_ratio = float(num_inliers) / float(max(1, len(curr_kept)))

        cam_xy, cam_h, fwd_xy, yaw_deg = estimate_camera_ground_pose(H_g2n, H_n2g)

        # Reposición progresiva de características sobre suelo confirmado
        seed_mask = None
        if (
            precomputed_seed_mask is not None
            and precomputed_seed_mask.shape[:2] == (full_h, full_w)
            and int(np.count_nonzero(precomputed_seed_mask)) >= 180
        ):
            seed_mask = precomputed_seed_mask
        seed_source = warped_mask_for_filter if warped_mask_for_filter is not None else semantic_mask_for_seed

        if num_inliers < self.replenish_threshold and (seed_mask is not None or seed_source is not None):
            if seed_mask is None and seed_source is not None:
                seed_mask, _ = self._build_floor_seed_mask(seed_source, full_w, full_h)
            if seed_mask is not None:
                need = self.max_features - num_inliers
                new_px, new_g = self._detect_ground_features(
                    gray_clahe,
                    seed_mask,
                    H_n2g,
                    H_g2n,
                    K,
                    D,
                    max_count=need,
                    existing_px=active_px_in,
                    eff_scale=eff_scale,
                )
                if len(new_px) > 0:
                    active_px_in = np.vstack([active_px_in, new_px.astype(np.float32)])
                    active_g_in = np.vstack([active_g_in, new_g.astype(np.float64)])

        # Guardar keyframe si la cámara se desplazó o giró lo suficiente con buen seguimiento
        if num_inliers >= 22 and inlier_ratio >= 0.55:
            need_kf = len(self._keyframes) == 0
            if not need_kf:
                last_kf = self._keyframes[-1]
                dist_moved = float(np.linalg.norm(cam_xy - last_kf.cam_xy))
                dyaw = abs(_angle_diff_deg(yaw_deg, last_kf.yaw_deg))
                dt_kf = float(now_s) - last_kf.stamp_s
                need_kf = dist_moved > 0.45 or dyaw > 20.0 or dt_kf > 2.5
            if need_kf:
                if seed_mask is None and seed_source is not None:
                    seed_mask, _ = self._build_floor_seed_mask(seed_source, full_w, full_h)
                self._add_keyframe(
                    gray_full, seed_mask, H_g2n, H_n2g, K, D, now_s, cam_xy, yaw_deg
                )

        self._prev_gray = gray_clahe
        self._prev_scale = eff_scale
        self._active_px = active_px_in
        self._active_ground_xy = active_g_in
        self._H_g2n = H_g2n
        self._H_n2g = H_n2g
        self._last_median_flow_px = median_flow

        conf = min(1.0, (num_inliers / 45.0) * inlier_ratio)
        return TrackingSnapshot(
            state="TRACKING",
            reason="ok",
            valid=True,
            H_g2n=H_g2n.copy(),
            H_n2g=H_n2g.copy(),
            cam_xy=cam_xy,
            cam_height_m=cam_h,
            fwd_xy=fwd_xy,
            yaw_deg=yaw_deg,
            num_tracked=len(curr_kept),
            num_inliers=num_inliers,
            inlier_ratio=inlier_ratio,
            reproj_err_px=reproj_err,
            median_flow_px=median_flow,
            keyframe_count=len(self._keyframes),
            confidence=conf,
            tracked_px=curr_kept.copy(),
            prev_px=prev_kept.copy(),
            inlier_mask=inliers.copy(),
            reset_world=False,
        )

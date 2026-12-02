"""Planificador persistente de líneas transversales sobre trayecto virtual y corredor continuo."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import math
from typing import Callable, Deque, Dict, List, Optional, Tuple

import numpy as np

from anda_ar_v02.floor_memory import CELL_BLOCKED, CELL_SAFE_FLOOR, FloorMemoryGrid


@dataclass(frozen=True)
class PlannerConfig:
    """Parámetros geométricos y de estabilidad temporal para las líneas de guía."""

    target_length_m: float = 0.72
    min_length_m: float = 0.18
    max_length_m: float = 1.00
    target_thickness_cm: float = 3.5
    min_thickness_cm: float = 2.5
    max_thickness_cm: float = 4.5
    spacing_m: float = 0.44
    max_lines: int = 6
    start_dist_m: float = 0.34
    max_range_m: float = 4.20
    max_start_gap_m: float = 3.60
    near_body_clearance_m: float = 0.90
    corridor_max_start_offset_m: float = 0.55
    corridor_switch_confirm_s: float = 0.35
    max_lateral_step_m: float = 0.08
    safety_margin_m: float = 0.04
    unknown_margin_m: float = 0.02
    longitudinal_margin_m: float = 0.03
    heading_deadzone_deg: float = 19.0
    heading_confirm_ms: float = 550.0
    fast_turn_deg: float = 38.0
    fast_turn_confirm_ms: float = 180.0
    fade_in_ms: float = 80.0
    fade_out_ms: float = 140.0
    row_grace_s: float = 0.65
    adaptive_sizing: bool = True


@dataclass
class AnchoredLine:
    """Línea anclada en coordenadas métricas del suelo Z=0."""

    line_id: int
    center_xy: np.ndarray
    tangent_xy: np.ndarray
    normal_xy: np.ndarray
    half_left_m: float
    half_right_m: float
    thickness_m: float
    opacity: float
    state: str  # "active" | "fading_out"
    created_s: float
    last_valid_s: float
    row_index: int = 0
    progress: float = 1.0

    @property
    def length_m(self) -> float:
        return float(max(0.0, self.half_left_m + self.half_right_m))

    def corners_xy(self) -> np.ndarray:
        """Devuelve las 4 esquinas (4, 2) en orden perimetral sobre el plano Z=0."""
        p_left = self.center_xy - self.half_left_m * self.tangent_xy
        p_right = self.center_xy + self.half_right_m * self.tangent_xy
        half_t = 0.5 * self.thickness_m * self.normal_xy
        return np.array(
            [
                p_left - half_t,
                p_right - half_t,
                p_right + half_t,
                p_left + half_t,
            ],
            dtype=np.float64,
        )


@dataclass
class GroundTrajectory:
    """Trayecto virtual invisible sobre Z=0 con fase longitudinal fija y orientación única."""

    traj_id: int
    origin_xy: np.ndarray
    heading_xy: np.ndarray
    tangent_xy: np.ndarray
    lines_by_row: Dict[int, AnchoredLine] = field(default_factory=dict)
    corridor_u_ref: Optional[float] = None
    corridor_span_ref: Optional[Tuple[float, float]] = None
    switch_cand_u: Optional[float] = None
    switch_cand_since_s: Optional[float] = None
    effective_spacing_m: Optional[float] = None

    def world_to_local(self, xy: np.ndarray) -> Tuple[float, float]:
        rel = np.asarray(xy, dtype=np.float64).reshape(2) - self.origin_xy
        return float(np.dot(rel, self.heading_xy)), float(np.dot(rel, self.tangent_xy))

    def local_to_world(self, s_m: float, u_m: float) -> np.ndarray:
        return self.origin_xy + float(s_m) * self.heading_xy + float(u_m) * self.tangent_xy


def _normalize_2d(v: np.ndarray) -> np.ndarray:
    n = float(np.linalg.norm(v))
    if n < 1e-9:
        return np.array([0.0, 1.0], dtype=np.float64)
    return (v / n).astype(np.float64)


def _signed_angle_deg(a: np.ndarray, b: np.ndarray) -> float:
    ua = _normalize_2d(a)
    ub = _normalize_2d(b)
    cross = float(ua[0] * ub[1] - ua[1] * ub[0])
    dot = float(np.clip(ua[0] * ub[0] + ua[1] * ub[1], -1.0, 1.0))
    return math.degrees(math.atan2(cross, dot))


def _smoothstep(t: float) -> float:
    u = float(np.clip(t, 0.0, 1.0))
    return u * u * (3.0 - 2.0 * u)


class AdaptiveLinePlanner:
    """Planificador de corredor continuo conectado sobre referencias virtuales en el suelo."""

    def __init__(self, config: Optional[PlannerConfig] = None) -> None:
        self.config = config or PlannerConfig()
        self._active_traj: Optional[GroundTrajectory] = None
        self._retiring_lines: List[AnchoredLine] = []
        self._next_id = 1
        self._next_traj_id = 1
        self.reset_count = 0
        self._heading_xy: Optional[np.ndarray] = None
        self._pending_heading_xy: Optional[np.ndarray] = None
        self._pending_since_s: Optional[float] = None
        self._pending_sign: int = 0
        self._last_update_s: Optional[float] = None
        self._pose_history: Deque[Tuple[float, np.ndarray]] = deque()
        self._walk_dir_xy: Optional[np.ndarray] = None
        self._walk_dir_s: Optional[float] = None

    @property
    def has_pending_heading(self) -> bool:
        return self._pending_heading_xy is not None

    @property
    def active_trajectory_id(self) -> Optional[int]:
        return self._active_traj.traj_id if self._active_traj is not None else None

    @property
    def active_line_ids(self) -> List[int]:
        if self._active_traj is None:
            return []
        return [self._active_traj.lines_by_row[k].line_id for k in sorted(self._active_traj.lines_by_row)]

    @property
    def heading_deg(self) -> Optional[float]:
        if self._heading_xy is None:
            return None
        return round(math.degrees(math.atan2(float(self._heading_xy[1]), float(self._heading_xy[0]))), 1)

    def set_config(self, config: PlannerConfig) -> None:
        self.config = config

    def reset(self) -> None:
        self._active_traj = None
        self._retiring_lines.clear()
        self.reset_count += 1
        self._heading_xy = None
        self._pending_heading_xy = None
        self._pending_since_s = None
        self._pending_sign = 0
        self._last_update_s = None
        self._pose_history.clear()
        self._walk_dir_xy = None
        self._walk_dir_s = None

    def _estimate_walking_heading(self, cam_xy: np.ndarray, cam_fwd_xy: np.ndarray, now_s: float) -> np.ndarray:
        """Distingue dirección real de marcha frente a oscilaciones de la cabeza."""
        raw = _normalize_2d(cam_fwd_xy)
        xy = np.asarray(cam_xy, dtype=np.float64).reshape(2).copy()
        now = float(now_s)
        if self._pose_history:
            dt_prev = now - self._pose_history[-1][0]
            if dt_prev < 0.0 or dt_prev > 0.75:
                self._pose_history.clear()
                self._walk_dir_xy = None
                self._walk_dir_s = None
        if not self._pose_history or now > self._pose_history[-1][0]:
            self._pose_history.append((now, xy))
        while len(self._pose_history) > 1 and (now - self._pose_history[0][0]) > 1.40:
            self._pose_history.popleft()

        t0, p0 = self._pose_history[0]
        disp = xy - p0
        dist = float(np.linalg.norm(disp))
        if (now - t0) >= 0.30 and dist >= 0.22:
            disp_dir = disp / dist
            if abs(_signed_angle_deg(raw, disp_dir)) <= 60.0:
                self._walk_dir_xy = (
                    disp_dir
                    if self._walk_dir_xy is None
                    else _normalize_2d(0.70 * self._walk_dir_xy + 0.30 * disp_dir)
                )
                self._walk_dir_s = now

        if self._walk_dir_xy is not None and self._walk_dir_s is not None and (now - self._walk_dir_s) <= 1.20:
            diff_deg = abs(_signed_angle_deg(raw, self._walk_dir_xy))
            if diff_deg <= 48.0:
                return self._walk_dir_xy
            if diff_deg <= 75.0:
                return _normalize_2d(0.75 * self._walk_dir_xy + 0.25 * raw)
        return raw

    def _update_heading(self, cam_fwd_xy: np.ndarray, now_s: float) -> Tuple[np.ndarray, bool]:
        raw = _normalize_2d(cam_fwd_xy)
        if self._heading_xy is None:
            self._heading_xy = raw
            self._pending_heading_xy = None
            self._pending_since_s = None
            self._pending_sign = 0
            return raw, True

        signed_diff = _signed_angle_deg(self._heading_xy, raw)
        abs_diff = abs(signed_diff)
        if abs_diff <= self.config.heading_deadzone_deg:
            self._pending_heading_xy = None
            self._pending_since_s = None
            self._pending_sign = 0
            return self._heading_xy, False

        turn_sign = 1 if signed_diff >= 0.0 else -1
        if self._pending_heading_xy is None or self._pending_sign != turn_sign:
            self._pending_heading_xy = raw
            self._pending_since_s = float(now_s)
            self._pending_sign = turn_sign
            return self._heading_xy, False

        self._pending_heading_xy = raw
        confirm_ms = (
            self.config.fast_turn_confirm_ms
            if abs_diff >= self.config.fast_turn_deg
            else self.config.heading_confirm_ms
        )
        elapsed_ms = (float(now_s) - (self._pending_since_s or float(now_s))) * 1000.0
        if elapsed_ms >= confirm_ms:
            self._heading_xy = raw
            self._pending_heading_xy = None
            self._pending_since_s = None
            self._pending_sign = 0
            return self._heading_xy, True
        return self._heading_xy, False

    def _compute_thickness_m(self, length_m: float) -> float:
        cfg = self.config
        if not cfg.adaptive_sizing:
            return float(np.clip(cfg.target_thickness_cm, cfg.min_thickness_cm, cfg.max_thickness_cm)) / 100.0

        min_l = max(0.10, cfg.min_length_m)
        tgt_l = max(min_l + 0.05, cfg.target_length_m)
        max_l = max(tgt_l + 0.05, cfg.max_length_m)

        if length_m <= tgt_l:
            t = (length_m - min_l) / (tgt_l - min_l)
            t = float(np.clip(t, 0.0, 1.0))
            cm = cfg.min_thickness_cm + t * (cfg.target_thickness_cm - cfg.min_thickness_cm)
        else:
            t = (length_m - tgt_l) / (max_l - tgt_l)
            t = float(np.clip(t, 0.0, 1.0))
            cm = cfg.target_thickness_cm + t * (cfg.max_thickness_cm - cfg.target_thickness_cm)
        cm = float(np.clip(cm, cfg.min_thickness_cm, cfg.max_thickness_cm))
        return cm / 100.0

    def _desired_length_for_width(self, avail_width_m: float) -> Optional[float]:
        cfg = self.config
        if avail_width_m < cfg.min_length_m:
            return None

        if not cfg.adaptive_sizing:
            desired = min(cfg.target_length_m, avail_width_m)
            return desired if desired >= cfg.min_length_m else None

        if avail_width_m <= 0.95:
            desired = min(cfg.target_length_m, avail_width_m * 0.88)
        elif avail_width_m <= 1.35:
            t = (avail_width_m - 0.95) / 0.40
            narrow_len = min(cfg.target_length_m, 0.95 * 0.88)
            desired = narrow_len + t * (cfg.target_length_m - narrow_len)
        else:
            expanded = cfg.target_length_m + 0.35 * (avail_width_m - 1.35)
            desired = min(cfg.max_length_m, expanded, avail_width_m * 0.85)

        desired = float(np.clip(desired, cfg.min_length_m, min(cfg.max_length_m, avail_width_m)))
        return desired if desired >= cfg.min_length_m else None

    def _fit_span_from_segment(
        self,
        s_left: float,
        s_right: float,
        prefer_center: float = 0.0,
    ) -> Optional[Tuple[float, float, float, float]]:
        seg_w = float(s_right - s_left)
        desired = self._desired_length_for_width(seg_w)
        if desired is None:
            return None

        half = 0.5 * desired
        c_min = float(s_left) + half
        c_max = float(s_right) - half
        if c_min > c_max:
            center_s = 0.5 * (float(s_left) + float(s_right))
            hl = max(0.0, center_s - float(s_left))
            hr = max(0.0, float(s_right) - center_s)
        else:
            center_s = float(np.clip(prefer_center, c_min, c_max))
            hl = half
            hr = half

        total = hl + hr
        if total < self.config.min_length_m:
            return None
        return center_s, hl, hr, self._compute_thickness_m(total)

    def _extract_connected_corridor(
        self,
        traj: GroundTrajectory,
        cam_xy: np.ndarray,
        memory: FloorMemoryGrid,
        now_s: float = 0.0,
    ) -> List[Tuple[float, float, float, float]]:
        """Construye un corredor continuo conectado desde la cámara hasta el horizonte libre.

        Devuelve una lista ordenada por profundidad de (s_m, u_left, u_right, u_center_smooth).
        """
        cfg = self.config
        s_cam, u_cam = traj.world_to_local(cam_xy)
        ds = 0.15
        du = 0.05
        half_lat = 2.00
        s_start = s_cam + max(0.20, cfg.start_dist_m - 0.06)
        s_values = np.arange(s_start, s_cam + cfg.max_range_m + 0.5 * ds, ds, dtype=np.float64)
        u_values = np.arange(u_cam - half_lat, u_cam + half_lat + 0.5 * du, du, dtype=np.float64)
        if len(s_values) == 0 or len(u_values) < 4:
            return []

        states = memory.scan_corridor_grid(traj.origin_xy, traj.heading_xy, traj.tangent_xy, s_values, u_values)
        n_rows, n_cols = states.shape
        center_mask = np.abs(u_values - u_cam) <= 0.20
        min_overlap = max(0.18, 0.55 * cfg.min_length_m)
        half_min = 0.5 * cfg.min_length_m

        if traj.corridor_u_ref is not None and abs(float(traj.corridor_u_ref) - u_cam) <= 0.55:
            u_target = 0.45 * float(traj.corridor_u_ref) + 0.55 * u_cam
        else:
            u_target = u_cam

        path: List[Tuple[int, float, float, float, float]] = []  # (row_idx, s_m, u_l, u_r, u_c)
        prev_span: Optional[Tuple[float, float, float]] = None
        missed_after_start = 0
        pending_jump: Optional[Tuple[float, float]] = None

        for r in range(n_rows):
            row_states = states[r]
            safe_row = row_states == CELL_SAFE_FLOOR
            if r > 0:
                safe_row &= (states[r - 1] != CELL_BLOCKED)
            if r + 1 < n_rows:
                safe_row &= (states[r + 1] != CELL_BLOCKED)
            blk_row = row_states == CELL_BLOCKED

            # Extraer intervalos seguros en la fila r
            intervals: List[Tuple[float, float]] = []
            idx = 0
            while idx < n_cols:
                if not safe_row[idx]:
                    idx += 1
                    continue
                end = idx
                while end + 1 < n_cols and safe_row[end + 1]:
                    end += 1

                m_left = cfg.safety_margin_m if (idx > 0 and blk_row[idx - 1]) else cfg.unknown_margin_m
                m_right = cfg.safety_margin_m if (end < n_cols - 1 and blk_row[end + 1]) else cfg.unknown_margin_m
                u_l = float(u_values[idx]) - 0.5 * du + m_left
                u_r = float(u_values[end]) + 0.5 * du - m_right
                if u_r - u_l >= cfg.min_length_m:
                    intervals.append((u_l, u_r))
                idx = end + 1

            s_m = float(s_values[r])
            if prev_span is None:
                # Antes de iniciar: en espacio abierto permitir centrarse directamente; tras barrera real exigir confirmación
                near_axis = [
                    iv for iv in intervals
                    if iv[0] - cfg.corridor_max_start_offset_m <= u_target <= iv[1] + cfg.corridor_max_start_offset_m
                ]
                if near_axis:
                    def _start_score(iv: Tuple[float, float]) -> float:
                        cand_c = float(np.clip(u_target, iv[0] + half_min, iv[1] - half_min))
                        dist_t = abs(cand_c - u_target)
                        overlap_bonus = 0.0
                        if traj.corridor_span_ref is not None:
                            ov = min(iv[1], traj.corridor_span_ref[1]) - max(iv[0], traj.corridor_span_ref[0])
                            if ov > 0.0:
                                overlap_bonus = -1.2 * min(ov, 0.8)
                        return 3.0 * dist_t + overlap_bonus

                    best_iv = min(near_axis, key=_start_score)
                    u_c = float(np.clip(u_target, best_iv[0] + half_min, best_iv[1] - half_min))

                    is_jump = False
                    if traj.corridor_u_ref is not None:
                        lat_shift = abs(u_c - float(traj.corridor_u_ref))
                        overlaps_prev = False
                        if traj.corridor_span_ref is not None:
                            ov_prev = (
                                min(best_iv[1], traj.corridor_span_ref[1])
                                - max(best_iv[0], traj.corridor_span_ref[0])
                            )
                            overlaps_prev = ov_prev >= min_overlap
                        u_lo_b = min(float(traj.corridor_u_ref), u_c)
                        u_hi_b = max(float(traj.corridor_u_ref), u_c)
                        between = (u_values >= u_lo_b) & (u_values <= u_hi_b)
                        has_barrier = bool(np.any(between) and np.any(~safe_row[between]))
                        # Solo considerar salto cuando una barrera real separa dos corredores sin solape
                        is_jump = (not overlaps_prev) and has_barrier and (lat_shift > 0.20)

                    if is_jump:
                        dist_cam_to_best = max(0.0, best_iv[0] - u_cam, u_cam - best_iv[1])
                        confirmed = False
                        if (
                            dist_cam_to_best <= 0.38
                            and traj.switch_cand_u is not None
                            and abs(u_c - traj.switch_cand_u) <= 0.25
                        ):
                            elapsed = float(now_s) - (traj.switch_cand_since_s or float(now_s))
                            confirmed = elapsed >= cfg.corridor_switch_confirm_s
                        if not confirmed:
                            if dist_cam_to_best <= 0.38 and pending_jump is None:
                                pending_jump = (u_c, dist_cam_to_best)
                            past_feet = (s_m - s_cam) >= cfg.near_body_clearance_m
                            if (past_feet and np.any(center_mask) and float(np.mean(blk_row[center_mask])) >= 0.65) or (s_m - s_cam) > cfg.max_start_gap_m:
                                break
                            continue

                    prev_span = (best_iv[0], best_iv[1], u_c)
                    path.append((r, s_m, best_iv[0], best_iv[1], u_c))
                    missed_after_start = 0
                else:
                    # En la zona inmediata de los propios pies (< near_body_clearance_m), no abortar la búsqueda frontal
                    past_feet = (s_m - s_cam) >= cfg.near_body_clearance_m
                    if (past_feet and np.any(center_mask) and float(np.mean(blk_row[center_mask])) >= 0.65) or (s_m - s_cam) > cfg.max_start_gap_m:
                        break
                    continue
            else:
                p_l, p_r, p_c = prev_span
                connected = [
                    iv for iv in intervals
                    if (min(iv[1], p_r) - max(iv[0], p_l)) >= min_overlap
                ]
                best_iv = None
                best_cost = 1e9
                for u_l, u_r in connected:
                    lo_lim = max(u_l + half_min, p_c - cfg.max_lateral_step_m)
                    hi_lim = min(u_r - half_min, p_c + cfg.max_lateral_step_m)
                    if lo_lim <= hi_lim:
                        cand_c = float(np.clip(p_c, lo_lim, hi_lim))
                    else:
                        cand_c = float(np.clip(p_c, u_l + half_min, u_r - half_min))
                        if abs(cand_c - p_c) > 0.42:
                            continue
                    cost = abs(cand_c - p_c) + 0.22 * abs(cand_c - u_target)
                    if cost < best_cost:
                        best_cost = cost
                        best_iv = (u_l, u_r, cand_c)

                if best_iv is None:
                    # Tolerar hasta 2 filas de hueco desconocido sin bloqueo directo; si hay bloqueo, detener.
                    c_col = int(np.argmin(np.abs(u_values - p_c)))
                    lo_c = max(0, c_col - 2)
                    hi_c = min(n_cols, c_col + 3)
                    if np.any(blk_row[lo_c:hi_c]) or missed_after_start >= 2:
                        break
                    missed_after_start += 1
                    continue

                missed_after_start = 0
                prev_span = best_iv
                path.append((r, s_m, best_iv[0], best_iv[1], best_iv[2]))

        if not path:
            if pending_jump is not None:
                cand_u, _ = pending_jump
                if traj.switch_cand_u is None or abs(cand_u - traj.switch_cand_u) > 0.25:
                    traj.switch_cand_u = cand_u
                    traj.switch_cand_since_s = float(now_s)
            else:
                traj.switch_cand_u = None
                traj.switch_cand_since_s = None
            return []

        traj.switch_cand_u = None
        traj.switch_cand_since_s = None

        first_rows = path[: min(3, len(path))]
        u_obs = float(np.mean([item[4] for item in first_rows]))
        span_l = float(np.median([item[2] for item in first_rows]))
        span_r = float(np.median([item[3] for item in first_rows]))
        if traj.corridor_u_ref is None or traj.corridor_span_ref is None:
            traj.corridor_u_ref = u_obs
            traj.corridor_span_ref = (span_l, span_r)
        else:
            traj.corridor_u_ref = 0.75 * float(traj.corridor_u_ref) + 0.25 * u_obs
            traj.corridor_span_ref = (
                0.75 * traj.corridor_span_ref[0] + 0.25 * span_l,
                0.75 * traj.corridor_span_ref[1] + 0.25 * span_r,
            )

        # Suavizado longitudinal ligero del eje del corredor manteniendo márgenes seguros
        centers = [item[4] for item in path]
        smoothed = list(centers)
        for i in range(1, len(path) - 1):
            c_s = 0.25 * centers[i - 1] + 0.50 * centers[i] + 0.25 * centers[i + 1]
            _, _, u_l, u_r, _ = path[i]
            smoothed[i] = float(np.clip(c_s, u_l + half_min, u_r - half_min))

        return [
            (path[i][1], path[i][2], path[i][3], smoothed[i])
            for i in range(len(path))
        ]

    def _has_transversal_blockage(
        self,
        traj: GroundTrajectory,
        memory: FloorMemoryGrid,
        s_from: float,
        s_to: float,
        u_lo: float,
        u_hi: float,
    ) -> bool:
        """Devuelve True si un obstáculo bloquea todo el ancho alcanzable entre s_from y s_to."""
        if s_to <= s_from + 0.02 or u_hi <= u_lo + 0.02:
            return False
        s_grid = np.arange(s_from, s_to + 0.02, 0.10, dtype=np.float64)
        u_grid = np.arange(u_lo, u_hi + 0.02, 0.06, dtype=np.float64)
        if len(s_grid) == 0 or len(u_grid) == 0:
            return False
        states = memory.scan_corridor_grid(traj.origin_xy, traj.heading_xy, traj.tangent_xy, s_grid, u_grid)
        blk_cols = np.any(states == CELL_BLOCKED, axis=0)
        if not np.any(blk_cols):
            return False
        req_cols = max(2, int(math.ceil(self.config.min_length_m / 0.06)))
        run = 0
        for is_b in blk_cols:
            if not is_b:
                run += 1
                if run >= req_cols:
                    return False
            else:
                run = 0
        return True

    def _has_lateral_barrier(
        self,
        traj: GroundTrajectory,
        memory: FloorMemoryGrid,
        s_k: float,
        u_a: float,
        u_b: float,
    ) -> bool:
        if abs(u_b - u_a) <= 0.04:
            return False
        n_steps = max(2, int(math.ceil(abs(u_b - u_a) / 0.04)) + 1)
        u_grid = np.linspace(min(u_a, u_b), max(u_a, u_b), n_steps, dtype=np.float64)
        states = memory.scan_corridor_grid(
            traj.origin_xy, traj.heading_xy, traj.tangent_xy, np.array([s_k], dtype=np.float64), u_grid,
        )
        return bool(np.any(states == CELL_BLOCKED))

    def _plan_trajectory_rows(
        self,
        traj: GroundTrajectory,
        cam_xy: np.ndarray,
        memory: FloorMemoryGrid,
        now_s: float,
        reuse_existing: bool = True,
        crossfade_init: bool = False,
        row_visible_fn: Optional[Callable[[np.ndarray, np.ndarray, float, float], bool]] = None,
    ) -> Dict[int, AnchoredLine]:
        """Evalúa cada fila independientemente con persistencia de identidad y corredor secundario."""
        cfg = self.config
        s_cam, u_cam = traj.world_to_local(cam_xy)
        spacing = max(0.20, float(cfg.spacing_m))
        s_min_row = s_cam + max(0.18, cfg.start_dist_m - 0.04)
        s_max_row = s_cam + cfg.max_range_m
        if s_max_row < s_min_row:
            return {}

        first_idx = int(math.ceil(s_min_row / spacing - 1e-6))
        last_idx = int(math.floor(s_max_row / spacing + 1e-6))
        if last_idx < first_idx:
            return {}

        if traj.corridor_u_ref is not None and abs(float(traj.corridor_u_ref) - u_cam) <= 0.70:
            u_anchor = 0.50 * float(traj.corridor_u_ref) + 0.50 * u_cam
        else:
            u_anchor = u_cam

        ref_s = s_cam
        ref_u = u_anchor
        prev_span = traj.corridor_span_ref
        had_valid_row = False
        pending_switch: Optional[float] = None

        half_thick_probe = 0.5 * (cfg.target_thickness_cm / 100.0)
        half_min = 0.5 * cfg.min_length_m
        planned: Dict[int, AnchoredLine] = {}
        anchor_samples: List[Tuple[float, float, float]] = []

        for row_idx in range(first_idx, last_idx + 1):
            if len(planned) >= cfg.max_lines:
                break
            s_k = float(row_idx) * spacing

            # Comprobar bloqueo frontal transversal (nunca abortar líneas por los pies/sillas inmediatas en adquisición)
            if had_valid_row or (s_k - s_cam) > 1.35:
                s_probe_0 = (ref_s + 0.06) if had_valid_row else (s_cam + 1.35)
                if prev_span is not None:
                    u_lo, u_hi = prev_span[0] - 0.05, prev_span[1] + 0.05
                else:
                    u_lo, u_hi = ref_u - 0.55, ref_u + 0.55
                if self._has_transversal_blockage(traj, memory, s_probe_0, s_k - 0.06, u_lo, u_hi):
                    break

            base_center = traj.local_to_world(s_k, ref_u)
            rel_segments = memory.scan_lateral_band(
                base_center,
                traj.tangent_xy,
                traj.heading_xy,
                search_half_m=1.80,
                half_thick_m=half_thick_probe,
                lateral_margin_m=cfg.safety_margin_m,
                unknown_margin_m=cfg.unknown_margin_m,
                longitudinal_margin_m=cfg.longitudinal_margin_m,
            )
            segments = [(ref_u + rl, ref_u + rr) for rl, rr in rel_segments if (rr - rl) >= cfg.min_length_m]
            if not segments:
                continue

            existing = traj.lines_by_row.get(row_idx) if reuse_existing else None
            chosen: Optional[Tuple[float, float]] = None

            if existing is not None:
                _, prev_u = traj.world_to_local(existing.center_xy)
                # Nunca deslizar el centro anclado: si la cámara se alejó lateralmente o el centro salió del segmento, retirar y crear línea nueva
                if abs(prev_u - u_cam) > 0.55:
                    existing = None
                else:
                    containing = [(sl, sr) for sl, sr in segments if sl <= prev_u <= sr]
                    if containing:
                        chosen = max(containing, key=lambda iv: min(prev_u - iv[0], iv[1] - prev_u))
                    else:
                        existing = None

            if existing is None:
                reachable: List[Tuple[float, float]] = []
                for sl, sr in segments:
                    near_u = float(np.clip(ref_u, sl, sr))
                    ok_ref = not self._has_lateral_barrier(traj, memory, s_k, ref_u, near_u)
                    ok_prev = False
                    if prev_span is not None:
                        ov_l = max(sl, prev_span[0])
                        ov_r = min(sr, prev_span[1])
                        ov = ov_r - ov_l
                        prev_c = 0.5 * (prev_span[0] + prev_span[1])
                        ov_c = float(np.clip(u_cam, ov_l, ov_r)) if ov >= 0.14 else prev_c
                        ok_prev = ov >= 0.14 and (
                            not self._has_lateral_barrier(traj, memory, s_k, prev_c, float(np.clip(prev_c, sl, sr)))
                            or not self._has_lateral_barrier(traj, memory, s_k, u_cam, ov_c)
                        )
                    if ok_ref or ok_prev:
                        reachable.append((sl, sr))

                if reachable:
                    def _seg_score(iv: Tuple[float, float]) -> float:
                        cand_c = float(np.clip(ref_u, iv[0] + half_min, iv[1] - half_min))
                        dist_t = abs(cand_c - ref_u)
                        ov_bonus = 0.0
                        if prev_span is not None:
                            ov = min(iv[1], prev_span[1]) - max(iv[0], prev_span[0])
                            if ov > 0.0:
                                ov_bonus = -0.8 * min(ov, 0.8)
                        return dist_t + ov_bonus

                    chosen = min(reachable, key=_seg_score)
                elif traj.corridor_u_ref is None:
                    # Adquisición inicial sin corredor previo: aceptar suelo libre cercano aunque haya pies/borde en u_cam
                    near_init = [
                        (sl, sr)
                        for sl, sr in segments
                        if max(0.0, sl - u_cam, u_cam - sr) <= 0.45
                    ]
                    if near_init:
                        chosen = min(near_init, key=lambda iv: max(0.0, iv[0] - u_cam, u_cam - iv[1]))
                else:
                    # Todos los segmentos están separados por barrera real -> exigir cercanía a cámara y confirmación
                    near_cam = [
                        (sl, sr)
                        for sl, sr in segments
                        if max(0.0, sl - u_cam, u_cam - sr) <= 0.30
                    ]
                    if near_cam:
                        cand_iv = min(near_cam, key=lambda iv: max(0.0, iv[0] - u_cam, u_cam - iv[1]))
                        cand_c = float(np.clip(u_cam, cand_iv[0] + half_min, cand_iv[1] - half_min))
                        confirmed = (
                            traj.switch_cand_u is not None
                            and abs(cand_c - traj.switch_cand_u) <= 0.25
                            and (float(now_s) - (traj.switch_cand_since_s or float(now_s))) >= cfg.corridor_switch_confirm_s
                        )
                        if confirmed:
                            chosen = cand_iv
                        elif pending_switch is None:
                            pending_switch = cand_c

            if chosen is None:
                continue

            seg_l, seg_r = chosen
            fit = self._fit_span_from_segment(seg_l, seg_r, prefer_center=ref_u)
            if fit is None:
                continue
            c_off, new_hl, new_hr, new_thick = fit

            if existing is not None:
                _, prev_u = traj.world_to_local(existing.center_xy)
                max_l = max(0.0, prev_u - seg_l)
                max_r = max(0.0, seg_r - prev_u)
                desired_len = self._desired_length_for_width(seg_r - seg_l)
                if desired_len is not None and (max_l + max_r) >= cfg.min_length_m:
                    half_d = 0.5 * desired_len
                    tgt_l = min(max_l, half_d)
                    tgt_r = min(max_r, half_d)
                    rem = desired_len - (tgt_l + tgt_r)
                    if rem > 1e-4:
                        if max_l > tgt_l:
                            add_l = min(rem, max_l - tgt_l)
                            tgt_l += add_l
                            rem -= add_l
                        if rem > 1e-4 and max_r > tgt_r:
                            tgt_r += min(rem, max_r - tgt_r)
                    cand_hl = (
                        min(tgt_l, existing.half_left_m + min(0.04, 0.20 * (tgt_l - existing.half_left_m)))
                        if tgt_l > existing.half_left_m
                        else tgt_l
                    )
                    cand_hr = (
                        min(tgt_r, existing.half_right_m + min(0.04, 0.20 * (tgt_r - existing.half_right_m)))
                        if tgt_r > existing.half_right_m
                        else tgt_r
                    )
                    cand_hl = min(cand_hl, max_l)
                    cand_hr = min(cand_hr, max_r)
                else:
                    cand_hl, cand_hr = 0.0, 0.0

                if (cand_hl + cand_hr) >= cfg.min_length_m:
                    if row_visible_fn is not None:
                        if not row_visible_fn(existing.center_xy, traj.tangent_xy, cand_hl, cand_hr):
                            continue
                    # Preservar existing.center_xy inmutable para impedir deslizamiento lateral bajo el mismo ID
                    existing.tangent_xy = traj.tangent_xy.copy()
                    existing.normal_xy = traj.heading_xy.copy()
                    existing.half_left_m = cand_hl
                    existing.half_right_m = cand_hr
                    existing.thickness_m = 0.70 * existing.thickness_m + 0.30 * self._compute_thickness_m(cand_hl + cand_hr)
                    existing.state = "active"
                    existing.last_valid_s = float(now_s)
                    planned[row_idx] = existing
                    line_u = prev_u
                else:
                    if row_visible_fn is not None:
                        cand_center_w = traj.local_to_world(s_k, c_off)
                        if not row_visible_fn(cand_center_w, traj.tangent_xy, new_hl, new_hr):
                            continue
                    init_prog = 1.0 if cfg.fade_in_ms <= 0.0 else (0.30 if crossfade_init else 0.08)
                    planned[row_idx] = AnchoredLine(
                        line_id=self._next_id,
                        center_xy=traj.local_to_world(s_k, c_off),
                        tangent_xy=traj.tangent_xy.copy(),
                        normal_xy=traj.heading_xy.copy(),
                        half_left_m=new_hl,
                        half_right_m=new_hr,
                        thickness_m=new_thick,
                        opacity=_smoothstep(init_prog),
                        state="active",
                        created_s=float(now_s),
                        last_valid_s=float(now_s),
                        row_index=row_idx,
                        progress=init_prog,
                    )
                    self._next_id += 1
                    line_u = c_off
            else:
                if row_visible_fn is not None:
                    cand_center_w = traj.local_to_world(s_k, c_off)
                    if not row_visible_fn(cand_center_w, traj.tangent_xy, new_hl, new_hr):
                        continue
                init_prog = 1.0 if cfg.fade_in_ms <= 0.0 else (0.30 if crossfade_init else 0.08)
                planned[row_idx] = AnchoredLine(
                    line_id=self._next_id,
                    center_xy=traj.local_to_world(s_k, c_off),
                    tangent_xy=traj.tangent_xy.copy(),
                    normal_xy=traj.heading_xy.copy(),
                    half_left_m=new_hl,
                    half_right_m=new_hr,
                    thickness_m=new_thick,
                    opacity=_smoothstep(init_prog),
                    state="active",
                    created_s=float(now_s),
                    last_valid_s=float(now_s),
                    row_index=row_idx,
                    progress=init_prog,
                )
                self._next_id += 1
                line_u = c_off

            ref_s = s_k
            ref_u = line_u
            prev_span = (seg_l, seg_r)
            had_valid_row = True
            if len(anchor_samples) < 3:
                anchor_samples.append((line_u, seg_l, seg_r))

        if planned:
            traj.switch_cand_u = None
            traj.switch_cand_since_s = None
            u_obs = float(np.mean([a[0] for a in anchor_samples]))
            span_l = float(np.median([a[1] for a in anchor_samples]))
            span_r = float(np.median([a[2] for a in anchor_samples]))
            if traj.corridor_u_ref is None or traj.corridor_span_ref is None:
                traj.corridor_u_ref = u_obs
                traj.corridor_span_ref = (span_l, span_r)
            else:
                traj.corridor_u_ref = 0.75 * float(traj.corridor_u_ref) + 0.25 * u_obs
                traj.corridor_span_ref = (
                    0.75 * traj.corridor_span_ref[0] + 0.25 * span_l,
                    0.75 * traj.corridor_span_ref[1] + 0.25 * span_r,
                )
        else:
            if pending_switch is not None:
                if traj.switch_cand_u is None or abs(pending_switch - traj.switch_cand_u) > 0.25:
                    traj.switch_cand_u = pending_switch
                    traj.switch_cand_since_s = float(now_s)
            else:
                traj.switch_cand_u = None
                traj.switch_cand_since_s = None

        return planned

    def _retire_lines(self, lines: List[AnchoredLine], fast: bool = False) -> None:
        for ln in lines:
            ln.state = "fading_out"
            if fast:
                ln.progress = min(ln.progress, 0.35)
                ln.opacity = _smoothstep(ln.progress)
            if ln.opacity > 0.01:
                self._retiring_lines.append(ln)

    def _step_opacities(self, dt_s: float) -> None:
        cfg = self.config
        in_step = (dt_s * 1000.0 / max(1.0, cfg.fade_in_ms)) if cfg.fade_in_ms > 0.0 else 1.0
        out_step = (dt_s * 1000.0 / max(1.0, cfg.fade_out_ms)) if cfg.fade_out_ms > 0.0 else 1.0

        if self._active_traj is not None:
            for line in self._active_traj.lines_by_row.values():
                line.progress = min(1.0, line.progress + in_step)
                line.opacity = _smoothstep(line.progress)

        kept_retiring: List[AnchoredLine] = []
        for line in self._retiring_lines:
            line.progress = max(0.0, line.progress - out_step)
            line.opacity = _smoothstep(line.progress)
            if line.opacity > 0.01:
                kept_retiring.append(line)
        self._retiring_lines = kept_retiring

    def _merge_with_grace(
        self,
        traj: GroundTrajectory,
        new_rows: Dict[int, AnchoredLine],
        cam_xy: np.ndarray,
        memory: FloorMemoryGrid,
        now_s: float,
        row_visible_fn: Optional[Callable[[np.ndarray, np.ndarray, float, float], bool]] = None,
    ) -> None:
        """Mantiene temporalmente filas activas no bloqueadas para evitar parpadeo ante ruido de máscara."""
        cfg = self.config
        base_spacing = traj.effective_spacing_m if traj.effective_spacing_m is not None else cfg.spacing_m
        spacing = max(0.20, float(base_spacing))
        s_cam, _ = traj.world_to_local(cam_xy)
        dropped: List[AnchoredLine] = []

        for r, ln in traj.lines_by_row.items():
            if r in new_rows:
                continue
            s_k = float(r) * spacing
            within_range = (s_cam + max(0.14, cfg.start_dist_m - 0.10)) <= s_k <= (s_cam + cfg.max_range_m)
            within_grace = (float(now_s) - ln.last_valid_s) <= cfg.row_grace_s
            offs = np.array(
                [-ln.half_left_m, -0.5 * ln.half_left_m, 0.0, 0.5 * ln.half_right_m, ln.half_right_m],
                dtype=np.float64,
            )
            pts = ln.center_xy[None, :] + offs[:, None] * ln.tangent_xy[None, :]
            is_blocked = bool(np.any(memory.classify_cells_xy(pts) == CELL_BLOCKED))
            if is_blocked:
                # Ocultación inmediata si aparece un obstáculo sobre la línea
                ln.state = "fading_out"
                ln.progress = 0.0
                ln.opacity = 0.0
                continue
            is_visible = True
            if row_visible_fn is not None:
                is_visible = row_visible_fn(ln.center_xy, ln.tangent_xy, ln.half_left_m, ln.half_right_m)
            if is_visible and within_range and within_grace and len(new_rows) < cfg.max_lines:
                new_rows[r] = ln
                continue
            dropped.append(ln)

        self._retire_lines(dropped, fast=True)
        if len(new_rows) > cfg.max_lines:
            kept_keys = sorted(new_rows.keys())[: cfg.max_lines]
            kept = {k: new_rows[k] for k in kept_keys}
            extra = [new_rows[k] for k in sorted(new_rows.keys())[cfg.max_lines :]]
            self._retire_lines(extra, fast=True)
            new_rows = kept
        traj.lines_by_row = new_rows

    def _collect_lines(self) -> List[AnchoredLine]:
        active = (
            [self._active_traj.lines_by_row[k] for k in sorted(self._active_traj.lines_by_row)]
            if self._active_traj is not None
            else []
        )
        return active + list(self._retiring_lines)

    def update(
        self,
        cam_xy: np.ndarray,
        cam_fwd_xy: np.ndarray,
        memory: FloorMemoryGrid,
        now_s: float,
        structure_update: bool = True,
        cam_height_m: Optional[float] = None,
        ref_camera_height_m: Optional[float] = None,
        row_visible_fn: Optional[Callable[[np.ndarray, np.ndarray, float, float], bool]] = None,
    ) -> List[AnchoredLine]:
        """Actualiza opacidades y, cuando procede, adapta/genera el corredor sobre el trayecto."""
        dt_s = 0.033 if self._last_update_s is None else max(0.0, min(0.25, float(now_s) - self._last_update_s))
        self._last_update_s = float(now_s)

        if not structure_update:
            self._step_opacities(dt_s)
            return self._collect_lines()

        est_fwd = self._estimate_walking_heading(cam_xy, cam_fwd_xy, now_s)
        heading, heading_changed = self._update_heading(est_fwd, now_s)
        tangent = np.array([heading[1], -heading[0]], dtype=np.float64)
        traj_misaligned = (
            self._active_traj is not None
            and abs(_signed_angle_deg(self._active_traj.heading_xy, heading)) > self.config.heading_deadzone_deg
        )

        if self._active_traj is None or heading_changed or traj_misaligned:
            eff_spacing = float(self.config.spacing_m)
            cand_traj = GroundTrajectory(
                traj_id=self._next_traj_id,
                origin_xy=np.asarray(cam_xy, dtype=np.float64).reshape(2).copy(),
                heading_xy=heading.copy(),
                tangent_xy=tangent.copy(),
                effective_spacing_m=eff_spacing,
            )
            has_active_lines = self._active_traj is not None and bool(self._active_traj.lines_by_row)
            cand_rows = self._plan_trajectory_rows(
                cand_traj,
                cam_xy,
                memory,
                now_s,
                reuse_existing=False,
                crossfade_init=has_active_lines,
                row_visible_fn=row_visible_fn,
            )
            if self._active_traj is None:
                self._next_traj_id += 1
                cand_traj.lines_by_row = cand_rows
                self._active_traj = cand_traj
            elif (
                cand_rows
                or abs(_signed_angle_deg(self._active_traj.heading_xy, heading)) > 65.0
                or not self._active_traj.lines_by_row
            ):
                self._next_traj_id += 1
                self._retire_lines(list(self._active_traj.lines_by_row.values()), fast=False)
                cand_traj.lines_by_row = cand_rows
                self._active_traj = cand_traj
            else:
                new_rows = self._plan_trajectory_rows(
                    self._active_traj, cam_xy, memory, now_s, reuse_existing=True, row_visible_fn=row_visible_fn,
                )
                self._merge_with_grace(self._active_traj, new_rows, cam_xy, memory, now_s, row_visible_fn=row_visible_fn)
        else:
            new_rows = self._plan_trajectory_rows(
                self._active_traj, cam_xy, memory, now_s, reuse_existing=True, row_visible_fn=row_visible_fn,
            )
            self._merge_with_grace(self._active_traj, new_rows, cam_xy, memory, now_s, row_visible_fn=row_visible_fn)

        self._step_opacities(dt_s)
        return self._collect_lines()

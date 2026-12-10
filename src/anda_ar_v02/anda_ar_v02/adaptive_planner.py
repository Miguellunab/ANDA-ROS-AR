"""Planificador persistente de líneas transversales sobre trayecto virtual y corredor continuo."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Dict, List, Optional, Tuple

import numpy as np

from anda_ar_v02.floor_memory import CELL_BLOCKED, CELL_SAFE_FLOOR, FloorMemoryGrid


@dataclass(frozen=True)
class PlannerConfig:
    """Parámetros geométricos y de estabilidad temporal para las líneas de guía."""

    target_length_m: float = 0.80
    min_length_m: float = 0.22
    max_length_m: float = 1.15
    target_thickness_cm: float = 4.0
    min_thickness_cm: float = 3.0
    max_thickness_cm: float = 5.0
    spacing_m: float = 0.60
    max_lines: int = 6
    start_dist_m: float = 0.40
    max_range_m: float = 5.50
    safety_margin_m: float = 0.06
    unknown_margin_m: float = 0.03
    longitudinal_margin_m: float = 0.04
    heading_deadzone_deg: float = 11.0
    heading_confirm_ms: float = 150.0
    fast_turn_deg: float = 30.0
    fast_turn_confirm_ms: float = 75.0
    fade_in_ms: float = 120.0
    fade_out_ms: float = 140.0
    row_grace_s: float = 0.25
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
        self._heading_xy: Optional[np.ndarray] = None
        self._pending_heading_xy: Optional[np.ndarray] = None
        self._pending_since_s: Optional[float] = None
        self._pending_sign: int = 0
        self._last_update_s: Optional[float] = None

    @property
    def has_pending_heading(self) -> bool:
        return self._pending_heading_xy is not None

    @property
    def active_trajectory_id(self) -> Optional[int]:
        return self._active_traj.traj_id if self._active_traj is not None else None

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
        self._next_id = 1
        self._next_traj_id = 1
        self._heading_xy = None
        self._pending_heading_xy = None
        self._pending_since_s = None
        self._pending_sign = 0
        self._last_update_s = None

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
    ) -> List[Tuple[float, float, float, float]]:
        """Construye un corredor continuo conectado desde la cámara hasta el horizonte libre.

        Devuelve una lista ordenada por profundidad de (s_m, u_left, u_right, u_center_smooth).
        """
        cfg = self.config
        s_cam, u_cam = traj.world_to_local(cam_xy)
        ds = 0.15
        du = 0.05
        half_lat = 1.50
        s_values = np.arange(s_cam + 0.30, s_cam + cfg.max_range_m + 0.5 * ds, ds, dtype=np.float64)
        u_values = np.arange(u_cam - half_lat, u_cam + half_lat + 0.5 * du, du, dtype=np.float64)
        if len(s_values) == 0 or len(u_values) < 4:
            return []

        states = memory.scan_corridor_grid(traj.origin_xy, traj.heading_xy, traj.tangent_xy, s_values, u_values)
        n_rows, n_cols = states.shape
        center_mask = np.abs(u_values - u_cam) <= 0.20
        min_overlap = min(0.16, 0.5 * cfg.min_length_m)

        path: List[Tuple[int, float, float, float, float]] = []  # (row_idx, s_m, u_l, u_r, u_c)
        prev_span: Optional[Tuple[float, float, float]] = None
        missed_after_start = 0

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
                # Antes de iniciar: permitir zona ciega cercana de la cámara salvo obstáculo sólido directo
                near_axis = [
                    iv for iv in intervals
                    if iv[0] - 0.95 <= u_cam <= iv[1] + 0.95
                ]
                if near_axis:
                    best_iv = min(
                        near_axis,
                        key=lambda iv: (
                            abs(float(np.clip(u_cam, iv[0] + 0.5 * cfg.min_length_m, iv[1] - 0.5 * cfg.min_length_m)) - u_cam),
                            -(iv[1] - iv[0]),
                        ),
                    )
                    half_min = 0.5 * cfg.min_length_m
                    u_c = float(np.clip(u_cam, best_iv[0] + half_min, best_iv[1] - half_min))
                    prev_span = (best_iv[0], best_iv[1], u_c)
                    path.append((r, s_m, best_iv[0], best_iv[1], u_c))
                    missed_after_start = 0
                else:
                    if (np.any(center_mask) and float(np.mean(blk_row[center_mask])) >= 0.70) or (s_m - s_cam) > 3.6:
                        break
                    continue
            else:
                p_l, p_r, p_c = prev_span
                connected = [
                    iv for iv in intervals
                    if (min(iv[1], p_r) - max(iv[0], p_l)) >= min_overlap
                ]
                if not connected:
                    # Tolerar como máximo 1 fila de hueco sin bloqueo directo; si hay bloqueo, detener.
                    c_col = int(np.argmin(np.abs(u_values - p_c)))
                    lo_c = max(0, c_col - 2)
                    hi_c = min(n_cols, c_col + 3)
                    if np.any(blk_row[lo_c:hi_c]) or missed_after_start >= 1:
                        break
                    missed_after_start += 1
                    continue

                missed_after_start = 0
                best_iv = None
                best_cost = 1e9
                for u_l, u_r in connected:
                    half_min = 0.5 * cfg.min_length_m
                    cand_c = float(np.clip(p_c, u_l + half_min, u_r - half_min))
                    cost = (
                        abs(cand_c - p_c)
                        + 0.18 * abs(cand_c - u_cam)
                        - 0.08 * min(u_r - u_l, cfg.max_length_m)
                    )
                    if cost < best_cost:
                        best_cost = cost
                        best_iv = (u_l, u_r, cand_c)
                if best_iv is not None:
                    prev_span = best_iv
                    path.append((r, s_m, best_iv[0], best_iv[1], best_iv[2]))

        if not path:
            return []

        # Suavizado longitudinal ligero del eje del corredor manteniendo márgenes seguros
        centers = [item[4] for item in path]
        smoothed = list(centers)
        half_min = 0.5 * cfg.min_length_m
        for i in range(1, len(path) - 1):
            c_s = 0.25 * centers[i - 1] + 0.50 * centers[i] + 0.25 * centers[i + 1]
            _, _, u_l, u_r, _ = path[i]
            smoothed[i] = float(np.clip(c_s, u_l + half_min, u_r - half_min))

        return [
            (path[i][1], path[i][2], path[i][3], smoothed[i])
            for i in range(len(path))
        ]

    def _plan_trajectory_rows(
        self,
        traj: GroundTrajectory,
        cam_xy: np.ndarray,
        memory: FloorMemoryGrid,
        now_s: float,
        reuse_existing: bool = True,
    ) -> Dict[int, AnchoredLine]:
        """Calcula las líneas ancladas sobre las filas de fase fija del trayecto dentro del corredor."""
        cfg = self.config
        corridor = self._extract_connected_corridor(traj, cam_xy, memory)
        if not corridor:
            return {}

        s_cam, _ = traj.world_to_local(cam_xy)
        spacing = max(0.20, cfg.spacing_m)
        s_min_row = max(s_cam + max(0.22, cfg.start_dist_m - 0.05), corridor[0][0] - 0.06)
        s_max_row = min(s_cam + cfg.max_range_m, corridor[-1][0] + 0.06)
        if s_max_row < s_min_row:
            return {}

        first_idx = int(math.ceil(s_min_row / spacing - 1e-6))
        last_idx = int(math.floor(s_max_row / spacing + 1e-6))
        if last_idx < first_idx:
            return {}

        c_ss = np.array([item[0] for item in corridor], dtype=np.float64)
        half_thick_probe = 0.5 * (cfg.target_thickness_cm / 100.0)
        planned: Dict[int, AnchoredLine] = {}

        for row_idx in range(first_idx, last_idx + 1):
            if len(planned) >= cfg.max_lines:
                break
            s_k = float(row_idx) * spacing
            near_idx = int(np.argmin(np.abs(c_ss - s_k)))
            if abs(float(c_ss[near_idx]) - s_k) > 0.20:
                continue
            _, corr_l, corr_r, corr_c = corridor[near_idx]

            base_center = traj.local_to_world(s_k, 0.0)
            segments = memory.scan_lateral_band(
                base_center,
                traj.tangent_xy,
                traj.heading_xy,
                search_half_m=1.50,
                half_thick_m=half_thick_probe,
                lateral_margin_m=cfg.safety_margin_m,
                unknown_margin_m=cfg.unknown_margin_m,
                longitudinal_margin_m=cfg.longitudinal_margin_m,
            )
            best_iv: Optional[Tuple[float, float]] = None
            best_overlap = 0.0
            for seg_l, seg_r in segments:
                ov_l = max(seg_l, corr_l - 0.08)
                ov_r = min(seg_r, corr_r + 0.08)
                if ov_r - ov_l >= cfg.min_length_m and (ov_r - ov_l) > best_overlap:
                    best_overlap = ov_r - ov_l
                    best_iv = (seg_l, seg_r)

            if best_iv is None:
                continue

            seg_l, seg_r = best_iv
            existing = traj.lines_by_row.get(row_idx) if reuse_existing else None
            if existing is not None:
                _, prev_u = traj.world_to_local(existing.center_xy)
                pref_u = 0.65 * prev_u + 0.35 * corr_c
            else:
                pref_u = corr_c

            fit = self._fit_span_from_segment(seg_l, seg_r, prefer_center=pref_u)
            if fit is None:
                continue
            c_off, new_hl, new_hr, new_thick = fit

            if existing is not None:
                _, prev_u = traj.world_to_local(existing.center_xy)
                # Suavizar desplazamiento lateral solo dentro de los límites seguros actuales
                cand_u = 0.65 * prev_u + 0.35 * c_off
                cand_hl = new_hl if new_hl < existing.half_left_m else (0.65 * existing.half_left_m + 0.35 * new_hl)
                cand_hr = new_hr if new_hr < existing.half_right_m else (0.65 * existing.half_right_m + 0.35 * new_hr)
                cand_hl = min(cand_hl, max(0.0, cand_u - seg_l))
                cand_hr = min(cand_hr, max(0.0, seg_r - cand_u))
                if cand_hl + cand_hr < cfg.min_length_m:
                    cand_u, cand_hl, cand_hr = c_off, new_hl, new_hr

                existing.center_xy = traj.local_to_world(s_k, cand_u)
                existing.tangent_xy = traj.tangent_xy.copy()
                existing.normal_xy = traj.heading_xy.copy()
                existing.half_left_m = cand_hl
                existing.half_right_m = cand_hr
                existing.thickness_m = 0.60 * existing.thickness_m + 0.40 * new_thick
                existing.state = "active"
                existing.last_valid_s = float(now_s)
                planned[row_idx] = existing
            else:
                init_prog = 1.0 if cfg.fade_in_ms <= 0.0 else 0.08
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
    ) -> None:
        """Mantiene temporalmente filas activas no bloqueadas para evitar parpadeo ante ruido de máscara."""
        cfg = self.config
        spacing = max(0.20, cfg.spacing_m)
        s_cam, _ = traj.world_to_local(cam_xy)
        dropped: List[AnchoredLine] = []

        for r, ln in traj.lines_by_row.items():
            if r in new_rows:
                continue
            s_k = float(r) * spacing
            within_range = (s_cam + 0.18) <= s_k <= (s_cam + cfg.max_range_m)
            within_grace = (float(now_s) - ln.last_valid_s) <= cfg.row_grace_s
            if within_range and within_grace and len(new_rows) < cfg.max_lines:
                offs = np.array(
                    [-ln.half_left_m, -0.5 * ln.half_left_m, 0.0, 0.5 * ln.half_right_m, ln.half_right_m],
                    dtype=np.float64,
                )
                pts = ln.center_xy[None, :] + offs[:, None] * ln.tangent_xy[None, :]
                if not np.any(memory.classify_cells_xy(pts) == CELL_BLOCKED):
                    new_rows[r] = ln
                    continue
            dropped.append(ln)

        self._retire_lines(dropped, fast=True)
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
    ) -> List[AnchoredLine]:
        """Actualiza opacidades y, cuando procede, adapta/genera el corredor sobre el trayecto."""
        dt_s = 0.033 if self._last_update_s is None else max(0.0, min(0.25, float(now_s) - self._last_update_s))
        self._last_update_s = float(now_s)

        if not structure_update:
            self._step_opacities(dt_s)
            return self._collect_lines()

        heading, heading_changed = self._update_heading(cam_fwd_xy, now_s)
        tangent = np.array([heading[1], -heading[0]], dtype=np.float64)

        if self._active_traj is None or heading_changed:
            cand_traj = GroundTrajectory(
                traj_id=self._next_traj_id,
                origin_xy=np.asarray(cam_xy, dtype=np.float64).reshape(2).copy(),
                heading_xy=heading.copy(),
                tangent_xy=tangent.copy(),
            )
            cand_rows = self._plan_trajectory_rows(cand_traj, cam_xy, memory, now_s, reuse_existing=False)
            if self._active_traj is None:
                self._next_traj_id += 1
                cand_traj.lines_by_row = cand_rows
                self._active_traj = cand_traj
            elif cand_rows or abs(_signed_angle_deg(self._active_traj.heading_xy, heading)) > 45.0:
                self._next_traj_id += 1
                self._retire_lines(list(self._active_traj.lines_by_row.values()), fast=False)
                cand_traj.lines_by_row = cand_rows
                self._active_traj = cand_traj
            else:
                new_rows = self._plan_trajectory_rows(self._active_traj, cam_xy, memory, now_s, reuse_existing=True)
                self._merge_with_grace(self._active_traj, new_rows, cam_xy, memory, now_s)
        else:
            new_rows = self._plan_trajectory_rows(self._active_traj, cam_xy, memory, now_s, reuse_existing=True)
            self._merge_with_grace(self._active_traj, new_rows, cam_xy, memory, now_s)

        self._step_opacities(dt_s)
        return self._collect_lines()

"""Planificador persistente de líneas transversales adaptadas al espacio libre del suelo."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import List, Optional, Tuple

import numpy as np

from anda_ar_v02.floor_memory import FloorMemoryGrid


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
    max_range_m: float = 4.00
    safety_margin_m: float = 0.10
    longitudinal_margin_m: float = 0.05
    heading_deadzone_deg: float = 8.0
    heading_confirm_ms: float = 180.0
    fast_turn_deg: float = 32.0
    fast_turn_confirm_ms: float = 100.0
    fade_in_ms: float = 140.0
    fade_out_ms: float = 160.0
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


def _normalize_2d(v: np.ndarray) -> np.ndarray:
    n = float(np.linalg.norm(v))
    if n < 1e-9:
        return np.array([0.0, 1.0], dtype=np.float64)
    return (v / n).astype(np.float64)


def _angle_between_deg(a: np.ndarray, b: np.ndarray) -> float:
    dot = float(np.clip(np.dot(_normalize_2d(a), _normalize_2d(b)), -1.0, 1.0))
    return math.degrees(math.acos(dot))


def _signed_angle_deg(a: np.ndarray, b: np.ndarray) -> float:
    ua = _normalize_2d(a)
    ub = _normalize_2d(b)
    cross = float(ua[0] * ub[1] - ua[1] * ub[0])
    dot = float(np.clip(ua[0] * ub[0] + ua[1] * ub[1], -1.0, 1.0))
    return math.degrees(math.atan2(cross, dot))


class AdaptiveLinePlanner:
    """Mantiene líneas ancladas al suelo evitando recalcular toda la geometría en cada frame."""

    def __init__(self, config: Optional[PlannerConfig] = None) -> None:
        self.config = config or PlannerConfig()
        self._lines: List[AnchoredLine] = []
        self._next_id = 1
        self._heading_xy: Optional[np.ndarray] = None
        self._pending_heading_xy: Optional[np.ndarray] = None
        self._pending_since_s: Optional[float] = None
        self._pending_sign: int = 0
        self._last_update_s: Optional[float] = None

    @property
    def has_pending_heading(self) -> bool:
        return self._pending_heading_xy is not None

    def set_config(self, config: PlannerConfig) -> None:
        self.config = config

    def reset(self) -> None:
        self._lines.clear()
        self._next_id = 1
        self._heading_xy = None
        self._pending_heading_xy = None
        self._pending_since_s = None
        self._pending_sign = 0
        self._last_update_s = None

    def _update_heading(self, cam_fwd_xy: np.ndarray, now_s: float) -> np.ndarray:
        raw = _normalize_2d(cam_fwd_xy)
        if self._heading_xy is None:
            self._heading_xy = raw
            self._pending_heading_xy = None
            self._pending_since_s = None
            self._pending_sign = 0
            return raw

        signed_diff = _signed_angle_deg(self._heading_xy, raw)
        abs_diff = abs(signed_diff)
        if abs_diff <= self.config.heading_deadzone_deg:
            self._pending_heading_xy = None
            self._pending_since_s = None
            self._pending_sign = 0
            return self._heading_xy

        turn_sign = 1 if signed_diff >= 0.0 else -1
        if self._pending_heading_xy is None or self._pending_sign != turn_sign:
            self._pending_heading_xy = raw
            self._pending_since_s = float(now_s)
            self._pending_sign = turn_sign
            return self._heading_xy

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
        return self._heading_xy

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

    def _fit_span_around_center(
        self,
        avail_left: float,
        avail_right: float,
    ) -> Optional[Tuple[float, float, float]]:
        avail_total = avail_left + avail_right
        desired = self._desired_length_for_width(avail_total)
        if desired is None:
            return None

        half = 0.5 * desired
        if avail_left >= half and avail_right >= half:
            hl, hr = half, half
        elif avail_left < half:
            hl = avail_left
            hr = min(avail_right, desired - hl)
        else:
            hr = avail_right
            hl = min(avail_left, desired - hr)

        total = hl + hr
        if total < self.config.min_length_m:
            return None
        return hl, hr, self._compute_thickness_m(total)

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

    def _step_opacities(self, dt_s: float) -> None:
        cfg = self.config
        in_step = (dt_s * 1000.0 / max(1.0, cfg.fade_in_ms)) if cfg.fade_in_ms > 0.0 else 1.0
        out_step = (dt_s * 1000.0 / max(1.0, cfg.fade_out_ms)) if cfg.fade_out_ms > 0.0 else 1.0

        kept: List[AnchoredLine] = []
        for line in self._lines:
            if line.state == "active":
                line.opacity = min(1.0, line.opacity + in_step)
                kept.append(line)
            else:
                line.opacity = max(0.0, line.opacity - out_step)
                if line.opacity > 0.01:
                    kept.append(line)
        self._lines = kept

    def update(
        self,
        cam_xy: np.ndarray,
        cam_fwd_xy: np.ndarray,
        memory: FloorMemoryGrid,
        now_s: float,
        structure_update: bool = True,
    ) -> List[AnchoredLine]:
        """Actualiza opacidades y, cuando procede, adapta/genera líneas ancladas."""
        dt_s = 0.033 if self._last_update_s is None else max(0.0, min(0.25, float(now_s) - self._last_update_s))
        self._last_update_s = float(now_s)

        if not structure_update:
            self._step_opacities(dt_s)
            return list(self._lines)

        cfg = self.config
        heading = self._update_heading(cam_fwd_xy, now_s)
        tangent = np.array([heading[1], -heading[0]], dtype=np.float64)
        max_half_scan = 0.65 * max(cfg.target_length_m, cfg.max_length_m)

        # 1. Mantener y adaptar líneas existentes sin desplazar su anclaje en el suelo
        active_projections: List[float] = []
        for line in self._lines:
            if line.state == "fading_out":
                continue

            rel = line.center_xy - cam_xy
            proj_along = float(np.dot(rel, heading))
            ang_err = _angle_between_deg(line.normal_xy, heading)
            if proj_along < -0.20 or proj_along > cfg.max_range_m or ang_err > 34.0:
                line.state = "fading_out"
                continue

            half_thick = 0.5 * line.thickness_m
            avail_l, avail_r = memory.measure_lateral_corridor(
                line.center_xy,
                line.tangent_xy,
                line.normal_xy,
                max_half_width_m=max_half_scan,
                half_thick_m=half_thick,
                safety_margin_m=cfg.safety_margin_m,
                longitudinal_margin_m=cfg.longitudinal_margin_m,
            )
            fit = self._fit_span_around_center(avail_l, avail_r)
            if fit is None:
                line.state = "fading_out"
                if avail_l + avail_r < 0.12:
                    line.opacity = min(line.opacity, 0.25)
                continue

            new_hl, new_hr, new_thick = fit
            # Recorte inmediato si aparece un obstáculo; expansión suavizada si se abre espacio
            line.half_left_m = new_hl if new_hl < line.half_left_m else (0.55 * line.half_left_m + 0.45 * new_hl)
            line.half_right_m = new_hr if new_hr < line.half_right_m else (0.55 * line.half_right_m + 0.45 * new_hr)
            line.thickness_m = 0.60 * line.thickness_m + 0.40 * new_thick
            line.last_valid_s = float(now_s)
            active_projections.append(proj_along)

        # 2. Generar nuevas líneas en huecos vacíos evitando obstáculos centrales
        active_count = sum(1 for ln in self._lines if ln.state == "active")
        if active_count < cfg.max_lines:
            spacing = max(0.20, cfg.spacing_m)
            if active_projections:
                ref_d = min(active_projections)
                while ref_d - spacing >= cfg.start_dist_m:
                    ref_d -= spacing
                while ref_d < cfg.start_dist_m:
                    ref_d += spacing
                first_d = ref_d
            else:
                first_d = cfg.start_dist_m

            d = first_d
            half_thick_probe = 0.5 * (cfg.target_thickness_cm / 100.0)
            while d <= cfg.max_range_m and active_count < cfg.max_lines:
                occupied_slot = any(abs(p - d) < 0.55 * spacing for p in active_projections)
                if not occupied_slot:
                    base_center = cam_xy + d * heading
                    segments = memory.scan_lateral_band(
                        base_center,
                        tangent,
                        heading,
                        search_half_m=1.25,
                        half_thick_m=half_thick_probe,
                        lateral_margin_m=cfg.safety_margin_m,
                        longitudinal_margin_m=cfg.longitudinal_margin_m,
                    )
                    best_fit: Optional[Tuple[float, float, float, float]] = None
                    best_score = -1e9
                    for s_l, s_r in segments:
                        cand_fit = self._fit_span_from_segment(s_l, s_r, prefer_center=0.0)
                        if cand_fit is None:
                            continue
                        c_off, hl_c, hr_c, _ = cand_fit
                        width_c = hl_c + hr_c
                        score = min(width_c, cfg.max_length_m) - 0.35 * abs(c_off)
                        if score > best_score:
                            best_score = score
                            best_fit = cand_fit

                    if best_fit is not None:
                        c_off, hl, hr, thick_m = best_fit
                        cand_center = base_center + c_off * tangent
                        self._lines.append(
                            AnchoredLine(
                                line_id=self._next_id,
                                center_xy=cand_center,
                                tangent_xy=tangent.copy(),
                                normal_xy=heading.copy(),
                                half_left_m=hl,
                                half_right_m=hr,
                                thickness_m=thick_m,
                                opacity=0.20,
                                state="active",
                                created_s=float(now_s),
                                last_valid_s=float(now_s),
                            )
                        )
                        self._next_id += 1
                        active_count += 1
                        active_projections.append(d)
                d += spacing

        self._step_opacities(dt_s)
        return list(self._lines)

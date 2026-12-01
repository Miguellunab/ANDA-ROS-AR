"""Planificador persistente de líneas transversales adaptadas al espacio libre del suelo."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import List, Optional, Tuple

import numpy as np

from anda_ar_v02.floor_memory import CELL_SAFE_FLOOR, FloorMemoryGrid


@dataclass(frozen=True)
class PlannerConfig:
    """Parámetros geométricos y de estabilidad temporal para las líneas de guía."""

    target_length_m: float = 0.80
    min_length_m: float = 0.25
    max_length_m: float = 1.10
    target_thickness_cm: float = 4.0
    min_thickness_cm: float = 3.0
    max_thickness_cm: float = 5.0
    spacing_m: float = 0.60
    max_lines: int = 6
    start_dist_m: float = 0.45
    max_range_m: float = 3.80
    safety_margin_m: float = 0.08
    heading_deadzone_deg: float = 12.0
    heading_confirm_ms: float = 350.0
    fade_in_ms: float = 250.0
    fade_out_ms: float = 300.0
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


class AdaptiveLinePlanner:
    """Mantiene líneas ancladas al suelo evitando recalcular toda la geometría en cada frame."""

    def __init__(self, config: Optional[PlannerConfig] = None) -> None:
        self.config = config or PlannerConfig()
        self._lines: List[AnchoredLine] = []
        self._next_id = 1
        self._heading_xy: Optional[np.ndarray] = None
        self._pending_heading_xy: Optional[np.ndarray] = None
        self._pending_since_s: Optional[float] = None
        self._last_update_s: Optional[float] = None

    def set_config(self, config: PlannerConfig) -> None:
        self.config = config

    def reset(self) -> None:
        self._lines.clear()
        self._next_id = 1
        self._heading_xy = None
        self._pending_heading_xy = None
        self._pending_since_s = None
        self._last_update_s = None

    def _update_heading(self, cam_fwd_xy: np.ndarray, now_s: float) -> np.ndarray:
        raw = _normalize_2d(cam_fwd_xy)
        if self._heading_xy is None:
            self._heading_xy = raw
            self._pending_heading_xy = None
            self._pending_since_s = None
            return raw

        diff = _angle_between_deg(self._heading_xy, raw)
        if diff <= self.config.heading_deadzone_deg:
            self._pending_heading_xy = None
            self._pending_since_s = None
            return self._heading_xy

        if self._pending_heading_xy is None or _angle_between_deg(self._pending_heading_xy, raw) > 10.0:
            self._pending_heading_xy = raw
            self._pending_since_s = float(now_s)
            return self._heading_xy

        elapsed_ms = (float(now_s) - (self._pending_since_s or float(now_s))) * 1000.0
        if elapsed_ms >= self.config.heading_confirm_ms:
            self._heading_xy = raw
            self._pending_heading_xy = None
            self._pending_since_s = None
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

    def _fit_span_around_center(
        self,
        avail_left: float,
        avail_right: float,
    ) -> Optional[Tuple[float, float, float]]:
        cfg = self.config
        avail_total = avail_left + avail_right
        if avail_total < cfg.min_length_m:
            return None

        if cfg.adaptive_sizing:
            desired = min(cfg.target_length_m, avail_total * 0.85)
            desired = float(np.clip(desired, cfg.min_length_m, cfg.max_length_m))
        else:
            desired = min(cfg.target_length_m, avail_total)
            if desired < cfg.min_length_m:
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
        if total < cfg.min_length_m:
            return None
        return hl, hr, self._compute_thickness_m(total)

    def _find_safe_center_on_band(
        self,
        base_xy: np.ndarray,
        tangent_xy: np.ndarray,
        memory: FloorMemoryGrid,
        search_half_m: float = 0.55,
    ) -> Optional[np.ndarray]:
        if int(memory.classify_cells_xy(base_xy.reshape(1, 2))[0]) == CELL_SAFE_FLOOR:
            return base_xy
        offsets = np.arange(0.06, search_half_m + 0.01, 0.06, dtype=np.float64)
        for off in offsets:
            for sgn in (-1.0, 1.0):
                cand = base_xy + (sgn * float(off)) * tangent_xy
                if int(memory.classify_cells_xy(cand.reshape(1, 2))[0]) == CELL_SAFE_FLOOR:
                    return cand
        return None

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
            if proj_along < -0.25 or proj_along > cfg.max_range_m or ang_err > 40.0:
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
            )
            fit = self._fit_span_around_center(avail_l, avail_r)
            if fit is None:
                line.state = "fading_out"
                continue

            new_hl, new_hr, new_thick = fit
            line.half_left_m = 0.70 * line.half_left_m + 0.30 * new_hl
            line.half_right_m = 0.70 * line.half_right_m + 0.30 * new_hr
            line.thickness_m = 0.70 * line.thickness_m + 0.30 * new_thick
            line.last_valid_s = float(now_s)
            active_projections.append(proj_along)

        # 2. Generar nuevas líneas solo en huecos vacíos respetando la fase actual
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
            while d <= cfg.max_range_m and active_count < cfg.max_lines:
                occupied_slot = any(abs(p - d) < 0.58 * spacing for p in active_projections)
                if not occupied_slot:
                    base_center = cam_xy + d * heading
                    cand_center = self._find_safe_center_on_band(base_center, tangent, memory)
                    if cand_center is not None:
                        half_thick_probe = 0.5 * (cfg.target_thickness_cm / 100.0)
                        avail_l, avail_r = memory.measure_lateral_corridor(
                            cand_center,
                            tangent,
                            heading,
                            max_half_width_m=max_half_scan,
                            half_thick_m=half_thick_probe,
                            safety_margin_m=cfg.safety_margin_m,
                        )
                        fit = self._fit_span_around_center(avail_l, avail_r)
                        if fit is not None:
                            hl, hr, thick_m = fit
                            self._lines.append(
                                AnchoredLine(
                                    line_id=self._next_id,
                                    center_xy=cand_center,
                                    tangent_xy=tangent.copy(),
                                    normal_xy=heading.copy(),
                                    half_left_m=hl,
                                    half_right_m=hr,
                                    thickness_m=thick_m,
                                    opacity=0.0,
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

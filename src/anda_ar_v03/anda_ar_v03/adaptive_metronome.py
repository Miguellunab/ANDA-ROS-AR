"""Clinically bounded adaptive metronome controller for ANDA V0.3.4."""

from __future__ import annotations

from dataclasses import dataclass
import statistics
from typing import List, Optional

from anda_ar_v03.gait_cadence import GaitCadenceSnapshot


CUE_MODE_FIXED = "fixed"
CUE_MODE_AUTO_FIXED = "auto_fixed"
CUE_MODE_ADAPTIVE = "adaptive"

VALID_CUE_MODES = (CUE_MODE_ADAPTIVE, CUE_MODE_AUTO_FIXED, CUE_MODE_FIXED)


def normalize_cue_mode(mode: Optional[str]) -> str:
    m = str(mode or CUE_MODE_FIXED).strip().lower()
    if m in ("adaptive", "adapt", "auto_adaptive"):
        return CUE_MODE_ADAPTIVE
    if m in ("auto_fixed", "autofixed", "auto-fixed", "auto"):
        return CUE_MODE_AUTO_FIXED
    return CUE_MODE_FIXED


@dataclass
class AdaptiveCueConfig:
    """Parameters governing cueing mode and hard +10% baseline clinical bounds."""

    cue_mode: str = CUE_MODE_FIXED
    nudge_pct: float = 5.0
    max_gain_pct: float = 10.0
    min_bpm: float = 40.0
    max_bpm: float = 140.0
    max_step_bpm: float = 0.8
    adjust_interval_s: float = 2.5
    deadband_bpm: float = 0.8
    min_confidence: float = 0.35
    baseline_lock_ticks: int = 20

    def __post_init__(self) -> None:
        self.cue_mode = normalize_cue_mode(self.cue_mode)
        self.max_gain_pct = float(max(0.0, min(10.0, float(self.max_gain_pct))))
        self.nudge_pct = float(max(0.0, min(self.max_gain_pct, float(self.nudge_pct))))
        self.min_bpm = float(max(30.0, min(200.0, float(self.min_bpm))))
        self.max_bpm = float(max(self.min_bpm + 5.0, min(240.0, float(self.max_bpm))))
        self.max_step_bpm = float(max(0.1, min(5.0, float(self.max_step_bpm))))
        self.adjust_interval_s = float(max(0.5, min(30.0, float(self.adjust_interval_s))))
        self.deadband_bpm = float(max(0.1, min(5.0, float(self.deadband_bpm))))
        self.min_confidence = float(max(0.1, min(0.95, float(self.min_confidence))))
        self.baseline_lock_ticks = max(5, int(self.baseline_lock_ticks))


@dataclass(frozen=True)
class AdaptiveCueDecision:
    """Result of one control tick of the adaptive metronome."""

    cue_mode: str
    state: str  # "MANUAL" | "CALIBRATING" | "LOCKED" | "ADAPTING" | "HOLD"
    current_bpm: float
    desired_bpm: Optional[float]
    recommended_bpm: Optional[float]
    is_initial_lock: bool
    baseline_cadence_spm: Optional[float]
    cap_bpm: Optional[float]
    floor_bpm: Optional[float]
    nudge_pct: float
    max_gain_pct: float
    reason: str


class AdaptiveMetronomeController:
    """Computes safe, gradual BPM targets bounded strictly to <= baseline * (1 + max_gain_pct/100)."""

    def __init__(
        self,
        config: Optional[AdaptiveCueConfig] = None,
        initial_bpm: float = 80.0,
    ) -> None:
        self.cfg = config or AdaptiveCueConfig()
        self.mode: str = normalize_cue_mode(self.cfg.cue_mode)
        self.current_bpm: float = round(float(max(30.0, min(240.0, initial_bpm))), 1)
        self.baseline_spm: Optional[float] = None
        self.cap_bpm: Optional[float] = None
        self.floor_bpm: Optional[float] = None
        self.desired_bpm: Optional[float] = None
        self.state: str = "MANUAL" if self.mode == CUE_MODE_FIXED else "CALIBRATING"
        self._base_samples: List[float] = []
        self._slow_samples: List[float] = []
        self._last_adjust_t: float = -1e9

    @property
    def calibration_progress(self) -> float:
        if self.baseline_spm is not None:
            return 1.0
        return round(min(1.0, len(self._base_samples) / max(1, self.cfg.baseline_lock_ticks)), 2)

    def _compute_bounds(self, baseline_spm: float) -> tuple[float, float]:
        cap = round(min(self.cfg.max_bpm, baseline_spm * (1.0 + self.cfg.max_gain_pct / 100.0)), 1)
        floor = round(self.cfg.min_bpm, 1)
        if floor > cap:
            floor = cap
        return floor, cap

    def set_mode(self, mode: str, current_bpm: Optional[float] = None) -> str:
        norm = normalize_cue_mode(mode)
        if current_bpm is not None:
            self.current_bpm = round(float(max(30.0, min(240.0, current_bpm))), 1)
        self.mode = norm
        if norm == CUE_MODE_FIXED:
            self.state = "MANUAL"
            self.desired_bpm = None
        else:
            if self.baseline_spm is None:
                self._base_samples.clear()
                self.state = "CALIBRATING"
                self.desired_bpm = None
            else:
                self.floor_bpm, self.cap_bpm = self._compute_bounds(self.baseline_spm)
                self.state = "LOCKED" if norm == CUE_MODE_AUTO_FIXED else "ADAPTING"
        return self.mode

    def cycle_mode(self, current_bpm: Optional[float] = None) -> str:
        order = (CUE_MODE_ADAPTIVE, CUE_MODE_AUTO_FIXED, CUE_MODE_FIXED)
        try:
            idx = order.index(self.mode)
            nxt = order[(idx + 1) % len(order)]
        except ValueError:
            nxt = CUE_MODE_ADAPTIVE
        return self.set_mode(nxt, current_bpm=current_bpm)

    def notify_manual_bpm(self, bpm: float) -> None:
        self.current_bpm = round(float(max(30.0, min(240.0, bpm))), 1)
        self.mode = CUE_MODE_FIXED
        self.state = "MANUAL"
        self.desired_bpm = None

    def recalibrate_baseline(self, current_bpm: Optional[float] = None) -> None:
        if current_bpm is not None:
            self.current_bpm = round(float(max(30.0, min(240.0, current_bpm))), 1)
        self.baseline_spm = None
        self.cap_bpm = None
        self.floor_bpm = None
        self.desired_bpm = None
        self._base_samples.clear()
        self._slow_samples.clear()
        self._last_adjust_t = -1e9
        self.state = "MANUAL" if self.mode == CUE_MODE_FIXED else "CALIBRATING"

    def update(
        self,
        t_s: float,
        snap: GaitCadenceSnapshot,
        audio_enabled: bool = True,
    ) -> AdaptiveCueDecision:
        t_now = float(t_s)
        if self.mode == CUE_MODE_FIXED:
            self.state = "MANUAL"
            self.desired_bpm = None
            return AdaptiveCueDecision(
                cue_mode=self.mode,
                state=self.state,
                current_bpm=self.current_bpm,
                desired_bpm=None,
                recommended_bpm=None,
                is_initial_lock=False,
                baseline_cadence_spm=self.baseline_spm,
                cap_bpm=self.cap_bpm,
                floor_bpm=self.floor_bpm,
                nudge_pct=self.cfg.nudge_pct,
                max_gain_pct=self.cfg.max_gain_pct,
                reason="manual_fixed",
            )

        if not audio_enabled:
            self.state = "HOLD" if self.baseline_spm is not None else "CALIBRATING"
            return AdaptiveCueDecision(
                cue_mode=self.mode,
                state=self.state,
                current_bpm=self.current_bpm,
                desired_bpm=self.desired_bpm,
                recommended_bpm=None,
                is_initial_lock=False,
                baseline_cadence_spm=self.baseline_spm,
                cap_bpm=self.cap_bpm,
                floor_bpm=self.floor_bpm,
                nudge_pct=self.cfg.nudge_pct,
                max_gain_pct=self.cfg.max_gain_pct,
                reason="audio_disabled",
            )

        if (
            not snap.is_stable_walk
            or snap.cadence_spm is None
            or snap.confidence < self.cfg.min_confidence
        ):
            self.state = "HOLD" if self.baseline_spm is not None else "CALIBRATING"
            return AdaptiveCueDecision(
                cue_mode=self.mode,
                state=self.state,
                current_bpm=self.current_bpm,
                desired_bpm=self.desired_bpm,
                recommended_bpm=None,
                is_initial_lock=False,
                baseline_cadence_spm=self.baseline_spm,
                cap_bpm=self.cap_bpm,
                floor_bpm=self.floor_bpm,
                nudge_pct=self.cfg.nudge_pct,
                max_gain_pct=self.cfg.max_gain_pct,
                reason="awaiting_stable_gait" if self.baseline_spm is None else "hold_non_stable",
            )

        # Baseline calibration phase
        if self.baseline_spm is None:
            self._base_samples.append(float(snap.cadence_spm))
            self.state = "CALIBRATING"
            if len(self._base_samples) < self.cfg.baseline_lock_ticks:
                return AdaptiveCueDecision(
                    cue_mode=self.mode,
                    state=self.state,
                    current_bpm=self.current_bpm,
                    desired_bpm=None,
                    recommended_bpm=None,
                    is_initial_lock=False,
                    baseline_cadence_spm=None,
                    cap_bpm=None,
                    floor_bpm=None,
                    nudge_pct=self.cfg.nudge_pct,
                    max_gain_pct=self.cfg.max_gain_pct,
                    reason=f"calibrating_{len(self._base_samples)}_{self.cfg.baseline_lock_ticks}",
                )

            base = round(float(statistics.median(self._base_samples)), 1)
            floor, cap = self._compute_bounds(base)
            raw_lock = base * (1.0 + self.cfg.nudge_pct / 100.0)
            lock_bpm = round(max(floor, min(cap, raw_lock)), 1)
            self.baseline_spm = base
            self.floor_bpm = floor
            self.cap_bpm = cap
            self.desired_bpm = lock_bpm
            self._last_adjust_t = t_now
            self.state = "LOCKED" if self.mode == CUE_MODE_AUTO_FIXED else "ADAPTING"

            rec: Optional[float] = None
            if abs(lock_bpm - self.current_bpm) >= 0.2:
                self.current_bpm = lock_bpm
                rec = lock_bpm
            else:
                self.current_bpm = lock_bpm
            return AdaptiveCueDecision(
                cue_mode=self.mode,
                state=self.state,
                current_bpm=self.current_bpm,
                desired_bpm=lock_bpm,
                recommended_bpm=rec,
                is_initial_lock=True,
                baseline_cadence_spm=self.baseline_spm,
                cap_bpm=self.cap_bpm,
                floor_bpm=self.floor_bpm,
                nudge_pct=self.cfg.nudge_pct,
                max_gain_pct=self.cfg.max_gain_pct,
                reason="baseline_locked",
            )

        floor, cap = self._compute_bounds(self.baseline_spm)
        self.floor_bpm = floor
        self.cap_bpm = cap

        if self.mode == CUE_MODE_AUTO_FIXED:
            self.state = "LOCKED"
            return AdaptiveCueDecision(
                cue_mode=self.mode,
                state=self.state,
                current_bpm=self.current_bpm,
                desired_bpm=self.desired_bpm,
                recommended_bpm=None,
                is_initial_lock=False,
                baseline_cadence_spm=self.baseline_spm,
                cap_bpm=self.cap_bpm,
                floor_bpm=self.floor_bpm,
                nudge_pct=self.cfg.nudge_pct,
                max_gain_pct=self.cfg.max_gain_pct,
                reason="auto_fixed_locked",
            )

        # Gentle bounded adaptive nudge (including safe downward re-anchoring if patient slows down)
        self.state = "ADAPTING"
        cad_now = float(snap.cadence_spm)
        if cad_now < self.baseline_spm * 0.88:
            self._slow_samples.append(cad_now)
            if len(self._slow_samples) >= 20:
                self.baseline_spm = round(float(statistics.median(self._slow_samples)), 1)
                self._slow_samples.clear()
                floor, cap = self._compute_bounds(self.baseline_spm)
                self.floor_bpm = floor
                self.cap_bpm = cap
        else:
            self._slow_samples.clear()

        inst_cap = round(min(self.cfg.max_bpm, cad_now * (1.0 + self.cfg.max_gain_pct / 100.0)), 1)
        eff_cap = max(floor, min(cap, inst_cap))
        raw_target = cad_now * (1.0 + self.cfg.nudge_pct / 100.0)
        desired = round(max(floor, min(eff_cap, raw_target)), 1)
        self.desired_bpm = desired

        if (t_now - self._last_adjust_t) >= self.cfg.adjust_interval_s and abs(desired - self.current_bpm) >= (self.cfg.deadband_bpm - 1e-6):
            step = max(-self.cfg.max_step_bpm, min(self.cfg.max_step_bpm, desired - self.current_bpm))
            if step >= 0.0:
                new_bpm = round(max(floor, min(eff_cap, self.current_bpm + step)), 1)
            else:
                new_bpm = round(max(floor, self.current_bpm + step), 1)
            if abs(new_bpm - self.current_bpm) >= 0.1:
                self.current_bpm = new_bpm
                self._last_adjust_t = t_now
                return AdaptiveCueDecision(
                    cue_mode=self.mode,
                    state=self.state,
                    current_bpm=self.current_bpm,
                    desired_bpm=desired,
                    recommended_bpm=new_bpm,
                    is_initial_lock=False,
                    baseline_cadence_spm=self.baseline_spm,
                    cap_bpm=self.cap_bpm,
                    floor_bpm=self.floor_bpm,
                    nudge_pct=self.cfg.nudge_pct,
                    max_gain_pct=self.cfg.max_gain_pct,
                    reason="gentle_nudge",
                )

        return AdaptiveCueDecision(
            cue_mode=self.mode,
            state=self.state,
            current_bpm=self.current_bpm,
            desired_bpm=desired,
            recommended_bpm=None,
            is_initial_lock=False,
            baseline_cadence_spm=self.baseline_spm,
            cap_bpm=self.cap_bpm,
            floor_bpm=self.floor_bpm,
            nudge_pct=self.cfg.nudge_pct,
            max_gain_pct=self.cfg.max_gain_pct,
            reason="within_deadband_or_interval",
        )

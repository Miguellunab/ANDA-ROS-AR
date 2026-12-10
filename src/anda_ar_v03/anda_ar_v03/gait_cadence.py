"""Causal 60 Hz 6DoF gait step & cadence tracker for ANDA V0.3.4."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from typing import Deque, List, Optional, Tuple

import numpy as np


class BiquadButterworth:
    """2nd-order Butterworth LP or HP biquad (Direct-Form II Transposed)."""

    def __init__(self, kind: str, fs: float = 60.0, fc: float = 1.0) -> None:
        self.kind = "lp" if str(kind).lower() == "lp" else "hp"
        self.fc = float(fc)
        self.fs = 60.0
        self.b0 = 1.0
        self.b1 = 0.0
        self.b2 = 0.0
        self.a1 = 0.0
        self.a2 = 0.0
        self._z1 = 0.0
        self._z2 = 0.0
        self.set_sample_rate(fs)

    def set_sample_rate(self, fs: float) -> None:
        fs_min = max(20.0, 2.2 * self.fc)
        self.fs = min(240.0, max(fs_min, float(fs)))
        w0 = 2.0 * math.pi * self.fc / self.fs
        cosw0 = math.cos(w0)
        sinw0 = math.sin(w0)
        alpha = sinw0 / math.sqrt(2.0)
        a0 = 1.0 + alpha
        if self.kind == "lp":
            self.b0 = ((1.0 - cosw0) * 0.5) / a0
            self.b1 = (1.0 - cosw0) / a0
            self.b2 = ((1.0 - cosw0) * 0.5) / a0
        else:
            self.b0 = ((1.0 + cosw0) * 0.5) / a0
            self.b1 = -(1.0 + cosw0) / a0
            self.b2 = ((1.0 + cosw0) * 0.5) / a0
        self.a1 = (-2.0 * cosw0) / a0
        self.a2 = (1.0 - alpha) / a0

    def reset(self) -> None:
        self._z1 = 0.0
        self._z2 = 0.0

    def step(self, x: float) -> float:
        xi = float(x)
        if not math.isfinite(xi):
            return 0.0
        y = self.b0 * xi + self._z1
        self._z1 = self.b1 * xi - self.a1 * y + self._z2
        self._z2 = self.b2 * xi - self.a2 * y
        return y


@dataclass(frozen=True)
class StepEvent:
    """Single heel-strike / double-support trough detected from 6DoF vertical oscillation."""

    step_index: int
    t_s: float
    mono_ns: int
    prominence_m: float
    interval_s: Optional[float]
    cadence_inst_spm: Optional[float]
    beat_async_ms: Optional[float] = None


@dataclass(frozen=True)
class GaitCadenceSnapshot:
    """Immutable snapshot of causal 60 Hz gait step & cadence metrics."""

    step_count: int
    cadence_spm: Optional[float]
    confidence: float
    is_stable_walk: bool
    step_length_m: Optional[float]
    step_cv_pct: Optional[float]
    last_step_mono_ns: int
    last_step_beat_async_ms: Optional[float]
    z_amp_cm: float


def compute_beat_asynchrony_ms(
    step_mono_ns: int,
    beat_mono_ns: int,
    bpm_hint: Optional[float] = None,
) -> Optional[float]:
    """Signed phase offset (ms) between a step event and a metronome beat, wrapped to [-T/2, +T/2]."""
    if step_mono_ns <= 0 or beat_mono_ns <= 0:
        return None
    diff_ms = (int(step_mono_ns) - int(beat_mono_ns)) * 1e-6
    if bpm_hint is not None and bpm_hint > 10.0:
        period_ms = 60000.0 / float(bpm_hint)
        half = 0.5 * period_ms
        while diff_ms > half:
            diff_ms -= period_ms
        while diff_ms < -half:
            diff_ms += period_ms
    if abs(diff_ms) > 1500.0:
        return None
    return round(diff_ms, 2)


class GaitCadenceTracker:
    """Causal 60 Hz 6DoF step counter and cadence estimator (immune to IMU 2x harmonic doubling)."""

    def __init__(self, fs_hz: float = 60.0) -> None:
        self._init_fs = float(max(20.0, min(240.0, fs_hz)))
        self._hp = BiquadButterworth("hp", self._init_fs, 0.50)
        self._lp = BiquadButterworth("lp", self._init_fs, 2.55)
        self._dt_ema: Optional[float] = None
        self._dt_samples: int = 0

        self._z_walk_buf: Deque[Tuple[float, float]] = deque()
        self._step_times: Deque[float] = deque()
        self._last_t: Optional[float] = None
        self._z_ref: Optional[float] = None
        self._walk_start_t: Optional[float] = None
        self._pause_since_t: Optional[float] = None

        self._state: str = "SEEK_MAX"
        self._ext_val: float = 0.0
        self._ext_t: float = 0.0
        self._ext_mono_ns: int = 0
        self._last_max: float = 0.0

        self._step_count: int = 0
        self._last_step_t: Optional[float] = None
        self._last_step_mono_ns: int = 0
        self._last_step_beat_async_ms: Optional[float] = None
        self._cadence_spm: Optional[float] = None
        self._cad_ema: Optional[float] = None
        self._confidence: float = 0.0
        self._is_stable_walk: bool = False
        self._step_length_m: Optional[float] = None
        self._step_cv_pct: Optional[float] = None
        self._z_amp_cm: float = 0.0

    def reset(self, clear_total_steps: bool = False) -> None:
        """Reset stream buffers (e.g. on tracking recenter); optionally zero step_count."""
        self._hp.set_sample_rate(self._init_fs)
        self._lp.set_sample_rate(self._init_fs)
        self._hp.reset()
        self._lp.reset()
        self._dt_ema = None
        self._dt_samples = 0
        self._z_walk_buf.clear()
        self._step_times.clear()
        self._last_t = None
        self._z_ref = None
        self._walk_start_t = None
        self._pause_since_t = None
        self._state = "SEEK_MAX"
        self._ext_val = 0.0
        self._ext_t = 0.0
        self._ext_mono_ns = 0
        self._last_max = 0.0
        self._cadence_spm = None
        self._cad_ema = None
        self._confidence = 0.0
        self._is_stable_walk = False
        self._step_length_m = None
        self._step_cv_pct = None
        self._z_amp_cm = 0.0
        if clear_total_steps:
            self._step_count = 0
            self._last_step_t = None
            self._last_step_mono_ns = 0
            self._last_step_beat_async_ms = None

    def _clear_stream_on_gap(self) -> None:
        self._hp.reset()
        self._lp.reset()
        self._z_walk_buf.clear()
        self._step_times.clear()
        self._z_ref = None
        self._walk_start_t = None
        self._pause_since_t = None
        self._state = "SEEK_MAX"
        self._is_stable_walk = False

    def push_pose(
        self,
        t_s: float,
        mono_ns: int,
        z_m: float,
        is_walking: bool,
        status_ok: bool,
        v_comp_mps: float = 0.0,
        last_beat_mono_ns: int = 0,
        bpm_hint: Optional[float] = None,
    ) -> Optional[StepEvent]:
        t_now = float(t_s)
        if not status_ok or not math.isfinite(float(z_m)):
            self._last_t = None
            self._z_ref = None
            self._z_walk_buf.clear()
            self._walk_start_t = None
            self._pause_since_t = None
            self._is_stable_walk = False
            return None

        dt = (t_now - self._last_t) if self._last_t is not None else None
        if dt is not None and abs(dt) <= 1e-9:
            return None
        if dt is not None and (dt < 0.0 or dt > 0.15):
            self._clear_stream_on_gap()
            dt = None
        self._last_t = t_now

        if dt is not None and 0.004 <= dt <= 0.15:
            self._dt_ema = dt if self._dt_ema is None else (0.90 * self._dt_ema + 0.10 * dt)
            self._dt_samples += 1
            if self._dt_samples >= 12 and self._dt_ema > 0.0:
                eff_fs = min(240.0, max(20.0, 1.0 / self._dt_ema))
                if abs(eff_fs - self._hp.fs) / max(1.0, self._hp.fs) >= 0.08:
                    self._hp.set_sample_rate(eff_fs)
                    self._lp.set_sample_rate(eff_fs)

        if self._z_ref is None:
            self._z_ref = float(z_m)
        zf = self._lp.step(self._hp.step(float(z_m) - self._z_ref))
        zf_c = max(-0.08, min(0.08, zf))

        while self._step_times and (t_now - self._step_times[0]) > 9.0:
            self._step_times.popleft()

        eff_walk = bool(is_walking) or (self._walk_start_t is not None and float(v_comp_mps) >= 0.12)
        if not eff_walk:
            if self._pause_since_t is None:
                self._pause_since_t = t_now
            self._is_stable_walk = False
            if (t_now - self._pause_since_t) > 1.0:
                self._state = "SEEK_MAX"
                self._ext_val = zf_c
                self._ext_t = t_now
                self._ext_mono_ns = int(mono_ns)
                self._last_max = zf_c
                self._z_walk_buf.clear()
                self._walk_start_t = None
                self._z_amp_cm = 0.0
                if not self._step_times or (t_now - self._step_times[-1]) > 1.5:
                    self._cadence_spm = None
                    self._cad_ema = None
                    self._confidence = 0.0
                    self._step_cv_pct = None
                    self._step_length_m = None
            return None

        self._pause_since_t = None
        if self._walk_start_t is None:
            self._walk_start_t = t_now
            self._state = "SEEK_MAX"
            self._ext_val = zf_c
            self._ext_t = t_now
            self._ext_mono_ns = int(mono_ns)
            self._last_max = zf_c

        self._z_walk_buf.append((t_now, zf_c))
        while len(self._z_walk_buf) > 1 and (t_now - self._z_walk_buf[0][0]) > 5.5:
            self._z_walk_buf.popleft()

        recent = [abs(v) for _, v in list(self._z_walk_buf)[-150:]]
        rob_amp = float(np.percentile(recent, 85)) if len(recent) >= 20 else 0.008
        self._z_amp_cm = round(rob_amp * 200.0, 2)  # approx peak-to-peak cm
        min_prom = max(0.0032, min(0.014, 0.70 * rob_amp))
        hyst = max(0.0012, 0.25 * min_prom)

        step_ev: Optional[StepEvent] = None
        if self._state == "SEEK_MAX":
            if zf_c >= self._ext_val:
                self._ext_val = zf_c
                self._ext_t = t_now
                self._ext_mono_ns = int(mono_ns)
            elif (self._ext_val - zf_c) >= hyst:
                self._last_max = self._ext_val
                self._state = "SEEK_MIN"
                self._ext_val = zf_c
                self._ext_t = t_now
                self._ext_mono_ns = int(mono_ns)
        else:
            if zf_c <= self._ext_val:
                self._ext_val = zf_c
                self._ext_t = t_now
                self._ext_mono_ns = int(mono_ns)
            elif (zf_c - self._ext_val) >= hyst:
                prom = self._last_max - self._ext_val
                t_min = self._ext_t
                m_min = self._ext_mono_ns
                if min_prom <= prom <= 0.14:
                    if not self._step_times or (t_min - self._step_times[-1]) >= 0.34:
                        if self._step_times and (t_min - self._step_times[-1]) > 1.85:
                            self._step_times.clear()
                        prev_step_t = self._step_times[-1] if self._step_times else None
                        iv_s = (t_min - prev_step_t) if prev_step_t is not None else None
                        inst_spm = round(60.0 / iv_s, 1) if (iv_s is not None and 0.34 <= iv_s <= 1.75) else None
                        self._step_times.append(t_min)
                        self._step_count += 1
                        self._last_step_t = t_min
                        self._last_step_mono_ns = m_min
                        async_ms = compute_beat_asynchrony_ms(m_min, int(last_beat_mono_ns), bpm_hint)
                        if async_ms is not None:
                            self._last_step_beat_async_ms = async_ms
                        step_ev = StepEvent(
                            step_index=self._step_count,
                            t_s=round(t_min, 4),
                            mono_ns=m_min,
                            prominence_m=round(prom, 4),
                            interval_s=round(iv_s, 4) if iv_s is not None else None,
                            cadence_inst_spm=inst_spm,
                            beat_async_ms=async_ms,
                        )
                self._state = "SEEK_MAX"
                self._ext_val = zf_c
                self._ext_t = t_now
                self._ext_mono_ns = int(mono_ns)

        self._update_cadence(t_now, float(v_comp_mps))
        return step_ev

    def record_beat_for_async(self, beat_mono_ns: int, bpm_hint: Optional[float] = None) -> Optional[float]:
        """Update step-beat asynchrony when a beat arrives shortly after a step."""
        if self._last_step_mono_ns <= 0 or beat_mono_ns <= 0:
            return self._last_step_beat_async_ms
        async_ms = compute_beat_asynchrony_ms(self._last_step_mono_ns, int(beat_mono_ns), bpm_hint)
        if async_ms is not None:
            self._last_step_beat_async_ms = async_ms
        return self._last_step_beat_async_ms

    def _update_cadence(self, t_now: float, v_comp_mps: float) -> None:
        ivs: List[float] = []
        times = list(self._step_times)
        for k in range(1, len(times)):
            d = times[k] - times[k - 1]
            if 0.34 <= d <= 1.75:
                ivs.append(d)

        step_cad: Optional[float] = None
        reg_score = 0.0
        if len(ivs) >= 3:
            med = float(np.median(ivs))
            inliers = [d for d in ivs if abs(d - med) <= 0.35 * med] if len(ivs) >= 4 else ivs
            if len(inliers) >= 3:
                med_in = float(np.median(inliers))
                step_cad = 60.0 / med_in
                cv = float(np.std(inliers) / max(med_in, 1e-6) * 100.0)
                self._step_cv_pct = round(cv, 1)
                reg_score = max(0.0, min(1.0, 1.0 - cv / 32.0))
            else:
                self._step_cv_pct = None
        else:
            self._step_cv_pct = None

        ac_cad: Optional[float] = None
        ac_conf = 0.0
        if len(self._z_walk_buf) >= 120:
            pts = list(self._z_walk_buf)
            ts = np.array([p[0] for p in pts], dtype=np.float64)
            zs = np.array([p[1] for p in pts], dtype=np.float64)
            dur = float(ts[-1] - ts[0])
            if dur >= 2.2:
                fs_eff = (len(ts) - 1) / dur
                zs = zs - np.mean(zs)
                rms = float(np.sqrt(np.mean(zs * zs)))
                if rms >= 0.0018:
                    lag_min = max(8, int(round(0.35 * fs_eff)))
                    lag_max = min(int(len(zs) * 0.58), int(round(1.65 * fs_eff)))
                    if lag_max > lag_min + 4:
                        rs: List[Tuple[int, float]] = []
                        for lag in range(lag_min, lag_max + 1):
                            a = zs[lag:]
                            b = zs[:-lag]
                            den = math.sqrt(float(np.dot(a, a) * np.dot(b, b)))
                            r = float(np.dot(a, b)) / den if den > 1e-12 else 0.0
                            rs.append((lag, r))
                        peaks = [
                            rs[idx]
                            for idx in range(1, len(rs) - 1)
                            if rs[idx][1] > rs[idx - 1][1]
                            and rs[idx][1] >= rs[idx + 1][1]
                            and rs[idx][1] > 0.22
                        ]
                        if peaks:
                            max_r = max(r for _, r in peaks)
                            # Pick FIRST local peak >= 72% of global max to prevent 2*T stride lock-on
                            chosen_lag, chosen_r = next((l, r) for l, r in peaks if r >= 0.72 * max_r)
                            ac_cad = 60.0 / (chosen_lag / fs_eff)
                            ac_conf = max(0.0, min(1.0, chosen_r))

        if step_cad is not None and ac_cad is not None and ac_conf >= 0.25:
            rel = abs(step_cad - ac_cad) / max(ac_cad, 1.0)
            if rel <= 0.20:
                raw_cad = 0.55 * step_cad + 0.45 * ac_cad
                conf = min(1.0, 0.45 * ac_conf + 0.55 * reg_score)
            else:
                raw_cad = ac_cad if ac_conf >= 0.45 else step_cad
                conf = 0.45 * max(ac_conf, reg_score)
        elif step_cad is not None:
            raw_cad = step_cad
            conf = 0.65 * reg_score
        elif ac_cad is not None and ac_conf >= 0.42:
            raw_cad = ac_cad
            conf = 0.65 * ac_conf
        else:
            self._confidence = 0.0
            self._is_stable_walk = False
            return

        if self._cad_ema is None:
            self._cad_ema = raw_cad
        else:
            delta = max(-6.0, min(6.0, raw_cad - self._cad_ema))
            self._cad_ema += 0.15 * delta

        self._cadence_spm = round(self._cad_ema, 1)
        self._confidence = round(conf, 2)
        walk_dur = (t_now - self._walk_start_t) if self._walk_start_t is not None else 0.0
        self._is_stable_walk = (
            walk_dur >= 2.8
            and (
                (len(ivs) >= 4 and self._confidence >= 0.35)
                or (len(ivs) >= 3 and ac_conf >= 0.45 and self._confidence >= 0.40)
            )
        )
        if self._cadence_spm > 10.0 and v_comp_mps > 0.05:
            self._step_length_m = round(v_comp_mps / (self._cadence_spm / 60.0), 3)
        else:
            self._step_length_m = None

    def snapshot(self) -> GaitCadenceSnapshot:
        return GaitCadenceSnapshot(
            step_count=self._step_count,
            cadence_spm=self._cadence_spm,
            confidence=self._confidence,
            is_stable_walk=self._is_stable_walk,
            step_length_m=self._step_length_m,
            step_cv_pct=self._step_cv_pct,
            last_step_mono_ns=self._last_step_mono_ns,
            last_step_beat_async_ms=self._last_step_beat_async_ms,
            z_amp_cm=self._z_amp_cm,
        )

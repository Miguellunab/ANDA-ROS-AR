"""Detector causal de pasos y cadencia con el acelerómetro del IMU (1000 Hz en la placa).

Misma salida (``GaitCadenceSnapshot``) que el rastreador de pose del Mac, para reutilizar sin cambios el
``AdaptiveMetronomeController``. No usa la pose del motor: su oscilación vertical pierde pasos (ver la nota).
"""
from __future__ import annotations
import math
from collections import deque
from typing import Deque, List, Optional
import numpy as np
from anda_ar_v03.gait_cadence import BiquadButterworth, GaitCadenceSnapshot

FS_OUT = 100.0            # tasa tras diezmar por promedio (el IMU llega a ~1000 Hz)
INT_MIN, INT_MAX = 0.34, 1.75   # intervalos de paso válidos (s), como en el rastreador del Mac


class ImuStepTracker:
    def __init__(self, walk_rms: float = 0.22, min_prom_k: float = 0.55, gap_s: float = 0.25) -> None:
        self.walk_rms, self.min_prom_k, self.gap_s = walk_rms, min_prom_k, gap_s
        self._hp = BiquadButterworth("hp", FS_OUT, 0.6)
        self._lp = BiquadButterworth("lp", FS_OUT, 2.6)
        self.reset()

    def reset(self) -> None:
        self._hp.reset(); self._lp.reset()
        self._acc, self._n, self._t_acc = 0.0, 0, 0.0
        self._t_bin: Optional[float] = None
        self._buf: Deque[float] = deque(maxlen=int(FS_OUT * 1.5))   # 1,5 s de señal filtrada
        self._prev = [0.0, 0.0]; self._tprev = [0.0, 0.0]
        self._steps: Deque[float] = deque()
        self._walk_since: Optional[float] = None
        self._ema: Optional[float] = None
        self._cad: Optional[float] = None
        self._conf = 0.0; self._stable = False; self._cv: Optional[float] = None
        self.step_count = 0
        self._refrac = -1e9
        self._last_t: Optional[float] = None
        self._warm = 0

    # -- entrada: una muestra de aceleración (m/s²) con su tiempo (s)
    def push_imu(self, t_s: float, ax: float, ay: float, az: float) -> Optional[float]:
        """Devuelve el instante (s) de un paso detectado, o None."""
        if self._last_t is not None and (t_s - self._last_t > self.gap_s or t_s < self._last_t):
            fc = self.step_count; self.reset(); self.step_count = fc   # hueco de datos: reinicia el flujo
        self._last_t = t_s
        a = math.sqrt(ax * ax + ay * ay + az * az)
        if not math.isfinite(a):
            return None
        if self._t_bin is None:
            self._t_bin = t_s
        self._acc += a; self._n += 1; self._t_acc += t_s
        if t_s - self._t_bin < 1.0 / FS_OUT:
            return None
        v = self._acc / self._n; tc = self._t_acc / self._n
        self._acc, self._n, self._t_acc, self._t_bin = 0.0, 0, 0.0, t_s
        return self._push_bin(tc, v)

    def _push_bin(self, t: float, a: float) -> Optional[float]:
        if self._warm < 100:                     # 1 s de arranque de los filtros
            self._lp.step(self._hp.step(a - 9.8)); self._warm += 1
            return None
        x = self._lp.step(self._hp.step(a - 9.8))
        self._buf.append(x)
        rms = float(np.sqrt(np.mean(np.square(self._buf)))) if len(self._buf) >= 50 else 0.0
        walking = rms >= self.walk_rms
        if not walking:
            self._walk_since = None
            if self._steps and t - self._steps[-1] > 1.5:
                self._steps.clear(); self._cad = None; self._ema = None; self._conf = 0.0; self._cv = None
            self._stable = False
            self._shift(x, t); return None
        if self._walk_since is None:
            self._walk_since = t
        ev = None
        # máximo local del punto central (x_prev) con prominencia mínima ligada a la amplitud reciente
        if self._prev[0] < self._prev[1] >= x and self._prev[1] > self.min_prom_k * rms and t - self._refrac >= INT_MIN:
            ev = self._tprev[1]
            if self._steps and ev - self._steps[-1] > INT_MAX * 1.1:
                self._steps.clear()
            self._steps.append(ev); self.step_count += 1; self._refrac = ev
        self._shift(x, t)
        self._update(t)
        return ev

    def _shift(self, x: float, t: float) -> None:
        self._prev = [self._prev[1], x]; self._tprev = [self._tprev[1], t]

    def _update(self, t: float) -> None:
        while self._steps and t - self._steps[0] > 8.0:
            self._steps.popleft()
        times = list(self._steps)
        ivs = [d for d in (times[k] - times[k - 1] for k in range(1, len(times))) if INT_MIN <= d <= INT_MAX]
        if len(ivs) < 3:
            self._conf = 0.0; self._stable = False; self._cv = None; return
        med = float(np.median(ivs))
        inl = [d for d in ivs if abs(d - med) <= 0.35 * med] or ivs
        med_in = float(np.median(inl)); cv = float(np.std(inl) / med_in * 100.0)
        raw = 60.0 / med_in
        self._ema = raw if self._ema is None else self._ema + 0.25 * max(-6.0, min(6.0, raw - self._ema))
        self._cad = round(self._ema, 1); self._cv = round(cv, 1)
        self._conf = round(max(0.0, min(1.0, 1.0 - cv / 32.0)) * min(1.0, len(inl) / 5.0), 2)
        dur = t - self._walk_since if self._walk_since is not None else 0.0
        self._stable = dur >= 2.8 and len(inl) >= 4 and self._conf >= 0.35

    def snapshot(self) -> GaitCadenceSnapshot:
        return GaitCadenceSnapshot(step_count=self.step_count, cadence_spm=self._cad, confidence=self._conf,
                                   is_stable_walk=self._stable, step_length_m=None, step_cv_pct=self._cv,
                                   last_step_mono_ns=0, last_step_beat_async_ms=None, z_amp_cm=0.0)

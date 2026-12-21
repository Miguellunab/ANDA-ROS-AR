"""Estimador de rumbo de marcha robusto al balanceo lateral de la cabeza (ligero, causal, O(1) por tick).

Problema que resuelve: la posición de la cabeza (Carina 6DoF) oscila lateralmente con el ciclo de marcha
(~0.5 Hz a ~60 pasos/min, amplitud de decenas de mm). Una dirección calculada con el desplazamiento de una
ventana corta (0.45 s) mezcla ese balanceo con el avance real y, a velocidades lentas, el error angular
llega a decenas de grados.

Estrategia:
  * Ventana sincronizada con el ciclo completo de marcha (zancada = 2 pasos). El balanceo es periódico con
    el periodo de zancada; el desplazamiento extremo-extremo sobre exactamente un periodo lo cancela.
  * El periodo se toma de la cadencia IMU ya estimada por ``RealtimeMotionFilter`` (se mantiene si se pierde
    momentáneamente); sin cadencia se usa un periodo por defecto con mayor incertidumbre declarada.
  * Se devuelve una incertidumbre angular ``sigma_deg`` que crece cuando el avance es pequeño respecto al
    balanceo residual (marcha lenta, pasos cortos, periodo desconocido). La decisión de realinear usa esa
    incertidumbre en lugar de exigir un desplazamiento mínimo fijo.
Sin dependencias pesadas: deque + interpolación lineal.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from typing import Deque, Optional, Tuple

import numpy as np


@dataclass(frozen=True)
class HeadingObservation:
    """Rumbo estimado de desplazamiento con su incertidumbre."""

    dir_xy: Optional[np.ndarray]
    sigma_deg: float
    confidence: float
    window_s: float
    disp_m: float
    stride_s: float
    stride_source: str  # "imu" | "held" | "default"


_NO_OBS = HeadingObservation(None, 90.0, 0.0, 0.0, 0.0, 0.0, "default")


class GaitCycleHeadingEstimator:
    """Dirección de marcha sobre un ciclo completo, con incertidumbre dependiente de la velocidad."""

    def __init__(
        self,
        default_stride_s: float = 1.9,
        min_stride_s: float = 1.0,
        max_stride_s: float = 2.8,
        sway_amp_m: float = 0.05,
        min_window_s: float = 0.7,
        min_disp_m: float = 0.08,
        history_s: float = 4.0,
        gap_reset_s: float = 0.8,
        cadence_hold_s: float = 8.0,
        adaptive_window: bool = True,
        sigma_target_deg: float = 10.0,
    ) -> None:
        self.adaptive_window = bool(adaptive_window)
        self.sigma_target_deg = float(sigma_target_deg)
        self.default_stride_s = float(default_stride_s)
        self.min_stride_s = float(min_stride_s)
        self.max_stride_s = float(max_stride_s)
        self.sway_amp_m = float(sway_amp_m)
        self.min_window_s = float(min_window_s)
        self.min_disp_m = float(min_disp_m)
        self.history_s = float(history_s)
        self.gap_reset_s = float(gap_reset_s)
        self.cadence_hold_s = float(cadence_hold_s)
        self._hist: Deque[Tuple[float, float, float]] = deque()
        self._stride_s: Optional[float] = None
        self._stride_t: Optional[float] = None
        self._last_t: Optional[float] = None
        self._last_walk_t: Optional[float] = None
        self._fast: HeadingObservation = _NO_OBS

    def reset(self) -> None:
        self._hist.clear()
        self._stride_s = None
        self._stride_t = None
        self._last_t = None
        self._last_walk_t = None
        self._fast = _NO_OBS

    def forget_path(self) -> None:
        self._hist.clear()
        self._fast = _NO_OBS

    def note_cadence(self, t_now: float, cadence_spm: Optional[float]) -> None:
        """Actualiza el periodo de zancada (2 pasos) desde la cadencia IMU, con suavizado exponencial."""
        if cadence_spm is None or not math.isfinite(cadence_spm) or cadence_spm < 20.0:
            return
        meas = float(np.clip(120.0 / float(cadence_spm), self.min_stride_s, self.max_stride_s))
        if self._stride_s is None or self._stride_t is None:
            self._stride_s = meas
        else:
            dt = max(0.0, t_now - self._stride_t)
            alpha = 1.0 - math.exp(-dt / 1.5)
            self._stride_s += alpha * (meas - self._stride_s)
        self._stride_t = float(t_now)

    def _stride(self, t_now: float) -> Tuple[float, str, float]:
        """(periodo, fuente, incertidumbre relativa del periodo)."""
        if self._stride_s is not None and self._stride_t is not None:
            age = t_now - self._stride_t
            if age <= 2.0:
                return self._stride_s, "imu", 0.12
            if age <= self.cadence_hold_s:
                return self._stride_s, "held", 0.18
            return self._stride_s, "held", 0.30
        return self.default_stride_s, "default", 0.30

    def _point_at(self, t_q: float) -> Optional[np.ndarray]:
        h = self._hist
        if len(h) < 2 or t_q < h[0][0]:
            return None
        prev = h[0]
        for cur in h:
            if cur[0] >= t_q:
                span = cur[0] - prev[0]
                if span <= 1e-9:
                    return np.array([cur[1], cur[2]], dtype=np.float64)
                w = (t_q - prev[0]) / span
                return np.array(
                    [prev[1] + w * (cur[1] - prev[1]), prev[2] + w * (cur[2] - prev[2])], dtype=np.float64
                )
            prev = cur
        return np.array([h[-1][1], h[-1][2]], dtype=np.float64)

    def _observe(
        self, t: float, window: float, stride_s: float, source: str, delta: float
    ) -> HeadingObservation:
        if window < self.min_window_s:
            return _NO_OBS
        p0 = self._point_at(t - window)
        if p0 is None:
            return _NO_OBS
        d = np.array([self._hist[-1][1], self._hist[-1][2]], dtype=np.float64) - p0
        dist = float(np.hypot(d[0], d[1]))
        if dist < self.min_disp_m:
            return _NO_OBS
        # Error lateral residual esperado: balanceo no cancelado por fase parcial + incertidumbre del periodo.
        phase_resid = abs(math.sin(math.pi * window / stride_s))
        lat_err = 2.0 * self.sway_amp_m * (phase_resid + math.pi * delta)
        sigma = math.degrees(math.atan2(lat_err, dist))
        conf = float(np.clip(1.0 - sigma / 30.0, 0.0, 1.0))
        return HeadingObservation(d / dist, sigma, conf, window, dist, stride_s, source)

    def update(self, t_now: float, xy: np.ndarray, walking: bool) -> HeadingObservation:
        """Observación de ciclo completo (rumbo fino). Ver ``fast_observation`` para el rumbo rápido."""
        self._fast = _NO_OBS
        return self._update(t_now, xy, walking)

    @property
    def fast_observation(self) -> HeadingObservation:
        """Observación de media zancada del último ``update``: más ruidosa pero más rápida ante giros amplios."""
        return self._fast

    def _update(self, t_now: float, xy: np.ndarray, walking: bool) -> HeadingObservation:
        t = float(t_now)
        if self._last_t is not None and t < self._last_t:
            self._hist.clear()
        self._last_t = t
        if not walking:
            if self._last_walk_t is not None and (t - self._last_walk_t) > self.gap_reset_s:
                self._hist.clear()
            return _NO_OBS
        self._last_walk_t = t
        if self._hist and (t - self._hist[-1][0]) > self.gap_reset_s:
            self._hist.clear()
        if not self._hist or t > self._hist[-1][0]:
            self._hist.append((t, float(xy[0]), float(xy[1])))
        while len(self._hist) > 2 and (t - self._hist[0][0]) > self.history_s:
            self._hist.popleft()

        stride_s, source, delta = self._stride(t)
        avail = t - self._hist[0][0]
        self._fast = self._observe(
            t, min(max(0.5 * stride_s, self.min_window_s + 0.2), avail), stride_s, source, delta
        )
        obs = self._observe(t, min(stride_s, avail), stride_s, source, delta)
        if self.adaptive_window:
            # Ventana adaptativa: a mayor avance por zancada basta una ventana más corta (menos retardo) con la
            # misma incertidumbre angular. Se elige la más corta de {0.5, 0.75, 1.0} zancadas con sigma <= objetivo.
            for frac in (0.5, 0.75):
                cand = self._observe(t, min(frac * stride_s, avail), stride_s, source, delta)
                if cand.dir_xy is not None and cand.sigma_deg <= self.sigma_target_deg:
                    return cand
        return obs

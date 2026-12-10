"""Métricas de estabilidad y respuesta del rumbo de pista (comparación antes/después sobre datos grabados).

Referencia ("proxy"): rumbo del recorrido promediado sobre ciclos de marcha, obtenido con ventanas NO causales
(media de posición en [t-1.5, t] frente a media en [t, t+1.5]). No es una verdad terreno: es una estimación
del rumbo medio del cuerpo libre del balanceo, usada solo para juzgar si una realineación era necesaria.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Dict, List, Optional, Tuple

import numpy as np

from anda_ar_v03.heading_replay import HeadingTrace

PROXY_HALF_S = 1.5
UNNECESSARY_DEG = 25.0


def wrap(a):
    return (np.asarray(a, dtype=np.float64) + 180.0) % 360.0 - 180.0


def proxy_series(tr: HeadingTrace, t_end: Optional[float] = None) -> np.ndarray:
    """Rumbo proxy (deg) en cada step; NaN donde no hay ±1.5 s de datos, tracking válido y avance suficiente."""
    t = np.asarray(tr.t, dtype=np.float64)
    pos = np.asarray(tr.pos, dtype=np.float64)
    ok = np.asarray(tr.pose_ok, dtype=bool)
    n = len(t)
    out = np.full(n, np.nan)
    if n < 10:
        return out
    cx = np.concatenate([[0.0], np.cumsum(pos[:, 0])])
    cy = np.concatenate([[0.0], np.cumsum(pos[:, 1])])
    lo_idx = np.searchsorted(t, t - PROXY_HALF_S, side="left")
    hi_idx = np.searchsorted(t, t + PROXY_HALF_S, side="right")
    for k in range(n):
        if t[k] - PROXY_HALF_S < t[0] or t[k] + PROXY_HALF_S > t[-1]:
            continue
        a, b, c = lo_idx[k], k + 1, hi_idx[k]
        if b - a < 5 or c - k < 5 or not (ok[a:c].all()):
            continue
        before = np.array([cx[b] - cx[a], cy[b] - cy[a]]) / (b - a)
        after = np.array([cx[c] - cx[k], cy[c] - cy[k]]) / (c - k)
        d = after - before
        if np.hypot(d[0], d[1]) < 0.12:
            continue
        out[k] = math.degrees(math.atan2(d[1], d[0]))
    return out


@dataclass
class HeadingMetrics:
    duration_s: float
    walk_s: float
    path_m: float
    n_realign: int
    n_unnecessary: int
    n_flipflop: int
    track_travel_deg: float
    travel_deg_per_m: float
    err_mean_deg: float
    err_rms_deg: float
    err_p90_deg: float
    n_turns: int
    turn_resp_s: List[float]

    def as_dict(self) -> Dict[str, object]:
        d = dict(self.__dict__)
        d["turn_resp_median_s"] = float(np.median(self.turn_resp_s)) if self.turn_resp_s else None
        return d


def _turn_events(t: np.ndarray, prox: np.ndarray) -> List[Tuple[float, float]]:
    """(t_mid, heading_after) de giros reales: cambio >=45° del proxy en 3 s, agrupados."""
    out: List[Tuple[float, float]] = []
    n = len(t)
    if n < 20:
        return out
    step = 3
    idx = np.arange(0, n, step)
    tt = t[idx]
    pp = prox[idx]
    lag = int(round(3.0 / (t[1] - t[0]) / step))
    k = lag
    while k < len(tt):
        a, b = pp[k - lag], pp[k]
        if not (np.isnan(a) or np.isnan(b)) and abs(float(wrap(b - a))) >= 45.0:
            j = k
            while j + 1 < len(tt) and not np.isnan(pp[j + 1]) and abs(float(wrap(pp[j + 1] - pp[j]))) > 0.0 and j - k < 3 * lag:
                if abs(float(wrap(pp[j + 1] - b))) < 8.0 and j > k:
                    break
                j += 1
            after = float(pp[min(j, len(tt) - 1)])
            before = float(pp[k - lag])
            # instante de cruce del 50 %
            half = abs(float(wrap(after - before))) * 0.5
            t_mid = float(tt[k])
            for q in range(k - lag, min(j, len(tt) - 1) + 1):
                if not np.isnan(pp[q]) and abs(float(wrap(pp[q] - before))) >= half:
                    t_mid = float(tt[q])
                    break
            out.append((t_mid, after))
            k = j + lag
        else:
            k += 1
    return out


def compute_metrics(tr: HeadingTrace, t_lo: float = 0.0, t_hi: Optional[float] = None) -> HeadingMetrics:
    t = np.asarray(tr.t, dtype=np.float64)
    hi = float(t[-1]) if t_hi is None else float(t_hi)
    track = np.asarray(tr.track_deg, dtype=np.float64)
    prox = proxy_series(tr)
    walking = np.array([m == "WALKING" for m in tr.motion], dtype=bool)
    sel = (t >= t_lo) & (t <= hi)
    pos = np.asarray(tr.pos, dtype=np.float64)
    ok = np.asarray(tr.pose_ok, dtype=bool)
    dpos = np.hypot(np.diff(pos[:, 0], prepend=pos[0, 0]), np.diff(pos[:, 1], prepend=pos[0, 1]))
    path_m = float(dpos[sel & ok & walking].sum())

    # realineaciones dentro del rango
    ev = [(ti, hd) for ti, hd in zip(tr.realign_t, tr.realign_deg) if t_lo <= ti <= hi]
    n_unnec = 0
    flips = 0
    prev_sign = 0
    prev_t = -1e9
    for ti, hd in ev:
        k = max(1, int(np.searchsorted(t, ti)))
        before = track[k - 1]
        win = (t >= ti - 1.0) & (t <= ti + 2.0)
        pv = prox[win]
        pv = pv[~np.isnan(pv)]
        if pv.size and np.max(np.abs(wrap(pv - before))) < UNNECESSARY_DEG:
            n_unnec += 1
        sgn = 1 if float(wrap(hd - before)) >= 0 else -1
        if prev_sign != 0 and sgn != prev_sign and (ti - prev_t) <= 3.0:
            flips += 1
        prev_sign, prev_t = sgn, ti

    # viaje angular del rumbo de pista (oscilación visible)
    dt_track = np.abs(wrap(np.diff(track, prepend=track[0])))
    travel = float(dt_track[sel & ok].sum())

    m = sel & walking & ok & ~np.isnan(prox)
    err = np.abs(wrap(track[m] - prox[m])) if m.any() else np.array([np.nan])

    turns = [(tm, af) for tm, af in _turn_events(t, prox) if t_lo <= tm <= hi]
    resp: List[float] = []
    for tm, after in turns:
        k0 = int(np.searchsorted(t, tm - 2.0))
        got: Optional[float] = None
        for k in range(k0, len(t)):
            if t[k] > tm + 6.0 or t[k] > hi:
                break
            if abs(float(wrap(track[k] - after))) <= 25.0:
                got = float(t[k] - tm)
                break
        resp.append(got if got is not None else 6.0)
    return HeadingMetrics(
        duration_s=float(hi - t_lo),
        walk_s=float(np.sum(sel & walking) * (t[1] - t[0])),
        path_m=path_m,
        n_realign=len(ev),
        n_unnecessary=n_unnec,
        n_flipflop=flips,
        track_travel_deg=travel,
        travel_deg_per_m=travel / path_m if path_m > 0.5 else float("nan"),
        err_mean_deg=float(np.nanmean(err)),
        err_rms_deg=float(np.sqrt(np.nanmean(err**2))),
        err_p90_deg=float(np.nanpercentile(err, 90)),
        n_turns=len(turns),
        turn_resp_s=resp,
    )

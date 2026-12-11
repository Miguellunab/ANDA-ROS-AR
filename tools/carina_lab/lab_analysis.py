#!/usr/bin/env python3
"""Analisis de pose Carina para el laboratorio UNO Q (se ejecuta en el Mac, solo numpy).

Lee dos tipos de entrada:
  * sesiones ANDA (``poses.jsonl`` de macOS o UNO Q, 30-60 Hz, con ``imu_agg``),
  * trazas del laboratorio (``trace/*.bin`` de ``carina_probe`` / ``anda_ar_linux --trace``), ver ``lab_trace.py``.

La pregunta central: ¿la traslacion que entrega Carina es coherente con la aceleracion que mide su propia IMU?
Una pose bien anclada al mundo produce una segunda derivada de posicion que coincide (salvo ruido) con la
aceleracion de la IMU rotada al mundo y sin gravedad.  Una correccion visual tardia aparece como un pico de
residuo (la posicion "salta" sin fuerza fisica que lo explique).  El mismo calculo sobre sesiones macOS da la
referencia del comportamiento deseado.

Uso:
  python3 lab_analysis.py SESION [SESION ...] [--json salida.json] [--rate 30]
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
from dataclasses import dataclass, field
from typing import Dict, List, Optional

import numpy as np

G = 9.80665


# ---------------------------------------------------------------------------------------------------------- utilidades
def quat_to_mat(q: np.ndarray) -> np.ndarray:
    """q = [w, x, y, z] (N,4) -> (N,3,3)."""
    q = np.asarray(q, dtype=np.float64)
    n = np.linalg.norm(q, axis=-1, keepdims=True)
    n[n == 0] = 1.0
    w, x, y, z = np.moveaxis(q / n, -1, 0)
    r = np.empty(q.shape[:-1] + (3, 3))
    r[..., 0, 0] = 1 - 2 * (y * y + z * z)
    r[..., 0, 1] = 2 * (x * y - z * w)
    r[..., 0, 2] = 2 * (x * z + y * w)
    r[..., 1, 0] = 2 * (x * y + z * w)
    r[..., 1, 1] = 1 - 2 * (x * x + z * z)
    r[..., 1, 2] = 2 * (y * z - x * w)
    r[..., 2, 0] = 2 * (x * z - y * w)
    r[..., 2, 1] = 2 * (y * z + x * w)
    r[..., 2, 2] = 1 - 2 * (x * x + y * y)
    return r


def kabsch(u: np.ndarray, v: np.ndarray) -> np.ndarray:
    """R que minimiza sum ||R u_i - v_i||^2."""
    h = u.T @ v
    uu, _, vt = np.linalg.svd(h)
    d = np.sign(np.linalg.det(vt.T @ uu.T))
    dm = np.diag([1.0, 1.0, d])
    return vt.T @ dm @ uu.T


def pct(a, q):
    a = np.asarray(a, dtype=np.float64)
    a = a[np.isfinite(a)]
    return float(np.percentile(a, q)) if a.size else float("nan")


def rms(a):
    a = np.asarray(a, dtype=np.float64)
    a = a[np.isfinite(a)]
    return float(np.sqrt(np.mean(a * a))) if a.size else float("nan")


def moving_mean(x: np.ndarray, n: int) -> np.ndarray:
    """Media movil centrada (bordes con ventana recortada). x: (N,) o (N,D)."""
    if n <= 1:
        return x.copy()
    x2 = x if x.ndim == 2 else x[:, None]
    c = np.cumsum(np.vstack([np.zeros((1, x2.shape[1])), x2]), axis=0)
    out = np.empty_like(x2, dtype=np.float64)
    h = n // 2
    N = x2.shape[0]
    for i in range(N):
        a, b = max(0, i - h), min(N, i + h + 1)
        out[i] = (c[b] - c[a]) / (b - a)
    return out if x.ndim == 2 else out[:, 0]


# ---------------------------------------------------------------------------------------------------------- carga
@dataclass
class PoseSeries:
    name: str
    platform: str
    t: np.ndarray            # s, reloj monotono de la plataforma
    gen: np.ndarray
    status: np.ndarray
    pos: np.ndarray          # (N,3) posicion cruda de Carina (marco GL del SDK: x der, y arriba, z atras)
    quat: np.ndarray         # (N,4) w,x,y,z
    acc_mean: np.ndarray     # (N,3) aceleracion media de la IMU en el intervalo previo (cuerpo), m/s^2
    gyr_rms: np.ndarray      # (N,)
    imu_n: np.ndarray        # (N,) muestras IMU agregadas en el intervalo
    imu_count: np.ndarray
    stereo_count: np.ndarray
    meta: Dict = field(default_factory=dict)


def load_anda_session(path: str) -> PoseSeries:
    rows = []
    with open(os.path.join(path, "poses.jsonl")) as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            try:
                rows.append(json.loads(line))
            except json.JSONDecodeError:
                continue
    meta = {}
    mp = os.path.join(path, "meta.json")
    if os.path.exists(mp):
        with open(mp) as fh:
            meta = json.load(fh)
    platform = "unoq" if "unoq" in str(meta.get("version", "")) else "macos"
    t = np.array([r["mono_ns"] for r in rows], dtype=np.float64) * 1e-9
    raw = np.array([r.get("raw_pose", r["pose"]) for r in rows], dtype=np.float64)
    agg = np.array([(r.get("imu_agg") or [0, 0, 0, 0, 0, 0]) + [0] * (6 - len(r.get("imu_agg") or [])) for r in rows],
                   dtype=np.float64)
    return PoseSeries(
        name=os.path.basename(os.path.normpath(path)),
        platform=platform,
        t=t - t[0],
        gen=np.array([r.get("gen", 1) for r in rows]),
        status=np.array([r.get("status", 1) for r in rows]),
        pos=raw[:, :3],
        quat=raw[:, 3:7],
        acc_mean=agg[:, :3],
        gyr_rms=agg[:, 3],
        imu_n=agg[:, 5],
        imu_count=np.array([r.get("imu_count", 0) for r in rows], dtype=np.float64),
        stereo_count=np.array([r.get("stereo_count", 0) for r in rows], dtype=np.float64),
        meta=meta,
    )


def decimate_to(ps: PoseSeries, rate_hz: float) -> PoseSeries:
    """Submuestrea a ~rate_hz conservando muestras reales (sin interpolar) y re-agregando la IMU."""
    if ps.t.size < 3:
        return ps
    dt_med = float(np.median(np.diff(ps.t)))
    if dt_med <= 0 or 1.0 / dt_med <= rate_hz * 1.3:
        return ps
    keep = [0]
    period = 1.0 / rate_hz
    for i in range(1, ps.t.size):
        if ps.t[i] - ps.t[keep[-1]] >= period - dt_med / 2 or ps.status[i] != ps.status[keep[-1]] or ps.gen[i] != ps.gen[keep[-1]]:
            keep.append(i)
    keep = np.array(keep)
    # re-agrega la media de aceleracion ponderada por numero de muestras entre puntos conservados
    acc = np.zeros((keep.size, 3))
    gyr = np.zeros(keep.size)
    nn = np.zeros(keep.size)
    for j in range(keep.size):
        a = keep[j - 1] + 1 if j > 0 else keep[0]
        b = keep[j] + 1
        w = ps.imu_n[a:b]
        if w.sum() > 0:
            acc[j] = (ps.acc_mean[a:b] * w[:, None]).sum(0) / w.sum()
            gyr[j] = math.sqrt(float((ps.gyr_rms[a:b] ** 2 * w).sum() / w.sum()))
            nn[j] = w.sum()
        else:
            acc[j] = ps.acc_mean[keep[j]]
            gyr[j] = ps.gyr_rms[keep[j]]
    return PoseSeries(ps.name, ps.platform, ps.t[keep], ps.gen[keep], ps.status[keep], ps.pos[keep], ps.quat[keep],
                      acc, gyr, nn, ps.imu_count[keep], ps.stereo_count[keep], ps.meta)


# ---------------------------------------------------------------------------------------------------------- analisis
def valid_runs(ps: PoseSeries, max_gap_s: float = 0.075, min_len: int = 12) -> List[np.ndarray]:
    """Tramos contiguos con status==0, misma generacion y sin huecos."""
    ok = ps.status == 0
    runs, cur = [], []
    for i in range(ps.t.size):
        if ok[i] and cur and (ps.t[i] - ps.t[cur[-1]] <= max_gap_s) and ps.gen[i] == ps.gen[cur[-1]]:
            cur.append(i)
        else:
            if len(cur) >= min_len:
                runs.append(np.array(cur))
            cur = [i] if ok[i] else []
    if len(cur) >= min_len:
        runs.append(np.array(cur))
    return runs


def fit_imu_to_body(ps: PoseSeries, runs: List[np.ndarray]) -> Optional[np.ndarray]:
    """Rotacion fija IMU->cuerpo del SDK estimada con la gravedad en tramos casi quietos."""
    us, vs = [], []
    for r in runs:
        for i in r:
            f = ps.acc_mean[i]
            nf = np.linalg.norm(f)
            if ps.imu_n[i] <= 0 or not (G - 0.6 < nf < G + 0.6) or ps.gyr_rms[i] > 0.25:
                continue
            rwb = quat_to_mat(ps.quat[i])
            us.append(f / nf)
            vs.append(rwb.T @ np.array([0.0, 1.0, 0.0]))
    if len(us) < 30:
        return None
    return kabsch(np.array(us), np.array(vs))


@dataclass
class ConsistencyResult:
    n: int = 0
    resid_rms: float = float("nan")
    resid_p95: float = float("nan")
    vio_acc_rms: float = float("nan")
    imu_acc_rms: float = float("nan")
    corr: float = float("nan")
    snaps_per_min: float = float("nan")
    snap_disp_mm_p95: float = float("nan")
    lag_ms: float = float("nan")


def consistency(ps: PoseSeries, runs: List[np.ndarray], r_bi: np.ndarray, mask_fn=None,
                snap_thresh: float = 8.0) -> ConsistencyResult:
    """Residuo entre aceleracion VIO (2a diferencia de posicion) y aceleracion IMU (mundo, sin g)."""
    vio, imu, dts, tt = [], [], [], []
    for r in runs:
        if r.size < 4:
            continue
        p = ps.pos[r]
        t = ps.t[r]
        for k in range(2, r.size):
            i0, i1, i2 = r[k - 2], r[k - 1], r[k]
            d1 = t[k - 1] - t[k - 2]
            d2 = t[k] - t[k - 1]
            if d1 <= 0.005 or d2 <= 0.005:
                continue
            if mask_fn is not None and not mask_fn(i1):
                continue
            v1 = (p[k - 1] - p[k - 2]) / d1
            v2 = (p[k] - p[k - 1]) / d2
            a_vio = (v2 - v1) / (0.5 * (d1 + d2))
            # IMU: media de los dos intervalos que cubren la 2a diferencia, rotada al mundo con la pose media
            n1, n2 = ps.imu_n[i1], ps.imu_n[i2]
            if n1 <= 0 or n2 <= 0:
                continue
            f1 = quat_to_mat(ps.quat[i0]) @ (r_bi @ ps.acc_mean[i1]) * 0.5 + quat_to_mat(ps.quat[i1]) @ (r_bi @ ps.acc_mean[i1]) * 0.5
            f2 = quat_to_mat(ps.quat[i1]) @ (r_bi @ ps.acc_mean[i2]) * 0.5 + quat_to_mat(ps.quat[i2]) @ (r_bi @ ps.acc_mean[i2]) * 0.5
            a_imu = 0.5 * (f1 + f2) - np.array([0.0, G, 0.0])
            vio.append(a_vio)
            imu.append(a_imu)
            dts.append(0.5 * (d1 + d2))
            tt.append(ps.t[i1])
    res = ConsistencyResult()
    if len(vio) < 20:
        return res
    vio = np.array(vio)
    imu = np.array(imu)
    dts = np.array(dts)
    tt = np.array(tt)
    # quita el sesgo medio (offset del acelerometro) antes de comparar
    imu = imu - np.mean(imu - vio, axis=0)
    resid = vio - imu
    rn = np.linalg.norm(resid, axis=1)
    res.n = int(rn.size)
    res.resid_rms = rms(rn)
    res.resid_p95 = pct(rn, 95)
    res.vio_acc_rms = rms(np.linalg.norm(vio, axis=1))
    res.imu_acc_rms = rms(np.linalg.norm(imu, axis=1))
    a = (vio - vio.mean(0)).ravel()
    b = (imu - imu.mean(0)).ravel()
    res.corr = float(np.dot(a, b) / (np.linalg.norm(a) * np.linalg.norm(b) + 1e-12))
    dur_min = (dts.sum()) / 60.0
    snaps = rn > snap_thresh
    res.snaps_per_min = float(snaps.sum() / dur_min) if dur_min > 0 else float("nan")
    res.snap_disp_mm_p95 = pct(rn[snaps] * dts[snaps] ** 2 * 1000.0, 95) if snaps.any() else 0.0
    # retardo VIO respecto a IMU (correlacion cruzada en el eje vertical, +- 200 ms)
    dt = float(np.median(dts))
    lags = range(-int(0.2 / dt), int(0.2 / dt) + 1)
    best, best_c = 0, -2.0
    for L in lags:
        if L >= 0:
            x, y = vio[L:, 1], imu[: vio.shape[0] - L, 1]
        else:
            x, y = vio[:L, 1], imu[-L:, 1]
        if x.size < 20:
            continue
        c = float(np.corrcoef(x, y)[0, 1])
        if c > best_c:
            best, best_c = L, c
    res.lag_ms = best * dt * 1000.0
    return res


def walking_mask(ps: PoseSeries, runs: List[np.ndarray], min_speed: float = 0.35, win_s: float = 1.0):
    """Marca muestras con velocidad horizontal media (1 s) por encima de min_speed."""
    speed = np.full(ps.t.size, np.nan)
    for r in runs:
        t = ps.t[r]
        p = ps.pos[r]
        for k, i in enumerate(r):
            a = np.searchsorted(t, t[k] - win_s / 2)
            b = np.searchsorted(t, t[k] + win_s / 2) - 1
            if b > a and t[b] - t[a] > 0.5 * win_s:
                d = p[b] - p[a]
                speed[i] = math.hypot(d[0], d[2]) / (t[b] - t[a])
    walking = speed > min_speed
    still = (speed < 0.05)
    return walking, still, speed


def hf_translation(ps: PoseSeries, runs: List[np.ndarray], mask: np.ndarray, win_s: float = 0.5) -> Dict[str, float]:
    """Traslacion de alta frecuencia: posicion menos su media movil de ``win_s`` (mm), por eje GL."""
    out = {"x": [], "y": [], "z": []}
    for r in runs:
        if r.size < 10:
            continue
        dt = float(np.median(np.diff(ps.t[r])))
        n = max(3, int(round(win_s / dt)) | 1)
        hp = ps.pos[r] - moving_mean(ps.pos[r], n)
        m = mask[r]
        for j, ax in enumerate("xyz"):
            out[ax].extend((hp[m, j] * 1000.0).tolist())
    return {f"hf_{ax}_mm_rms": rms(v) for ax, v in out.items()}


def summarize(ps: PoseSeries, rate: float) -> Dict:
    raw_rate = 1.0 / float(np.median(np.diff(ps.t))) if ps.t.size > 2 else float("nan")
    d = decimate_to(ps, rate)
    runs = valid_runs(d)
    out: Dict = {
        "session": ps.name,
        "platform": ps.platform,
        "version": ps.meta.get("version"),
        "performance": ps.meta.get("performance"),
        "duration_s": float(ps.t[-1]) if ps.t.size else 0.0,
        "pose_rate_hz_raw": raw_rate,
        "pose_rate_hz_used": 1.0 / float(np.median(np.diff(d.t))) if d.t.size > 2 else float("nan"),
        "valid_frac": float(np.mean(d.status == 0)) if d.t.size else 0.0,
        "gens": sorted(set(int(g) for g in d.gen.tolist())),
    }
    # tasas IMU/estereo desde los contadores acumulados (tramos validos)
    if ps.t.size > 10:
        dtc = np.diff(ps.t)
        di = np.diff(ps.imu_count)
        ds = np.diff(ps.stereo_count)
        good = (dtc > 0) & (di >= 0) & (ds >= 0)
        out["imu_hz"] = float(di[good].sum() / dtc[good].sum())
        out["stereo_hz"] = float(ds[good].sum() / dtc[good].sum())
        # ventanas de 1 s con IMU congelada (contador sin cambio) mientras el estereo avanza
        frozen = 0
        t0 = 0.0
        while t0 < ps.t[-1] - 1.0:
            a, b = np.searchsorted(ps.t, t0), np.searchsorted(ps.t, t0 + 1.0) - 1
            if b > a and ps.imu_count[b] == ps.imu_count[a] and ps.stereo_count[b] > ps.stereo_count[a]:
                frozen += 1
            t0 += 1.0
        out["imu_frozen_stereo_alive_s"] = frozen
    r_bi = fit_imu_to_body(d, runs)
    if r_bi is None:
        out["note"] = "sin muestras quietas suficientes para estimar IMU->cuerpo"
        return out
    ang = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(r_bi) - 1) / 2))))
    out["imu_to_body_angle_deg"] = ang
    walking, still, speed = walking_mask(d, runs)
    out["walking_s"] = float(np.sum(np.diff(d.t, prepend=d.t[0])[walking]))
    out["still_s"] = float(np.sum(np.diff(d.t, prepend=d.t[0])[still]))
    out["walk_speed_med"] = pct(speed[walking], 50)
    for label, m in (("walk", walking), ("still", still), ("all", np.ones_like(walking))):
        c = consistency(d, runs, r_bi, mask_fn=(lambda i, m=m: bool(m[i])))
        out[f"{label}_consistency"] = c.__dict__
        out[f"{label}_hf"] = hf_translation(d, runs, m)
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("sessions", nargs="+")
    ap.add_argument("--rate", type=float, default=30.0, help="frecuencia comun de comparacion (Hz)")
    ap.add_argument("--json", default="")
    a = ap.parse_args(argv)
    res = []
    for s in a.sessions:
        try:
            ps = load_anda_session(s)
        except FileNotFoundError:
            print(f"{s}: sin poses.jsonl", file=sys.stderr)
            continue
        r = summarize(ps, a.rate)
        res.append(r)
        wc = r.get("walk_consistency", {})
        sc = r.get("still_consistency", {})
        print(f"{r['session']:<28} {r['platform']:<5} {r.get('performance') or '-':<9} "
              f"valid={r['valid_frac']*100:5.1f}% walk={r.get('walking_s', 0):5.1f}s "
              f"| walk resid rms={wc.get('resid_rms', float('nan')):5.2f} p95={wc.get('resid_p95', float('nan')):5.2f} "
              f"corr={wc.get('corr', float('nan')):5.2f} snaps/min={wc.get('snaps_per_min', float('nan')):5.1f} "
              f"lag={wc.get('lag_ms', float('nan')):5.0f}ms "
              f"| still resid={sc.get('resid_rms', float('nan')):5.2f} "
              f"| hf walk y={r.get('walk_hf', {}).get('hf_y_mm_rms', float('nan')):5.1f} "
              f"x={r.get('walk_hf', {}).get('hf_x_mm_rms', float('nan')):5.1f} z={r.get('walk_hf', {}).get('hf_z_mm_rms', float('nan')):5.1f}mm")
    if a.json:
        with open(a.json, "w") as fh:
            json.dump(res, fh, indent=1, default=float)
    return 0


if __name__ == "__main__":
    sys.exit(main())

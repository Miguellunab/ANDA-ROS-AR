#!/usr/bin/env python3
"""Replay de estimadores de traslacion sobre trazas del laboratorio Carina y metricas comparables.

No hay verdad absoluta en la placa, asi que las metricas separan bandas de frecuencia:

* **Alta frecuencia (3-20 Hz).** Ahi la doble integral de la IMU es fiable (el sesgo y la deriva son de baja
  frecuencia y el filtro paso banda de fase cero los elimina). Todo desplazamiento de la pose en esa banda que
  la IMU no ve no es movimiento fisico: es error que llega al render. ``hf_err_mm`` = RMS de
  BP(estimador) - BP(doble integral IMU). Es la medida directa del "anclaje que se mueve con cada paso".
  Ojo: la fusion usa la IMU, asi que en esta banda gana por construccion; la medida dice cuanto del error del
  SDK se elimina, no que la fusion sea perfecta (para eso esta la prueba sintetica, sf_synthetic.py).
* **Salto por paso.** Pico a pico de ese error en ventanas de 0,5 s (p95) en mm y en pixeles para un punto del
  suelo a 1,8 m (44,5 grados de campo horizontal sobre 1920 px).
* **Baja frecuencia (<1 Hz).** ``lf_dev_mm``: |LP(estimador - Carina)|, p95 y maximo. Una fusion honesta no se
  separa de Carina: si Carina deriva, la fusion deriva igual (no oculta errores).
* **Retardo, ganancia y correlacion en la marcha (0,7-3 Hz)** frente a la doble integral IMU, que en esa banda
  es el movimiento fisico real (en las sesiones largas Carina e IMU coinciden ahi: c = 0,74-0,88, desfase ~0).
  Retardo ~0 y ganancia ~1 significan que el movimiento real llega entero y a tiempo al render; el suavizado
  artificial (EMA) aparece con decenas de ms de retardo.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
from typing import Dict, List

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from sf_data import G, Run, apply_divergence_guard, load, quat_to_mat  # noqa: E402
from sf_estimators import R_BI_DEFAULT, Out, make, quat_to_mat1, so3_exp, so3_log  # noqa: E402

FS = 200.0             # rejilla comun para las metricas
PX_PER_M_AT_1M8 = 1920 / 44.5 * math.degrees(1 / 1.8)   # px por metro de error lateral a 1,8 m (~1370)


# ------------------------------------------------------------------------------------------- filtros fase cero
def _butter2(fc: float, fs: float, kind: str):
    """Coeficientes biquad Butterworth (RBJ) de 2o orden."""
    w0 = 2 * math.pi * fc / fs
    alpha = math.sin(w0) / (2 * math.sqrt(0.5))
    c = math.cos(w0)
    if kind == "low":
        b = [(1 - c) / 2, 1 - c, (1 - c) / 2]
    else:
        b = [(1 + c) / 2, -(1 + c), (1 + c) / 2]
    a = [1 + alpha, -2 * c, 1 - alpha]
    return [x / a[0] for x in b], [x / a[0] for x in a]


def _lfilter(b, a, x):
    y = np.zeros_like(x)
    x1 = x2 = y1 = y2 = 0.0
    x = np.asarray(x, float)
    out = np.empty_like(x)
    # vectorizado por columnas
    if x.ndim == 1:
        x = x[:, None]
        out = out[:, None]
    x1 = np.zeros(x.shape[1]); x2 = x1.copy(); y1 = x1.copy(); y2 = x1.copy()
    for i in range(x.shape[0]):
        xi = x[i]
        yi = b[0] * xi + b[1] * x1 + b[2] * x2 - a[1] * y1 - a[2] * y2
        out[i] = yi
        x2, x1, y2, y1 = x1, xi, y1, yi
    return out[:, 0] if out.shape[1] == 1 else out


def filtfilt(x, fc, fs, kind, order=2):
    """Butterworth de fase cero; order=2 -> un biquad ida y vuelta (4o orden efectivo)."""
    b, a = _butter2(fc, fs, kind)
    pad = min(len(x) - 1, int(fs / fc * 2))
    xp = np.concatenate([2 * x[0] - x[pad:0:-1], x, 2 * x[-1] - x[-2:-pad - 2:-1]], axis=0) if pad > 0 else x
    y = _lfilter(b, a, xp)
    y = _lfilter(b, a, y[::-1])[::-1]
    return y[pad:pad + len(x)] if pad > 0 else y


def bandpass(x, lo, hi, fs):
    return filtfilt(filtfilt(x, hi, fs, "low"), lo, fs, "high")


# ------------------------------------------------------------------------------------------- replay
def replay(run: Run, est, with_render: bool = True) -> Dict[str, np.ndarray]:
    """Alimenta el estimador con IMU y poses en el orden de llegada real."""
    ev_imu = np.argsort(run.imu_arr, kind="stable")
    imu_arr = run.imu_arr[ev_imu]
    n = len(run.pos)
    out_pos = np.full((n, 3), np.nan)
    out_vel = np.full((n, 3), np.nan)
    out_q = np.full((n, 4), np.nan)
    out_w = np.full((n, 3), np.nan)
    flags = np.zeros(n, int)
    valid = np.zeros(n, bool)
    k = 0
    t_cpu = 0.0
    for i in range(n):
        req = run.pose_req[i]
        while k < len(imu_arr) and imu_arr[k] <= req:
            j = ev_imu[k]
            est.imu(run.imu_t[j], run.acc[j], run.gyr[j])
            k += 1
        c0 = time.perf_counter()
        o: Out = est.pose(run.pose_t[i], run.pos[i], run.quat[i], int(run.status[i]), int(run.gen[i]))
        t_cpu += time.perf_counter() - c0
        out_pos[i], out_vel[i], out_q[i], out_w[i], flags[i], valid[i] = o.pos, o.vel, o.quat, o.omega_b, o.flags, o.valid
    return {"pos": out_pos, "vel": out_vel, "quat": out_q, "omega": out_w, "flags": flags, "valid": valid,
            "cpu_s": t_cpu}


# ------------------------------------------------------------------------------------------- referencia IMU
def segments(run: Run, min_len_s: float = 3.0, max_gap: float = 0.08) -> List[np.ndarray]:
    ok = run.status == 0
    segs, cur = [], []
    for i in range(len(run.pos)):
        if ok[i] and cur and run.pose_t[i] - run.pose_t[cur[-1]] <= max_gap and run.gen[i] == run.gen[cur[-1]]:
            cur.append(i)
        else:
            if cur and run.pose_t[cur[-1]] - run.pose_t[cur[0]] >= min_len_s:
                segs.append(np.array(cur))
            cur = [i] if ok[i] else []
    if cur and run.pose_t[cur[-1]] - run.pose_t[cur[0]] >= min_len_s:
        segs.append(np.array(cur))
    return segs


def imu_world_acc(run: Run, t_grid: np.ndarray, seg: np.ndarray, r_bi=R_BI_DEFAULT) -> np.ndarray:
    """Aceleracion IMU en mundo (sin g) promediada en la rejilla, con la rotacion de Carina interpolada."""
    a, b = np.searchsorted(run.imu_t, t_grid[0]), np.searchsorted(run.imu_t, t_grid[-1])
    ti = run.imu_t[a:b]
    pi = np.clip(np.searchsorted(run.pose_t[seg], ti) - 1, 0, len(seg) - 1)
    Rw = quat_to_mat(run.quat[seg][pi])
    aw = np.einsum("nij,nj->ni", Rw, run.acc[a:b] @ r_bi.T) - np.array([0, G, 0])
    # promedio por celda de la rejilla
    idx = np.clip(np.searchsorted(t_grid, ti) , 0, len(t_grid) - 1)
    out = np.zeros((len(t_grid), 3))
    cnt = np.bincount(idx, minlength=len(t_grid)).astype(float)
    for k in range(3):
        out[:, k] = np.bincount(idx, weights=aw[:, k], minlength=len(t_grid))
    good = cnt > 0
    out[good] /= cnt[good, None]
    for k in range(3):
        out[~good, k] = np.interp(t_grid[~good], t_grid[good], out[good, k])
    return out


def integrate2(a: np.ndarray, fs: float) -> np.ndarray:
    v = np.cumsum(a, axis=0) / fs
    v -= v.mean(0)
    p = np.cumsum(v, axis=0) / fs
    return p - p.mean(0)


# ------------------------------------------------------------------------------------------- metricas
def resample(t_src, x_src, t_grid):
    return np.stack([np.interp(t_grid, t_src, x_src[:, k]) for k in range(x_src.shape[1])], axis=1)


def lag_ms(x, y, fs, max_ms=200):
    """Desfase (ms) que maximiza la correlacion de x(t) con y(t - lag). Positivo: x va retrasada respecto a y."""
    n = int(max_ms * 1e-3 * fs)
    best, bc = 0, -2
    for L in range(-n, n + 1):
        if L >= 0:
            xa, ya = x[L:], y[: len(y) - L]
        else:
            xa, ya = x[:L], y[-L:]
        c = float(np.sum(xa * ya) / (np.linalg.norm(xa) * np.linalg.norm(ya) + 1e-12))
        if c > bc:
            best, bc = L, c
    return best * 1000.0 / fs


ANCHOR_B = np.array([0.0, -1.5, -1.8])          # punto del suelo en el marco de la cabeza (GL: -z delante)
ANCHOR_DIST = float(np.linalg.norm(ANCHOR_B))
ANCHOR_U = ANCHOR_B / ANCHOR_DIST
PX_PER_RAD = 1920 / 44.5 * 180 / math.pi


def gyro_increments(run: Run, seg: np.ndarray) -> List[np.ndarray]:
    """Rotacion relativa medida por el giroscopo entre poses consecutivas del segmento (marco cuerpo)."""
    out = []
    for a, b in zip(seg[:-1], seg[1:]):
        i0 = np.searchsorted(run.imu_t, run.pose_t[a], side="right")
        i1 = np.searchsorted(run.imu_t, run.pose_t[b], side="right")
        Rg = np.eye(3)
        tc = run.pose_t[a]
        for j in range(i0, i1):
            Rg = Rg @ so3_exp(R_BI_DEFAULT @ run.gyr[j] * (run.imu_t[j] - tc))
            tc = run.imu_t[j]
        out.append(Rg)
    return out


def rot_paths(quats: np.ndarray, gyro_inc: List[np.ndarray]):
    """Camino acumulado de la rotacion (marco cuerpo, angulo pequeno) y su error frente al giroscopo."""
    Rs = [quat_to_mat1(q) for q in quats]
    th = np.zeros((len(Rs), 3))
    er = np.zeros((len(Rs), 3))
    thg = np.zeros((len(Rs), 3))
    for i in range(1, len(Rs)):
        dR = Rs[i - 1].T @ Rs[i]
        th[i] = th[i - 1] + so3_log(dR)
        thg[i] = thg[i - 1] + so3_log(gyro_inc[i - 1])
        er[i] = er[i - 1] + so3_log(gyro_inc[i - 1].T @ dR)
    return th, thg, er


def metrics_for(run: Run, results: Dict[str, Dict], phases=("de_pie", "giros", "marcha", "parada")) -> Dict:
    out = {}
    acc_bins: Dict[str, Dict[str, Dict]] = {}
    for seg in segments(run):
        t0, t1 = run.pose_t[seg[0]] + 0.3, run.pose_t[seg[-1]] - 0.05
        if t1 - t0 < 2.5:
            continue
        tg = np.arange(t0, t1, 1 / FS)
        ph = run.phase_at(tg)
        tp = run.pose_t[seg]
        aw = imu_world_acc(run, tg, seg)
        pimu = integrate2(aw, FS)
        imu_hf = bandpass(pimu, 3.0, 20.0, FS)
        imu_gait = bandpass(pimu, 0.7, 3.0, FS)
        raw = resample(tp, run.pos[seg], tg)
        Rraw = [quat_to_mat1(q) for q in run.quat[seg]]
        ginc = gyro_increments(run, seg)
        for name, res in results.items():
            ep = res["pos"][seg]
            eq = res["quat"][seg]
            if not (np.isfinite(ep).all() and np.isfinite(eq).all()):
                continue
            est = resample(tp, ep, tg)
            err_hf = bandpass(est, 3.0, 20.0, FS) - imu_hf           # mundo
            dev_lf = filtfilt(est - raw, 1.0, FS, "low")
            est_gait = bandpass(est, 0.7, 3.0, FS)
            th, thg, er = rot_paths(eq, ginc)
            rerr_hf = bandpass(resample(tp, er, tg), 3.0, 20.0, FS)  # cuerpo
            th_gait = bandpass(resample(tp, th, tg), 0.7, 3.0, FS)
            thg_gait = bandpass(resample(tp, thg, tg), 0.7, 3.0, FS)
            rdev = np.array([np.degrees(np.linalg.norm(so3_log(Rraw[i] @ quat_to_mat1(eq[i]).T))) for i in range(len(seg))])
            rdev_lf = filtfilt(np.interp(tg, tp, rdev), 1.0, FS, "low")
            # error angular del ancla: rotacion (cuerpo) + traslacion perpendicular / distancia
            Rb = np.array([Rraw[min(np.searchsorted(tp, x), len(seg) - 1)] for x in tg[::10]])
            Rb = np.repeat(Rb, 10, axis=0)[: len(tg)]
            dp_b = np.einsum("nji,nj->ni", Rb, err_hf)
            dp_perp = dp_b - np.outer(dp_b @ ANCHOR_U, ANCHOR_U)
            du_rot = np.cross(rerr_hf, ANCHOR_U)
            du = du_rot + dp_perp / ANCHOR_DIST
            px = np.linalg.norm(du, axis=1) * PX_PER_RAD
            px_rot = np.linalg.norm(du_rot, axis=1) * PX_PER_RAD
            px_tr = np.linalg.norm(dp_perp, axis=1) / ANCHOR_DIST * PX_PER_RAD
            # salto entre cuadros: incremento del error del ancla entre poses consecutivas (incluye escalones)
            r_hp = filtfilt(resample(tp, er, tg), 0.3, FS, "high")
            t_hp = filtfilt(est, 1.0, FS, "high") - filtfilt(pimu, 1.0, FS, "high")
            tb_hp = np.einsum("nji,nj->ni", Rb, t_hp)
            du_full = np.cross(r_hp, ANCHOR_U) + (tb_hp - np.outer(tb_hp @ ANCHOR_U, ANCHOR_U)) / ANCHOR_DIST
            kk = np.searchsorted(tg, tp[(tp >= tg[0]) & (tp <= tg[-1])])
            kk = np.clip(kk, 0, len(tg) - 1)
            fj = np.zeros(len(tg))
            fj[kk[1:]] = np.linalg.norm(np.diff(du_full[kk], axis=0), axis=1) * PX_PER_RAD
            fjm = np.zeros(len(tg), bool)
            fjm[kk[1:]] = True
            w = int(0.5 * FS)
            p2p = []
            for s0 in range(0, len(tg) - w, w // 2):
                e = du[s0:s0 + w]
                p2p.append((float(np.linalg.norm(e.max(0) - e.min(0))) * PX_PER_RAD, ph[s0 + w // 2]))
            for phase in list(phases) + ["todo"]:
                m = np.ones(len(tg), bool) if phase == "todo" else (ph == phase)
                if m.sum() < FS:
                    continue
                d = acc_bins.setdefault(name, {}).setdefault(phase, {k: [] for k in (
                    "hf", "lf", "p2p", "gx", "gy", "rhf", "rlf", "px", "pxr", "pxt", "thx", "thy", "fj")} | {"dur": 0.0})
                d["hf"].append(np.linalg.norm(err_hf[m], axis=1))
                d["lf"].append(np.linalg.norm(dev_lf[m], axis=1))
                d["p2p"].extend([v for v, pp in p2p if phase == "todo" or pp == phase])
                d["gx"].append(est_gait[m])
                d["gy"].append(imu_gait[m])
                d["rhf"].append(np.degrees(np.linalg.norm(rerr_hf[m], axis=1)))
                d["rlf"].append(rdev_lf[m])
                d["px"].append(px[m]); d["pxr"].append(px_rot[m]); d["pxt"].append(px_tr[m])
                d["thx"].append(th_gait[m]); d["thy"].append(thg_gait[m])
                d["fj"].append(fj[m & fjm])
                d["dur"] += m.sum() / FS
    for name, byphase in acc_bins.items():
        out[name] = {}
        for phase, d in byphase.items():
            c = {k: np.concatenate(v) for k, v in d.items() if k not in ("dur", "p2p")}
            p2p = np.array(d["p2p"]) if d["p2p"] else np.array([np.nan])

            def lag_gain(x, y):
                lags, wts = [], []
                for k in range(3):
                    e = float(np.sum(y[:, k] ** 2))
                    if e > 1e-10:
                        lags.append(lag_ms(x[:, k], y[:, k], FS))
                        wts.append(e)
                lg = float(np.average(lags, weights=wts)) if lags else float("nan")
                gn = float(np.sqrt(np.sum(x ** 2) / max(np.sum(y ** 2), 1e-12)))
                cr = float(np.sum(x * y) / (np.linalg.norm(x) * np.linalg.norm(y) + 1e-12))
                return lg, gn, cr
            tl, tg_, tc = lag_gain(c["gx"], c["gy"])
            rl, rg, rc = lag_gain(c["thx"], c["thy"])
            out[name][phase] = {
                "dur_s": d["dur"],
                "anchor_px_rms": float(np.sqrt(np.mean(c["px"] ** 2))),
                "anchor_px_rot_rms": float(np.sqrt(np.mean(c["pxr"] ** 2))),
                "anchor_px_trans_rms": float(np.sqrt(np.mean(c["pxt"] ** 2))),
                "anchor_step_p2p_px_p95": float(np.nanpercentile(p2p, 95)),
                "frame_jump_px_p99": float(np.percentile(c["fj"], 99)) if c["fj"].size else float("nan"),
                "frame_jump_px_max": float(c["fj"].max()) if c["fj"].size else float("nan"),
                "trans_hf_mm_rms": float(np.sqrt(np.mean(c["hf"] ** 2)) * 1e3),
                "rot_hf_deg_rms": float(np.sqrt(np.mean(c["rhf"] ** 2))),
                "trans_lf_dev_mm_p95": float(np.percentile(c["lf"], 95) * 1e3),
                "trans_lf_dev_mm_max": float(c["lf"].max() * 1e3),
                "rot_lf_dev_deg_p95": float(np.percentile(c["rlf"], 95)),
                "rot_lf_dev_deg_max": float(c["rlf"].max()),
                "trans_lag_ms": tl, "trans_gain": tg_, "trans_corr": tc,
                "rot_lag_ms": rl, "rot_gain": rg, "rot_corr": rc,
            }
    return out


def flags_summary(run: Run, res: Dict) -> Dict:
    f = res["flags"]
    dur = float(np.sum(np.diff(run.pose_t)[(run.status[1:] == 0)].clip(0, 0.1)))
    return {
        "resets": int(np.sum(f & 1)),
        "jumps_passed": int(np.sum((f & 2) > 0)),
        "clamped_frac": float(np.mean((f & 4) > 0)),
        "stable_s": dur,
        "cpu_us_per_pose": res["cpu_s"] / max(1, len(f)) * 1e6,
    }


def run_one(rn: str, ests: str, kw: Dict):
    run = load(rn)
    fires = apply_divergence_guard(run)
    results = {}
    for e in ests.split(","):
        est = make(e, **kw) if e.startswith("fusion") else make(e)
        results[e] = replay(run, est)
    m = metrics_for(run, results)
    fl = {k: flags_summary(run, v) for k, v in results.items()}
    for v in fl.values():
        v["guard_fires"] = fires
    return m, fl


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--est", default="raw,ema3,fusion_t,fusion")
    ap.add_argument("--json", default="")
    ap.add_argument("--set", action="append", default=[], help="parametro KF k=v")
    a = ap.parse_args(argv)
    kw = {}
    for s in a.set:
        k, v = s.split("=")
        kw[k] = float(v)
    from concurrent.futures import ProcessPoolExecutor
    with ProcessPoolExecutor(max_workers=min(8, len(a.runs))) as ex:
        outs = list(ex.map(run_one, a.runs, [a.est] * len(a.runs), [kw] * len(a.runs)))
    allres = {}
    for rn, (m, fl) in zip(a.runs, outs):
        allres[rn] = {"metrics": m, "flags": fl}
        print(f"\n== {rn}  (disparos de la guardia: {next(iter(fl.values()))['guard_fires']})")
        print(f"{'est':<14} {'fase':<8} {'s':>4} | {'px rms':>6} {'rot':>5} {'tras':>5} {'paso95':>6} {'cuad99':>6} {'cuadMx':>6} | {'mm HF':>5} {'° HF':>5} "
              f"| {'LFmm95':>6} {'LFmax':>5} {'LF°95':>5} | {'lagT':>5} {'ganT':>4} {'lagR':>5} {'ganR':>4}")
        for e in m:
            for phase in ("de_pie", "giros", "marcha", "parada", "todo"):
                d = m[e].get(phase)
                if not d:
                    continue
                print(f"{e:<14} {phase:<8} {d['dur_s']:4.0f} | {d['anchor_px_rms']:6.1f} {d['anchor_px_rot_rms']:5.1f} "
                      f"{d['anchor_px_trans_rms']:5.1f} {d['anchor_step_p2p_px_p95']:6.1f} {d['frame_jump_px_p99']:6.1f} {d['frame_jump_px_max']:6.0f} | {d['trans_hf_mm_rms']:5.2f} "
                      f"{d['rot_hf_deg_rms']:5.3f} | {d['trans_lf_dev_mm_p95']:6.1f} {d['trans_lf_dev_mm_max']:5.1f} "
                      f"{d['rot_lf_dev_deg_p95']:5.2f} | {d['trans_lag_ms']:5.0f} {d['trans_gain']:4.2f} "
                      f"{d['rot_lag_ms']:5.0f} {d['rot_gain']:4.2f}")
    if a.json:
        with open(a.json, "w") as fh:
            json.dump(allres, fh, indent=1)
    return allres


if __name__ == "__main__":
    main()

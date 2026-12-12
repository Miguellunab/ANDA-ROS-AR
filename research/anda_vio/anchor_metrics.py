#!/usr/bin/env python3
"""Métricas de anclaje de líneas en el suelo a partir de engine.jsonl y la referencia del dataset.

  anchor_metrics.py DATASET CORRIDA/engine.jsonl

Cada segundo con pose válida se ancla un punto del suelo 2 m delante (suelo a 1,4 m bajo la cámara, como el visor).
- anchor_deg@H: ángulo entre dónde se dibuja ese punto H segundos después y dónde debería verse según la referencia.
- jitter_arcmin: temblor del punto dibujado (error menos su media móvil de 0,2 s), RMS sobre ventanas de 5 s.
- still_*: de pie según la referencia (<5 cm/s durante >=1 s, girando o no), deriva angular del punto anclado durante la quietud.
No necesita alinear trayectorias: solo usa movimiento relativo de la referencia."""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from evaluate import rotations  # noqa: E402
from metrics import series  # noqa: E402  (vio_lab en sys.path vía evaluate)

HORIZONS = (1, 3, 10, 30)
HEIGHT, AHEAD = 1.4, 2.0


def load_reference(dataset):
    mav = Path(dataset) / "mav0"
    path = next(p for p in (mav / n / "data.csv" for n in ("state_groundtruth_estimate0", "mocap0")) if p.is_file())
    t, d = series(path, 7)
    q = d[:, 3:7].copy()
    q *= np.cumprod(np.r_[1, np.where(np.sum(q[1:] * q[:-1], 1) < 0, -1, 1)])[:, None]
    return t, d[:, :3], q


def interp_ref(ref, t):
    rt, rp, rq = ref
    x = (t - rt[0]) * 1e-9
    xs = (rt - rt[0]) * 1e-9
    p = np.stack([np.interp(x, xs, rp[:, i]) for i in range(3)], 1)
    q = np.stack([np.interp(x, xs, rq[:, i]) for i in range(4)], 1)
    i = np.searchsorted(rt, t).clip(1, len(rt) - 1)
    ok = (t >= rt[0]) & (t <= rt[-1]) & (rt[i] - rt[i - 1] < 100_000_000)
    return p, rotations(q), ok


def load_run(path):
    poses, calib = [], None
    for line in Path(path).open():
        if '"k":"p"' in line:
            m = json.loads(line)
            poses.append((m["t"], *m["p"], *m["q"], m["valid"], m["e"]))
        elif '"k":"calib"' in line:
            calib = json.loads(line)
    a = np.array(poses, float)
    return a[:, 0].astype(np.int64), a[:, 1:4], rotations(a[:, 4:8]), a[:, 8] > 0, a[:, 9].astype(int), calib


def bearings(R, p, X):
    """Dirección (unitaria) al punto mundo X desde el cuerpo (R,p) para cada fila."""
    v = np.einsum("nji,nj->ni", R, X - p)
    return v / np.linalg.norm(v, axis=1, keepdims=True)


def analyze(dataset, run_jsonl):
    t, p, R, valid, epoch, calib = load_run(run_jsonl)
    Ric, pic = np.array(calib["R"]).reshape(3, 3), np.array(calib["p"])
    gp, gR, gok = interp_ref(load_reference(dataset), t)
    ok = valid & gok
    out = {}
    errs = {h: [] for h in HORIZONS}
    jit, still_rate = [], []
    secs = (t - t[0]) * 1e-9
    # De pie según la referencia: velocidad < 5 cm/s (la cabeza puede girar).
    dt = np.gradient(secs)
    speed = np.linalg.norm(np.gradient(gp, axis=0), axis=1) / np.maximum(dt, 1e-4)
    rate = np.degrees(np.r_[0, np.arccos(np.clip((np.trace(np.transpose(gR[:-1], (0, 2, 1)) @ gR[1:], axis1=1, axis2=2) - 1) / 2, -1, 1))]) / np.maximum(dt, 1e-4)
    k = 41
    smooth = lambda v: np.convolve(v, np.ones(k) / k, mode="same")
    still = (smooth(speed) < 0.05) & gok
    next_anchor = -1.0
    for i in np.flatnonzero(ok):
        if secs[i] < next_anchor:
            continue
        next_anchor = secs[i] + 1.0
        eye = p[i] + R[i] @ (-Ric.T @ pic)
        fwd = R[i] @ Ric.T[:, 2]
        fwd[2] = 0
        if np.linalg.norm(fwd) < 0.2:
            fwd = -(R[i] @ Ric.T[:, 1])
            fwd[2] = 0
        fwd /= np.linalg.norm(fwd)
        X = eye - [0, 0, HEIGHT] + fwd * AHEAD
        # Mismo punto físico según la referencia: fijo respecto al cuerpo real en el instante de anclaje.
        Xg = gR[i] @ (R[i].T @ (X - p[i])) + gp[i]
        j = np.searchsorted(secs, secs[i] + 31)
        sl = slice(i, j)
        # Hasta un cambio de época o 2 s seguidos sin pose válida: entonces el visor re-anclaría.
        same = epoch[sl] == epoch[i]
        stop = int(np.argmin(same)) if not same.all() else len(same)
        down = None
        for m in range(i, i + stop):
            if ok[m]:
                down = None
            elif down is None:
                down = secs[m]
            elif secs[m] - down > 2:
                stop = m - i
                break
        sl = slice(i, i + stop)
        keep = ok[sl]
        be = bearings(R[sl], p[sl], X) @ Ric.T
        bt = bearings(gR[sl], gp[sl], Xg) @ Ric.T
        ang = np.degrees(np.arccos(np.clip(np.sum(be * bt, 1), -1, 1)))
        hs = secs[sl] - secs[i]
        for h in HORIZONS:
            m = np.searchsorted(hs, h)
            if m < len(hs) and abs(hs[m] - h) < 0.05 and keep[m]:
                errs[h].append(ang[m])
        n5 = np.searchsorted(hs, 5.0)
        if n5 > 3 * k and keep[:n5].all():
            e = (be - bt)[:n5]
            hp = e - np.stack([smooth(e[:, c]) for c in range(3)], 1)
            jit.append(np.degrees(np.sqrt(np.mean(np.sum(hp[k:-k] ** 2, 1)))) * 60)
        # Deriva en quietud: del inicio al final de un tramo quieto que empieza en el anclaje.
        if still[i] and keep.all():
            run = np.argmin(still[sl]) if not still[sl].all() else stop
            if run > 200:
                still_rate.append(ang[run - 1] / hs[run - 1])
    for h in HORIZONS:
        if errs[h]:
            out[f"anchor_deg@{h}s"] = {"p50": float(np.median(errs[h])), "p95": float(np.percentile(errs[h], 95)), "n": len(errs[h])}
    if jit:
        out["jitter_arcmin"] = {"p50": float(np.median(jit)), "p95": float(np.percentile(jit, 95))}
    if still_rate:
        out["still_drift_deg_s"] = {"p50": float(np.median(still_rate)), "max": float(np.max(still_rate)), "n": len(still_rate)}
    out["valid_pct"] = float(100 * valid[np.argmax(valid):].mean()) if valid.any() else 0.0
    out["first_valid_s"] = float(secs[np.argmax(valid)]) if valid.any() else None
    out["epochs"] = int(epoch.max())
    return out


if __name__ == "__main__":
    print(json.dumps(analyze(sys.argv[1], sys.argv[2]), indent=1))

"""Por tramo de marcha (>0,25 m/s): pasos con la pose del motor (z) frente a pasos con el IMU. Sin verdad externa:
la comparación es de coherencia (el IMU es la única referencia independiente de la pose)."""
from __future__ import annotations
import sys
from pathlib import Path
import numpy as np
sys.path[:0] = [str(Path(__file__).resolve().parent), str(Path(__file__).resolve().parents[2] / "src/anda_ar_v03")]
from eval_motor import cargar_pose, cargar_imu, velocidad_horizontal  # noqa: E402
from cadencia_imu import ImuStepTracker  # noqa: E402
from anda_ar_v03.gait_cadence import GaitCadenceTracker  # noqa: E402


def pasos_pose(t, p, ok, v):
    walk = np.zeros(len(t), bool); st = False
    for i in range(len(t)):
        st = (v[i] > 0.20) if st else (v[i] > 0.35); walk[i] = st
    tr = GaitCadenceTracker(60.0); last = -1e9; out = []
    for i in range(len(t)):
        if t[i] - last < 1 / 60 - 1e-4: continue
        last = t[i]; e = tr.push_pose(t[i], int(t[i] * 1e9), float(p[i, 2]), bool(walk[i]), bool(ok[i]), float(v[i]))
        if e: out.append(e.t_s)
    return np.array(out)


def main(ses: Path):
    t, p, q, ok = cargar_pose(ses); v = velocidad_horizontal(t, p, ok)
    sp = pasos_pose(t, p, ok, v)
    ti, ai = cargar_imu(ses); si = np.array([])
    if ti is not None:
        tr = ImuStepTracker(); si = np.array([e for e in (tr.push_imu(a, *b) for a, b in zip(ti, ai)) if e])
    w = v > 0.25; s = None; filas = []
    for i in range(len(w) + 1):
        on = i < len(w) and w[i]
        if on and s is None: s = i
        if not on and s is not None:
            if t[i - 1] - t[s] > 1.5:
                a, b = t[s], t[i - 1]; d = b - a
                npz = int(((sp >= a) & (sp <= b)).sum()); ni = int(((si >= a) & (si <= b)).sum()) if len(si) else None
                filas.append((a - t[0], d, float(np.hypot(*(p[i - 1, :2] - p[s, :2]))), npz, ni))
            s = None
    return filas


if __name__ == "__main__":
    for s in sys.argv[1:]:
        f = main(Path(s)); print(Path(s).name)
        tz = sum(x[3] for x in f); ti_ = sum(x[4] for x in f if x[4] is not None); td = sum(x[1] for x in f)
        for a, d, dist, npz, ni in f:
            print(f"  t={a:5.1f}s dur={d:4.1f}s dist={dist:4.2f}m  pose:{npz:2d} ({60*npz/d:4.0f} spm)  imu:{ni if ni is not None else '-':>2} ({(60*ni/d if ni is not None else float('nan')):4.0f} spm)")
        print(f"  TOTAL tramos={len(f)} marcha={td:.1f}s  pose={tz} ({60*tz/td:.0f} spm)" + (f"  imu={ti_} ({60*ti_/td:.0f} spm)" if ti_ else ""))

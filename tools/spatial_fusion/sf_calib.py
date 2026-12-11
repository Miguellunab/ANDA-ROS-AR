#!/usr/bin/env python3
"""Calibracion del extrinseco IMU -> cuerpo del SDK y del desfase temporal IMU/pose a partir de las trazas.

Usa el giroscopo frente a la velocidad angular derivada de los cuaterniones de Carina (independiente de las
aceleraciones lineales): omega_body(t) = R_bi * gyr(t - dt).  Kabsch con todas las muestras en giro.
Uso: python3 sf_calib.py RUN [RUN ...]
"""
from __future__ import annotations

import sys
import os

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sf_data import kabsch, load, quat_to_mat  # noqa: E402


def body_rates(run, stride=2):
    ok = run.status == 0
    us, ts = [], []
    for i in range(stride, len(run.pos)):
        j = i - stride
        if not (ok[i] and ok[j]) or run.gen[i] != run.gen[j]:
            continue
        dt = run.pose_t[i] - run.pose_t[j]
        if not (0.02 < dt < 0.06):
            continue
        R0, R1 = quat_to_mat(run.quat[j]), quat_to_mat(run.quat[i])
        dR = R0.T @ R1
        ang = np.arccos(np.clip((np.trace(dR) - 1) / 2, -1, 1))
        if ang < 1e-6:
            continue
        axis = np.array([dR[2, 1] - dR[1, 2], dR[0, 2] - dR[2, 0], dR[1, 0] - dR[0, 1]]) / (2 * np.sin(ang))
        us.append(axis * ang / dt)
        ts.append(0.5 * (run.pose_t[i] + run.pose_t[j]))
    return np.array(us), np.array(ts)


def fit(runs, shift_ms=0.0):
    U, V = [], []
    for run in runs:
        w_b, tb = body_rates(run)
        if len(tb) == 0:
            continue
        g = np.stack([np.interp(tb - shift_ms * 1e-3, run.imu_t, run.gyr[:, k]) for k in range(3)], 1)
        m = (np.linalg.norm(w_b, axis=1) > 0.4) & (np.linalg.norm(w_b, axis=1) < 4)
        U.append(g[m])
        V.append(w_b[m])
    U, V = np.concatenate(U), np.concatenate(V)
    R = kabsch(U, V)
    res = np.linalg.norm(U @ R.T - V, axis=1)
    return R, float(np.sqrt(np.mean(res ** 2))), len(U)


if __name__ == "__main__":
    runs = [load(r) for r in sys.argv[1:]]
    for sh in (-10, -5, -2, 0, 2, 5, 10):
        R, rr, n = fit(runs, sh)
        print(f"shift {sh:+3d} ms  resid {rr:.4f} rad/s  n={n}")
    R, rr, n = fit(runs, 0)
    print("R_bi =\n", np.round(R, 4))
    nom = np.array([[-1.0, 0, 0], [0, 0, 1.0], [0, 1.0, 0]])
    d = R @ nom.T
    print("angulo frente a la permutacion nominal: %.2f grados" % np.degrees(np.arccos(np.clip((np.trace(d) - 1) / 2, -1, 1))))
    for run in runs:
        Ri, ri, ni = fit([run], 0)
        d = Ri @ nom.T
        print(f"  {run.name}: {np.degrees(np.arccos(np.clip((np.trace(d)-1)/2,-1,1))):.2f} grados, resid {ri:.3f}, n={ni}")

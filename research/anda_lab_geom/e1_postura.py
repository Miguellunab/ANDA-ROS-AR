"""Caída de la cabeza según la inclinación, por persona, separada de la deriva vertical lenta del motor.

y(t) = d(t) - f·sin(p) - u·(1-cos p);  d(t) lineal a trozos con nudos cada KN s (no causal: referencia fuera de línea).
"""
import sys, numpy as np
from banco import sessions, FLAT_END
KN = 12.0
def arr(s):
    P = [p for p in s.poses if p["mono_ns"] * 1e-9 > s.arm + 0.1 and p["mono_ns"] * 1e-9 < s.flat_end]
    ok = np.array([p["status"] == 0 for p in P]); t = np.array([p["mono_ns"] for p in P]) * 1e-9
    a = np.array([p["pose"] for p in P]); gen = np.array([p["gen"] for p in P])
    w, x, y, z = a[:, 3:].T
    pitch = np.arcsin(np.clip(2 * (y * z - w * x), -1, 1))  # 2(yz-wx) = -R[1,2]... signo: + = abajo
    fy = -(2 * (y * z - w * x)); pitch = np.arcsin(np.clip(-fy, -1, 1))
    roll = np.arctan2(2 * (x * y + w * z), 1 - 2 * (x * x + z * z))
    return t[ok], a[ok], pitch[ok], roll[ok], gen[ok]
def basis(t, kn=KN):
    k = np.arange(t[0], t[-1] + kn, kn); B = np.maximum(0, 1 - np.abs(t[:, None] - k[None]) / kn); return B
if __name__ == "__main__":
    X = {}
    for s in sessions():
        if s.stairs: continue
        t, a, p, roll, gen = arr(s)
        y = a[:, 1]
        # segmentos por gen distinto: offset propio
        g = (gen[:, None] == np.unique(gen)[None]).astype(float)[:, 1:]
        B = basis(t); M = np.hstack([B, g, -np.sin(p)[:, None], -(1 - np.cos(p))[:, None]])
        lam = np.zeros((1, M.shape[1]));
        # regularización débil de curvatura
        nk = B.shape[1]; D2 = np.zeros((max(nk - 2, 0), M.shape[1]))
        for i in range(nk - 2): D2[i, i:i + 3] = [1, -2, 1]
        A = np.vstack([M, 3 * D2, 1e-2 * np.eye(M.shape[1])[-2:]]); b = np.r_[y, np.zeros(len(D2) + 2)]
        c, *_ = np.linalg.lstsq(A, b, rcond=None); r = y - M @ c
        M1 = M[:, :-2]; c1, *_ = np.linalg.lstsq(np.vstack([M1, 3 * D2[:, :-2]]), np.r_[y, np.zeros(len(D2))], rcond=None); r1 = y - M1 @ c1
        f, u = c[-2:]; drop = lambda d: 100 * (f * np.sin(np.radians(d)) + u * (1 - np.cos(np.radians(d))))
        q = np.degrees(np.percentile(p, [2, 25, 50, 75, 98]))
        dd = B @ c[:nk]
        print(f"{s.name[11:42]:32s} p2/25/50/75/98 {q.round(0)}  f={100*f:5.1f} u={100*u:5.1f} cm  caída 20-60° {drop(60)-drop(20):5.1f} cm  resid {1000*r.std():4.0f} mm (sin postura {1000*r1.std():4.0f})  deriva d {100*(dd.min()):+.1f}..{100*dd.max():+.1f} cm")

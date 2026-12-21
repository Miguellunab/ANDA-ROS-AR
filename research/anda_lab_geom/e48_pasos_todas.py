"""Giros en dos pasos y marcha atrás en todas las tomas, por variante."""
import sys, pickle, numpy as np; from concurrent.futures import ProcessPoolExecutor as X
import e35_barrido as B, e33_giros as G
def one(x):
    f, v = x; s = pickle.load(open(f, "rb")); a, _ = B.run(s, v); a = a[np.isfinite(a[:, 3]) & (a[:, 0] < s.flat_end) & (a[:, 0] > s.arm)]
    if len(a) < 9: return 0, 0., 0, 0
    t = a[:, 0]; d = G.wrap(np.diff(a[:, 3])); k = np.flatnonzero(np.abs(d) > 8); P = [(d[i], t[j] - t[i], d[j]) for i, j in zip(k, k[1:]) if abs(d[i]) >= 25 and t[j] - t[i] < 2.5]
    D = [p for p in P if p[0] * p[2] > 0 and abs(p[2]) >= 20]; return len(D), sum(p[1] for p in D), sum(p[0] * p[2] < 0 and abs(p[2]) >= 15 for p in P), int((np.abs(d) >= 25).sum())
if __name__ == "__main__":
    F = sorted(B.C.with_suffix("").glob("*.pkl"), reverse=True)
    with X(4) as ex:
        for k in ("", "turn_lead_s=0.5", "turn_lead_s=0.5,turn_settle_omega_rads=0.6,turn_settle_hold_s=0.15"):
            v = G.cfg(("giro",), **{a: float(b) for a, b in (z.split("=") for z in k.split(",") if z)}); R = np.array(list(ex.map(one, [(f, v) for f in F]))).sum(0)
            print(f"{k or 'giro actual':70s} dos pasos {R[0]:.0f}, en diagonal {R[1]:.0f} s, corrige atrás {R[2]:.0f}, saltos>=25 {R[3]:.0f}", flush=True)

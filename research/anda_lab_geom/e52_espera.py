"""Retraso, giros en dos pasos y falsas por variante, en una sola pasada. NUEVAS=1: solo las tomas del 18-dic con metrónomo (no usadas para ajustar).
Argumentos: «estable», «giro» o ajustes de giro (turn_wait_max_s=1,...)."""
import os, sys, pickle, time, numpy as np; from pathlib import Path; from concurrent.futures import ProcessPoolExecutor as X
import e35_barrido as B, e33_giros as G
from anda_ar_v03.lab_run import MEJORAS
def one(x):
    f, v = x; s = pickle.load(open(f, "rb")); a, ev = B.run(s, v); ev = [(t, "TRACK_REALIGNED_TO_MOVE" if k == "TRACK_TURN" else k, d) for t, k, d in ev]
    r = (G.giros(a, s), G.judge(a, ev, s), G.err(a, s)); a = a[np.isfinite(a[:, 3]) & (a[:, 0] < s.flat_end) & (a[:, 0] > s.arm)]
    if len(a) < 9: return r, (0, 0., 0)
    t = a[:, 0]; d = G.wrap(np.diff(a[:, 3])); k = np.flatnonzero(np.abs(d) > 8); P = [(d[i], t[j] - t[i], d[j]) for i, j in zip(k, k[1:]) if abs(d[i]) >= 15 and t[j] - t[i] < 2.5]
    D = [p for p in P if p[0] * p[2] > 0 and abs(p[2]) >= 20]; return r, (len(D), sum(p[1] for p in D), sum(p[0] * p[2] < 0 and abs(p[2]) >= 15 for p in P))
if __name__ == "__main__":
    D = B.C.with_suffix(""); N = D.parent / "sesiones2-nuevas"; N.mkdir(exist_ok=True)
    if not any(N.glob("*.pkl")):
        for d in (G.R / "pruebas-oficina").glob("P*/version-giro-18dic/*giro-metro"):
            s = G.Session(d); s.lines = None; pickle.dump(s, open(N / f"{len(s.states):06d}_{s.name}.pkl", "wb"))
    F = sorted((N if os.environ.get("NUEVAS") else D).glob("*.pkl"), reverse=True)
    with X(int(os.environ.get("PROC", 4))) as ex:
        for k in sys.argv[1:]:
            off = {c: x[0] for n in ("giro", "recuperacion") for c, x in MEJORAS[n].items()}
            v = dict(G.cfg(), **off) if k == "estable" else dict(G.cfg(("giro",)), **{"turn_wait_max_s": 0., **({} if k == "giro" else {a: float(b) for a, b in (z.split("=") for z in k.split(","))})})
            t = time.time(); R = list(ex.map(one, [(f, v) for f in F])); q = np.array([r[1] for r in R]).sum(0)
            print(G.fila(k, [r[0] for r in R]), f"| DOS PASOS {q[0]:.0f}, diagonal {q[1]:.0f} s, corrige atrás {q[2]:.0f} [{time.time()-t:.0f}s]", flush=True)

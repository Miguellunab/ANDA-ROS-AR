"""Tiempo sin líneas por pérdida del seguimiento, y cuántas veces el monitor vuelve a degradarse justo después de recuperarse
(señal de recuperación demasiado pronta). Una toma por fichero, pocos procesos."""
import sys, pickle, time, numpy as np
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor as X
from banco import replay
import e35_barrido as B, e33_giros as G
def one(x):
    f, over = x; s = pickle.load(open(f, "rb")); st = []
    def cb(now, r, core): st.append((now, core.health.state))
    r = replay(s, {**G.cfg(("giro",)), **over}, on_step=cb); ev = r["ev"]; t0 = s.arm or 0.0
    a = np.array([x[0] for x in st]); h = np.array([x[1] != "HEALTHY" for x in st]); m = a > t0
    dt = np.diff(a, prepend=a[0]); sin = float((dt * h * m).sum()); lost = float((dt * np.array([x[1] == "LOST" for x in st]) * m).sum())
    rec = [e[0] for e in ev if e[1] == "TRACKER_RECOVERED"]; deg = [e[0] for e in ev if e[1] == "TRACKER_DEGRADED"]
    again = sum(any(0 < d - r_ < 2.0 for d in deg) for r_ in rec); flash = sum(sum(0 < d - r_ < 2.0 for d in deg) for r_ in rec)
    ep = [(round(e[0] - s.T0, 1), e[2][:60]) for e in ev if e[1] == "TRACKER_RECOVERED"]
    return sin, len(rec), again, s.name[5:24], ep, lost
if __name__ == "__main__":
    F = sorted(B.C.with_suffix("").glob("*.pkl"), reverse=True); V = {"base": {}}
    for a in sys.argv[1:]: V[a] = {k: float(v) for k, v in (z.split("=") for z in a.split(","))}
    with X(4) as ex:
        for k, v in V.items():
            t = time.time(); R = list(ex.map(one, [(f, v) for f in F]))
            print(f"{k:34s} sin líneas por salud {sum(r[0] for r in R):6.1f} s (de ellos, sin pose: {sum(r[5] for r in R):.1f}) | episodios {sum(r[1] for r in R)} | se vuelve a degradar <2 s tras recuperar: {sum(r[2] for r in R)} [{time.time()-t:.0f}s]", flush=True)
            if k == "base":
                for r in sorted(R, key=lambda r: -r[0])[:6]: print("    ", r[3], f"{r[0]:.1f} s", r[1], "episodios", r[4][:3])

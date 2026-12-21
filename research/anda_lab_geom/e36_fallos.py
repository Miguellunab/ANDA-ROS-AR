import numpy as np, e35_barrido as B, e33_giros as G
from concurrent.futures import ProcessPoolExecutor as X
def f(i):
    s = B.SS[i]; a0, _ = B.run(s, G.cfg()); a, ev = B.run(s, G.cfg(("giro",))); out = []
    for g, h in zip(G.giros(a, s), G.giros(a0, s)):
        if g[4] is None or g[4] > 2.2:
            t = a[:, 0] - s.T0; k = lambda x: a[min(np.searchsorted(t, x), len(a) - 1)]
            out.append((g[0][:20], g[2], g[3], "ahora", g[4], "antes", h[4], [(round(T - s.T0 - g[2], 1), d[d.find("hdg"):][:62]) for T, kk, d in ev if kk.startswith("TRACK_") and -3 < T - s.T0 - g[2] < 5], "cabeza", [round(float(k(g[2] + d)[4])) for d in (-1, 0, 1, 2, 3, 4)], "pista", [round(float(k(g[2] + d)[3])) for d in (-1, 0, 1, 2, 3, 4)]))
    return out
if __name__ == "__main__":
    with X(7, initializer=B.init) as ex: print(*[x for r in ex.map(f, range(35)) for x in r], sep="\n")

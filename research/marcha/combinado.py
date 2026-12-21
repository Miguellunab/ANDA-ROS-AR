"""Detector combinado (velocidad de avance + vertical): ajuste con P01, validación con P02–P04, longitud por paso."""
import itertools; from detectores import *
def senal(s, hi=2.2, lo=.6, w=.5):
    return (1-w)*banda(s["vade"], lo, hi)/.08 - w*banda(s["P"][:, 2], lo, hi)/.008
def d_comb(s, prom=.8, dmin=.4, w=.5, hi=2.2, lo=.6, vmin=.12):
    x = senal(s, hi, lo, w); return np.array([s["t"][i] for i, p in picos(x, dmin, prom) if s["v"][i] > vmin])
quien = lambda n: "P01" if ("Miguel" in n or "P01" in n) else n.split("_")[2]
def conjunto():
    r = []
    for n in sorted(tomas()):
        if os.path.exists(OUT + f"pies/{n}.json") and "escalera" not in n:
            R = referencia(n)
            if len(pares(R)) >= 6: r.append((n, remuestrear(n), R))
    return r
if __name__ == "__main__":
    C = conjunto(); m = []
    for prom, dmin, w, hi in itertools.product((.4, .8, 1.2), (.35, .45), (0, .3, .5, .7), (1.8, 2.2, 3.)):
        c = {a: np.zeros(4, int) for a in ("P01", "otros")}
        for n, s, R in C: c["P01" if quien(n) == "P01" else "otros"] += puntuar(d_comb(s, prom, dmin, w, hi), R)
        m.append((100*c["P01"][1]/c["P01"].sum(), 100*c["otros"][1]/c["otros"].sum(), c["P01"], c["otros"], (prom, dmin, w, hi)))
    for x in sorted(m, key=lambda x: -x[0])[:12]: print(f"P01 {x[0]:.1f}%  otros {x[1]:.1f}%", x[2], x[3], "prom,dmin,w,hi", x[4])
    print("peor", sorted(m, key=lambda x: x[0])[0][::4])
    print("--- falsos en tomas sin caminar")
    for n in tomas():
        if any(k in n for k in ("Estabilidad", "Rotacion", "Arranque", "_cabeza", "_quieto", "_anclaje", "Diagnostico", "mesa")) and motor(tomas()[n][0]) is not None:
            s = remuestrear(n); print(n[5:50], f"dur {s['t'][-1]-s['t'][0]:.0f}s  se mueve {100*np.mean(s['v']>.12):.0f}%  pasos comb {len(d_comb(s))}  actual {len(d_actual(s))}")

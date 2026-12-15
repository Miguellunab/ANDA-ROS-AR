"""Diagonales: la pista cambia de rumbo aunque la persona sigue recta. Recta = el camino (suavizado) de los 2 s antes y los 2,5 s después
del cambio difiere <15° y hay >=0,6 m a cada lado. Se cuenta también el error de rumbo andando recto."""
import sys, numpy as np, collections
from concurrent.futures import ProcessPoolExecutor as X
from banco import OUT, Session, sessions
from e8_rumbo import run, wrap
from e11_candidata import cfg
B = ("postura", "rejilla", "rumbo", "mirada"); NEW = OUT / "fisicas/sesiones"
def smooth(a, k=18):
    c = np.cumsum(np.vstack([np.zeros(2), a[:, 1:3]]), 0); i = np.arange(len(a)); lo, hi = np.maximum(0, i - k), np.minimum(len(a), i + k + 1); return (c[hi] - c[lo]) / (hi - lo)[:, None]
def one(x):
    s, o = x; a, ev = run(s, o); a = a[np.isfinite(a[:, 1:3]).all(1)]; out = []; q = smooth(a); t = a[:, 0]
    D = np.linalg.norm
    def leg(i, sg, L=.6, T=6.):   # rumbo del tramo de L m antes (sg=-1) o después (+1) de i
        j = i
        while 0 < j < len(q) - 1 and abs(t[j] - t[i]) < T and a[j, 6] == a[i, 6]:
            j += sg
            if D(q[j] - q[i]) >= L: v = (q[j] - q[i]) * sg; return np.degrees(np.arctan2(v[1], v[0]))
        return None
    for T, k, det in ev:
        if T < s.arm + .5 or T > s.flat_end or k not in ("TRACK_ANTICIPATED_GAZE", "TRACK_REALIGNED_TO_MOVE"): continue
        i = min(max(np.searchsorted(t, T), 2), len(a) - 2); r0, r1 = leg(i, -1), leg(i, 1)
        if r0 is None or r1 is None or abs(wrap(r1 - r0)) > 15 or a[max(0, i-1), 5] < .3: continue
        old, new = a[i-2, 3], a[i+1, 3]; out.append((s.name[5:30], round(T - s.T0, 1), k[6:10], "peor" if abs(wrap(new - r1)) > abs(wrap(old - r1)) + 3 else "mejor", f"pista {wrap(old - r1):+.0f}->{wrap(new - r1):+.0f}", det[:75]))
    E = []
    for i in range(0, len(a), 8):
        if not a[i, 5] > .3 or t[i] < s.arm + 1 or t[i] > s.flat_end: continue
        r0, r1 = leg(i, -1, .4, 4), leg(i, 1, .4, 4)
        if r0 is not None and r1 is not None and abs(wrap(r1 - r0)) < 15: E.append(abs(wrap(a[i, 3] - r1)))
    return out, np.array(E)
if __name__ == "__main__":
    S = [s for s in sessions() if not s.stairs] + [Session(NEW / n) for n in ("2026-12-15_09-08-58_P02_anclaje", "2026-12-15_11-10-09_Miguel_completa", "2026-12-15_11-44-56_P02_pasillo", "2026-12-15_14-26-31_P02_quieto")]
    V = {"d2ee535": {}, "candidata": cfg(B, .33), "+quieto": cfg((*B, "quieto"), .33), "+firme": cfg((*B, "firme"), .33), "+quieto+firme": cfg((*B, "quieto", "firme"), .33)}
    for a in sys.argv[1:]: V[a] = dict(V["+quieto+firme"], **{k: float(v) for k, v in (z.split("=") for z in a.split(","))})
    with X(6) as ex:
        for nm, o in V.items():
            R = list(ex.map(one, [(s, o) for s in S])); L = [x for r in R for x in r[0]]; E = np.concatenate([r[1] for r in R]); c = collections.Counter((x[2], x[3]) for x in L)
            P = np.r_[np.concatenate([r[1] for s, r in zip(S, R) if s.who == "P02"]), 0]
            print(f"== {nm}: cambios andando recto y visibles {len(L)} {dict(c)} | recto: error med {np.median(E):.1f}° p90 {np.percentile(E,90):.0f}° >15° {100*np.mean(E>15):.0f} % | P02 med {np.median(P):.1f} p90 {np.percentile(P,90):.0f} >15° {100*np.mean(P>15):.0f} %", flush=True)
            if nm in ("candidata", "+quieto+firme"): print(*[x for x in L], sep="\n")

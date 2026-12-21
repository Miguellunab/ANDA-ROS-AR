"""Variantes sobre las tres sesiones de pasillo: reorientaciones visibles parado, y ángulo entre la pista y el camino en cada pasada."""
import sys, json, numpy as np
from concurrent.futures import ProcessPoolExecutor as X
from banco import OUT, Session, sessions
from e8_rumbo import run, wrap, err
from e11_candidata import cfg
B = ("postura", "rejilla", "rumbo", "mirada"); F = OUT / "fisicas/sesiones"
N = ("2026-12-15_09-08-58_P02_anclaje", "2026-12-15_11-10-09_Miguel_completa", "2026-12-15_11-44-56_P02_pasillo", "2026-12-15_14-26-31_P02_quieto")
def one(x):
    s, o, phys = x; a, ev = run(s, o); t = a[:, 0]; e = err(a[np.isfinite(a[:, 1])], s)
    if not phys: return e, None, None, None
    k = json.load(open(OUT / f"fisicas/{s.name}.clave.json"))["pasos"]; A = []; still = vis = 0
    v = np.r_[0, np.hypot(*np.diff(a[:, 1:3], axis=0).T) / np.maximum(np.diff(t), 1e-3)]; v = np.convolve(np.nan_to_num(v), np.ones(30) / 30, "same")
    fin = k[-1]["mono_ns"] * 1e-9
    for T, q, _ in ev:
        if q in ("TRACK_ANTICIPATED_GAZE", "TRACK_REALIGNED_TO_MOVE") and s.arm + .5 < T < fin:
            i = min(np.searchsorted(t, T), len(a) - 1); shown = a[max(0, i - 2), 5] > .3; vis += shown; still += shown and v[i] < .25 and q == "TRACK_ANTICIPATED_GAZE"
    for p, q in zip(k, k[1:]):
        if not p["etiqueta"].startswith(("ida", "vuelta")): continue
        w = (t > p["mono_ns"] * 1e-9) & (t < q["mono_ns"] * 1e-9); z = a[w]; i = np.flatnonzero(v[w] > .25)
        if len(i) < 20: continue
        d = z[i[-1], 1:3] - z[i[0], 1:3]
        if np.hypot(*d) < .9: continue
        r = np.degrees(np.arctan2(d[1], d[0])); m = np.zeros(len(z), bool); m[i] = 1; m &= z[:, 5] > .3
        if m.sum() > 15: A.append(wrap(z[m, 3] - r))
    return e, A, still, vis
if __name__ == "__main__":
    S = [(s, 0) for s in sessions() if not s.stairs] + [(Session(F / n), 1) for n in N]; V = {"d2ee535": {}, "instalada": cfg(B, .33), "+quieto": cfg((*B, "quieto"), .33), "+firme": cfg((*B, "firme"), .33), "+quieto+firme": cfg((*B, "quieto", "firme"), .33)}
    for a in sys.argv[1:]: V[a] = dict(V["+quieto+firme"], **{k: float(v) for k, v in (z.split("=") for z in a.split(","))})
    with X(6) as ex:
        for nm, o in V.items():
            R = list(ex.map(one, [(s, o, f) for s, f in S])); E = np.concatenate([r[0] for r, (s, f) in zip(R, S) if not f]); P = [r for r in R if r[1] is not None]; A = [x for r in P for x in r[1]]; q = np.array([np.median(abs(x)) for x in A]); allA = abs(np.concatenate(A))
            print(f"{nm:34s} pasillo: pasada med {np.median(q):4.1f}° p90 {np.percentile(q,90):4.1f}° | tiempo >12° {100*np.mean(allA>12):3.0f} % | reorienta parado y visible {[int(r[2]) for r in P]} todas visibles {[int(r[3]) for r in P]} | 14-dic error andando med {np.median(E):.1f}° >30° {100*np.mean(E>30):.1f} %", flush=True)

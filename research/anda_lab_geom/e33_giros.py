"""Retraso de la pista en los giros reales. Giro = el rumbo del camino (suavizado, no causal) cambia >=45° entre el tramo de 0,6 m
anterior y el posterior. t_cabeza = la cabeza queda a <30° del rumbo nuevo y ya no se va; t_pista = igual para la pista (<20°).
Retraso = t_pista - t_cabeza. 'mal visible' = segundos con líneas visibles a >30° del rumbo nuevo después de t_cabeza."""
import sys, collections, numpy as np
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor as X
from banco import OUT, Session, sessions
from e8_rumbo import run, wrap, judge, err
from anda_ar_v03.lab_run import MEJORAS, MEJORAS_POR_DEFECTO, LINE_SPACING_M
cfg = lambda names=(), **k: dict({c: v[1] for n in (*MEJORAS_POR_DEFECTO, *names) for c, v in MEJORAS[n].items()}, step_spacing_m=LINE_SPACING_M, **k)
R = Path("/Volumes/HumanDev/ANDA")
def todas():
    S = [s for s in sessions() if not s.stairs]
    for d in [*sorted((OUT / "fisicas/sesiones").iterdir()), *sorted((R / "pruebas-oficina").glob("P*/version-*/2026*"))]:
        if any(x in d.name for x in ("cabeza", "14-22-34", "09-14-54", "09-18-42", "P03_demo")): continue   # canceladas, o con audio antes del filtro
        try: s = Session(d)
        except Exception as e: print("omitida", d.name, repr(e)[:80]); continue
        if s.arm is not None: S.append(s)
    return S
def suave(a, k=18):
    c = np.cumsum(np.vstack([np.zeros(2), a[:, 1:3]]), 0); i = np.arange(len(a)); lo, hi = np.maximum(0, i - k), np.minimum(len(a), i + k + 1); return (c[hi] - c[lo]) / (hi - lo)[:, None]
def giros(a, s, L=.6):
    a = a[np.isfinite(a[:, 1:3]).all(1)]; a = a[(a[:, 0] > s.arm + .5) & (a[:, 0] < s.flat_end)]
    if len(a) < 50: return []
    q = suave(a); t = a[:, 0]; arc = np.r_[0, np.cumsum(np.linalg.norm(np.diff(q, axis=0), axis=1))]
    ang = np.full(len(a), np.nan); r1 = ang.copy()
    for i in range(len(a)):
        def leg(sg):
            j = i
            while 0 < j < len(a) - 1 and abs(t[j] - t[i]) < 6 and a[j, 6] == a[i, 6]:
                j += sg
                if np.linalg.norm(q[j] - q[i]) >= L: v = (q[j] - q[i]) * sg; return np.degrees(np.arctan2(v[1], v[0]))
            return None
        b, f = leg(-1), leg(1)
        if b is not None and f is not None: ang[i] = wrap(f - b); r1[i] = f
    out = []; m = np.abs(np.nan_to_num(ang)) >= 45; i = 0
    while i < len(m):
        if not m[i]: i += 1; continue
        j = i
        while j < len(m) and (m[j] or (j + 30 < len(m) and m[j:j + 30].any())): j += 1
        p = i + int(np.argmax(np.abs(np.nan_to_num(ang[i:j])))); new = r1[p]
        lo = max(0, np.searchsorted(t, t[p] - 3)); hi = np.searchsorted(t, t[p] + 5)
        def llega(col, tol):  # primer instante desde el que está cerca al menos 0,4 s
            ok = np.abs(wrap(a[lo:hi, col] - new)) < tol
            for k in range(len(ok)):
                if ok[k] and ok[k:k + 24].mean() > .9: return t[lo + k]
            return None
        th, tp = llega(4, 30), llega(3, 20)
        if th is not None:
            w = (t >= th) & (t <= t[p] + 5) & (t <= t[p] + 3); dt = np.gradient(t)
            mal = float((dt * (np.abs(wrap(a[:, 3] - new)) > 30) * (a[:, 5] > .3))[w].sum())
            out.append((s.name[5:30], s.who, round(t[p] - s.T0, 1), round(float(ang[p])), None if tp is None else round(tp - th, 2), round(mal, 2)))
        i = j + 1
    return out
def one(x):
    s, v = x; a, ev = run(s, v); return giros(a, s), judge(a, ev, s), err(a, s)
def fila(k, R):
    G = [g for r in R for g in r[0]]; J = collections.Counter(x[4] for r in R for x in r[1]); e = np.concatenate([r[2] for r in R if len(r[2])])
    d = np.array([np.nan if g[4] is None else g[4] for g in G]); ok = np.isfinite(d); dd = np.where(ok, np.maximum(d, 0), 5.)
    gr = collections.Counter(x[4] for r in R for x in r[1] if abs(x[5]) >= 25); pp = {}
    for g, x in zip(G, dd): pp.setdefault(g[1], []).append(x)
    det = " | de >=25 grados: falsa %d vuelve %d quieto %d | por persona " % (gr["falsa"], gr["vuelve"], gr["quieto"]) + " ".join(f"{w} {np.median(x):.2f}" for w, x in sorted(pp.items()))
    return (f"{k:30s} giros {len(G)} | retraso med {np.median(dd):.2f} p75 {np.percentile(dd,75):.2f} p90 {np.percentile(dd,90):.2f} s, nunca {np.sum(~ok)} | mal visible {sum(g[5] for g in G):.1f} s"
            f" | realin. acierto {J['acierto']} neutra {J['neutra']} falsa {J['falsa']} vuelve {J['vuelve']} quieto {J['quieto']} | andando med {np.median(e):.1f}° >30° {100*np.mean(e>30):.1f}%" + det)
def tabla(S, V, ex):
    out = {}
    for k, v in V.items(): out[k] = list(ex.map(one, [(s, v) for s in S])); print(fila(k, out[k]), flush=True)
    return out
if __name__ == "__main__":
    S = todas(); print(len(S), "sesiones", collections.Counter(s.who for s in S))
    with X(8) as ex: o = tabla(S, {"giro": cfg(("giro",))}, ex)


"""Error del suelo por variante frente a la altura sin patinaje (e3). Patinaje = 100·(1 - Hv/h*) cm por metro caminado."""
import sys, numpy as np
from banco import sessions, replay, OUT
from e3_temporal import aggregate
def ref(s):
    p = OUT / "datos" / f"temporal_{s.name}.npy"
    if not p.exists(): return None
    g = aggregate(np.load(p))
    if not len(g): return None
    g = g[(g[:, 5] >= 3) & (g[:, 4] > 0.04) & (g[:, 0] > s.arm + 0.5) & (g[:, 0] < s.flat_end)]
    # quitar picos sueltos: lejos de la mediana móvil de 9
    if len(g) < 8: return None
    m = np.array([np.median(g[max(0, i - 4):i + 5, 3] + 0 * 1) for i in range(len(g))]); return g[np.abs(g[:, 3] - m) < 0.08]
def slip(s, over, g):
    r = replay(s, over); t = r["t"]; h = np.array([np.nan if x.current_height_above_floor_m is None or x.state_code == "TRACKING_LOST" else x.current_height_above_floor_m for x in r["st"]])
    hv = np.interp(g[:, 0], t, h); return 100 * (1 - hv / g[:, 3]), r
if __name__ == "__main__":
    S = [(s, ref(s)) for s in sessions() if not s.stairs]; S = [(s, g) for s, g in S if g is not None]
    # ajuste h* = k·H - f·sin p - u·(1-cos p), dejando fuera a cada persona
    def rows(L):
        A = []; b = []; w = []
        for s, g in L:
            p = np.radians(g[:, 1]); A.append(np.c_[np.full(len(p), s.H), -np.sin(p), -(1 - np.cos(p))]); b.append(g[:, 3]); w.append(np.full(len(p), 1 / np.sqrt(len(p))))
        return np.vstack(A), np.concatenate(b), np.concatenate(w)
    for out in (None, "Miguel", "P02", "P03", "P04"):
        A, b, w = rows([x for x in S if x[0].who != out]); c, *_ = np.linalg.lstsq(A * w[:, None], b * w, rcond=None)
        c2, *_ = np.linalg.lstsq((A * w[:, None])[:, 1:], (b - A[:, 0] * .967) * w, rcond=None)
        T = [x for x in S if x[0].who == out] or S; At, bt, _ = rows(T); e = bt - At @ c; e2 = bt - At @ np.r_[.967, c2]
        print(f"sin {out}: k={c[0]:.3f} f={c[1]:.3f} u={c[2]:.3f}  error en la persona excluida: med {100*np.median(e):+.1f} cm, |p90| {100*np.percentile(abs(e),90):.1f} cm | k fija 0,967: f={c2[0]:.3f} u={c2[1]:.3f} med {100*np.median(e2):+.1f}")
    V = {"d2ee535": {}, "sin seguir suelo": dict(floor_follow_enabled=False), "postura": dict(posture_comp_enabled=True), "postura+esc.967": dict(posture_comp_enabled=True, floor_vio_scale=.967)}
    tot = {k: {} for k in V}
    for s, g in S:
        o = []
        for k, v in V.items():
            e, _ = slip(s, v, g); e = e[np.isfinite(e)]; tot[k].setdefault(s.who, []).append(e); o.append(f"{k} {np.median(e):+5.1f} (p95|·| {np.percentile(abs(e),95):4.1f})")
        print(f"{s.name[11:38]:28s} pitch {np.median(g[:,1]):3.0f} h* {np.median(g[:,3]):.3f} n={len(g):3d} | " + " | ".join(o))
    for k in V: print(f"{k:18s}", "  ".join(f"{w}: {np.median(np.concatenate(v)):+5.1f}" for w, v in tot[k].items()), " media |mediana| %.1f cm/m" % np.mean([abs(np.median(np.concatenate(v))) for v in tot[k].values()]))

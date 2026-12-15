"""Realineaciones de la pista contra lo que la persona hizo DESPUÉS (no causal).
Camino = trayectoria suavizada ±0,6 s (los ojos balancean con el paso). Para cada realineación:
 acierto si en los 6 s siguientes camina ≥0,6 m y el nuevo rumbo queda más cerca del rumbo real que el anterior;
 falsa si camina y queda peor (>10°); sin marcha si no llega a caminar (cuenta además si la cabeza volvió)."""
import sys, collections, numpy as np
from concurrent.futures import ProcessPoolExecutor as X
from banco import sessions, replay
P = dict(posture_comp_enabled=True)
wrap = lambda a: (np.asarray(a) + 180) % 360 - 180
def run(s, over, cfg=None):
    R = []
    def cb(now, r, core):
        L = core.pose_buffer.latest; tr = core.track; bad = tr is None or L is None
        R.append((now, *( (np.nan,) * 6 if bad else (L.pos_ros[0], L.pos_ros[1], np.degrees(np.arctan2(tr.heading_xy[1], tr.heading_xy[0])), np.degrees(np.arctan2(core.heading_tracker.head_fwd_xy[1], core.heading_tracker.head_fwd_xy[0])), core._gaze_opacity if r.quads_gl else 0., L.recenter_gen))))
    r = replay(s, over, on_step=cb); a = np.array(R, float); return a, r["ev"]
def path_dir(a, t0, dmin=.6, tmax=6., dwalk=1.0):
    """Rumbo real: desde que sale de 0,25 m de donde estaba hasta 1 m más allá, o hasta tmax."""
    i = np.searchsorted(a[:, 0], t0); j = np.searchsorted(a[:, 0], t0 + tmax); w = a[i:j]; w = w[w[:, 6] == w[0, 6]] if len(w) else w
    if len(w) < 10: return None
    k = 18; c = np.cumsum(np.vstack([np.zeros(2), w[:, 1:3]]), 0); n = len(w); lo = np.maximum(0, np.arange(n) - k); hi = np.minimum(n, np.arange(n) + k + 1); p = (c[hi] - c[lo]) / (hi - lo)[:, None]
    d = np.linalg.norm(p - p[0], axis=1); u = np.flatnonzero(d > .2); v = np.flatnonzero(d > dwalk); 
    if not len(u): return None
    e = v[0] if len(v) else n - 1; dd = p[e] - p[u[0]]
    return np.degrees(np.arctan2(dd[1], dd[0])) if np.linalg.norm(dd) > dmin - .25 and d[e] >= dmin else None
def judge(a, ev, s):
    out = []
    for t, k, d in ev:
        if not k.startswith("TRACK_") or t < s.arm + .3 or t > s.flat_end or k not in ("TRACK_ANTICIPATED_GAZE", "TRACK_REALIGNED_TO_MOVE"): continue
        i = np.searchsorted(a[:, 0], t); i = min(max(i, 2), len(a) - 2); old, new = a[i - 2, 3], a[min(i + 1, len(a) - 1), 3]; r = path_dir(a, t); vis = a[max(0, i - 1), 5] > .3
        if r is None:
            f = a[i:np.searchsorted(a[:, 0], t + 4), 4]; res = "vuelve" if len(f) and np.any(np.abs(wrap(f - old)) < 15) else "quieto"
        else:
            eo, en = abs(wrap(r - old)), abs(wrap(r - new)); res = "acierto" if en < eo - 5 else ("falsa" if en > eo + 10 else "neutra")
        out.append((s.hms, s.who, round(t - s.T0, 1), k[6:10], res, round(float(wrap(new - old))), None if r is None else round(float(wrap(r - old))), vis))
    return out
def err(a, s):
    """Error de rumbo al caminar (líneas visibles) y tiempo con error >30°: coste de reaccionar tarde."""
    e = []
    for i in range(0, len(a), 6):
        if a[i, 0] < s.arm + 1 or a[i, 0] > s.flat_end or a[i, 5] < .3: continue
        r = path_dir(a, a[i, 0], dmin=.5, tmax=3.5, dwalk=.8)
        if r is not None: e.append(abs(wrap(r - a[i, 3])))
    return np.array(e)
def one(x): s, v = x; a, ev = run(s, v); return judge(a, ev, s), err(a, s)
def table(S, V, ex, det=False):
    for k, v in V.items():
        J = []; E = {}
        for s, (j, e) in zip(S, ex.map(one, [(s, v) for s in S])): J += j; E.setdefault(s.who, []).append(e)
        c = collections.Counter((x[3], x[4]) for x in J); e = np.concatenate([np.concatenate(x) for x in E.values()])
        print(f"{k:26s}", "GAZE", {r: c[("ANTI", r)] for r in ("acierto", "neutra", "falsa", "vuelve", "quieto")}, "MOVE", {r: c[("REAL", r)] for r in ("acierto", "neutra", "falsa", "vuelve", "quieto")}, f"| error andando med {np.median(e):.1f}° p90 {np.percentile(e,90):.0f}° >30°: {100*np.mean(e>30):.1f} %", {w: f"{100*np.mean(np.concatenate(x)>30):.1f}" for w, x in E.items()}, flush=True)
        if det: print(*[x for x in J if x[3] == "ANTI"], sep="\n")
if __name__ == "__main__":
    S = [s for s in sessions() if not s.stairs]; who = [x for x in sys.argv[1:] if x[0] != "-"]; S = [s for s in S if not who or s.who in who]
    H = dict(P, heading_head_support=True)
    V = {"postura": P, "sin anticipar mirada": dict(P, gaze_anticipate_hold_s=1e9), "mirada 45°": dict(P, gaze_anticipate_deg=45.)}
    if "--barrido" in sys.argv:
        for b in (0., .6, 1.):
            for d in (.25, .8, 1.5): V[f"cabeza mezcla {b} duda {d}"] = dict(H, heading_head_blend=b, heading_head_doubt_s=d)
    else: V = {"postura": P, "cabeza": H, **{f"cabeza + mirada<{a}° {h}s": dict(H, gaze_small_turn_deg=a, gaze_small_hold_s=h) for a in (50., 75.) for h in (.9, 1.2, 1.6)}}
    with X(5) as ex: table(S, V, ex)

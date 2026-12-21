"""Solo apariciones que el refase puede tocar: hueco antes→después en la misma aparición, por margen/espera."""
import itertools, numpy as np
from concurrent.futures import ProcessPoolExecutor as X
from banco import sessions, replay
from e6_rejilla import run, P
import e6_rejilla as e6
def ph(a):
    s, v = a; r = replay(s, v); arr, n, bad = run(s, v); e = [x[0] - s.T0 for x in r["ev"] if x[1] == "GRID_REPHASE"]; g = [x[0] - s.T0 for x in r["ev"] if x[1] == "GAZE_DOWN_ENTER"]
    o = []
    for x in arr:
        k = [q for q in e if 0 <= x[0] - q < .25]
        if k: o.append((x[0], x[1], k[0] - max([q for q in g if q <= k[0] + 1e-6]), x[3]))
    return s.hms, s.who, np.array(o).reshape(-1, 4), bad
if __name__ == "__main__":
    S = [s for s in sessions() if not s.stairs]; G = dict(P, gaze_rephase_enabled=True, display_height_px=1080)
    with X(5) as ex:
        B = {h: a for h, _, a, in ((s.hms, 0, r[0]) for s, r in zip(S, ex.map(run, S, [P] * len(S))))}
        for m, e, r in [(.05, 0., 25), (.1, .35, 25), (.05, .35, 12), (.1, .35, 12), (.15, .35, 12), (.05, .5, 12), (.1, .5, 12), (.1, .5, 6), (.15, .5, 12), (.1, .7, 8)]:
            v = dict(G, gaze_rephase_margin_frac=m, gaze_settle_max_s=e, gaze_settle_rate_dps=r); q = []; bad = 0
            for h, w, a, b in ex.map(ph, [(s, v) for s in S]):
                bad += b
                for x in a:
                    y = [z for z in B[h] if abs(z[0] - x[0]) < .9]
                    if y: q.append((w, y[0][1], x[1], x[2]))
            z = np.array([x[1:] for x in q])
            print(f"margen {m:.2f} espera {e:.2f} ritmo {r:2d}: n={len(z)} hueco {100*np.nanmedian(z[:,0]):.0f}→{100*np.nanmedian(z[:,1]):.0f} cm (media {100*np.nanmean(z[:,0]):.0f}→{100*np.nanmean(z[:,1]):.0f}), ≤12 cm {100*np.mean(z[:,0]<=.12):.0f}→{100*np.mean(z[:,1]<=.12):.0f} %, espera med {1e3*np.median(z[:,2]):.0f} p90 {1e3*np.percentile(z[:,2],90):.0f} ms, con líneas visibles {bad}", {w: f"{100*np.nanmean([x[1] for x in q if x[0]==w]):.0f}→{100*np.nanmean([x[2] for x in q if x[0]==w]):.0f}" for w in sorted({x[0] for x in q})}, flush=True)

"""Recentrado lateral: cuánto se apartan las filas cercanas (0,15-1 m) y cuánto se mueven. Argumentos: «no» o ajustes lane_recenter_* sin prefijo
(tau_s=0.5,deadband_m=0.07,near_mps=0.2,far_mps=0.6). NUEVAS=1: las tomas del 18-dic con metrónomo."""
import os, sys, time, pickle, numpy as np; from concurrent.futures import ProcessPoolExecutor as X
from banco import replay; import e33_giros as G; from pathlib import Path
C = Path("/Volumes/HumanDev/ANDA/Cache/claude-tmp")
def one(x):
    f, v = x; s = pickle.load(open(f, "rb")); R = []; U = {}; last = {}
    def cb(now, r, core):
        T, L = core.track, core.pose_buffer.latest
        if T is None or L is None or now > s.flat_end or now < s.arm + .5: return
        su, uu = T.world_to_local(L.pos_ros[:2]); U.setdefault(T.track_id, []).append((now, uu)); n = []; mv = 0.
        for l in T.lines_by_row.values():
            a, b = T.world_to_local(l.center_xy)
            if .15 < a - su < 1.: n.append(b); p = last.get(l.line_id); mv = max(mv, 0. if p is None else abs(b - p))
            last[l.line_id] = b
        if n and r.state_code.startswith("ACTIVE"): R.append((now, T.track_id, np.median(n), mv))
    r = replay(s, v, on_step=cb); o = []; U = {k: np.array(u) for k, u in U.items()}
    for now, k, b, mv in R:
        u = U[k]; i, j = np.searchsorted(u[:, 0], (now - .6, now + .6)); o.append((abs(b - u[i:j, 1].mean()), mv, now))
    return np.array(o).reshape(-1, 3), r["ms"]
if __name__ == "__main__":
    F = sorted((C / ("sesiones2-nuevas" if os.environ.get("NUEVAS") else "sesiones2")).glob("*.pkl"), reverse=True)
    with X(int(os.environ.get("PROC", 4))) as ex:
        for k in sys.argv[1:]:
            v = dict(G.cfg(("giro", "recuperacion")), **({} if k == "no" else {"lane_recenter_enabled": True, **{"lane_recenter_" + a: float(b) for a, b in (z.split("=") for z in k.split(",") if "=" in z)}}))
            t = time.time(); Q = list(ex.map(one, [(f, v) for f in F])); a = np.concatenate([q[0] for q in Q]); o = a[:, 0]; dt = 1 / 30
            print(f"{k:60s} med {100*np.median(o):.1f} p90 {100*np.percentile(o,90):.1f} p99 {100*np.percentile(o,99):.1f} cm | >12 cm {100*np.mean(o>.12):.1f}% >22 cm {100*np.mean(o>.22):.1f}% | filas cercanas moviéndose {100*np.mean(a[:,1]>2e-4):.0f}% del tiempo, {100*a[:,1].sum()/(len(a)*dt):.1f} cm/s de media | {np.mean([q[1] for q in Q]):.2f} ms/paso [{time.time()-t:.0f}s]", flush=True)

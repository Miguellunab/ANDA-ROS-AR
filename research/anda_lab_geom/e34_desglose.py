"""En cada giro de la versión estable: qué hacía el núcleo entre que la cabeza apunta al rumbo nuevo y que la pista gira."""
import collections, numpy as np
from concurrent.futures import ProcessPoolExecutor as X
from banco import replay
from e33_giros import todas, cfg, giros, wrap
def one(s):
    R = []
    def cb(now, r, core):
        L = core.pose_buffer.latest; tr = core.track; bad = tr is None or L is None; h = core.heading_tracker
        R.append((now, *((np.nan,) * 6 if bad else (L.pos_ros[0], L.pos_ros[1], np.degrees(np.arctan2(tr.heading_xy[1], tr.heading_xy[0])), np.degrees(np.arctan2(h.head_fwd_xy[1], h.head_fwd_xy[0])), core._gaze_opacity if r.quads_gl else 0., L.recenter_gen))))
        M.append(r.motion_state if r.state_code != "TRACKING_LOST" else "PERDIDO")
    M = []; replay(s, cfg(), on_step=cb); a = np.array(R, float); t = a[:, 0]; M = np.array(M); out = []
    for nom, who, tp, ang, ret, mal in giros(a, s):
        if ret is None or ret <= 0: continue
        # ventana: desde que la cabeza llega al rumbo nuevo hasta que llega la pista
        k = np.abs(t - s.T0 - tp) < 5; i = np.flatnonzero(k); new = None
        out.append((abs(ang), ret, mal, collections.Counter(M[(t > s.T0 + tp - 1.0) & (t < s.T0 + tp + ret)]).most_common()))
    return out
if __name__ == "__main__":
    with X(8) as ex: G = [g for r in ex.map(one, todas()) for g in r]
    for nom, lo, hi in (("45-90°", 45, 90), ("90-150°", 90, 150), ("media vuelta", 150, 181)):
        g = [x for x in G if lo <= x[0] < hi]; c = collections.Counter()
        for x in g:
            n = sum(v for _, v in x[3]) or 1
            for k, v in x[3]: c[k] += v / n / len(g)
        print(f"{nom:13s} n={len(g)} retraso med {np.median([x[1] for x in g]):.2f} p90 {np.percentile([x[1] for x in g], 90):.2f} mal med {np.median([x[2] for x in g]):.2f} s |", {k: f"{100*v:.0f}%" for k, v in c.most_common()})

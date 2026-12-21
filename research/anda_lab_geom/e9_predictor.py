"""¿Qué anticipa mejor el rumbo del camino mientras se anda? Error frente al camino futuro (no causal), por persona."""
import numpy as np
from concurrent.futures import ProcessPoolExecutor as X
from banco import sessions, replay
from e8_rumbo import path_dir, wrap, P
def f(s):
    R = []; H = []
    def cb(now, r, core):
        L = core.pose_buffer.latest; tr = core.track; m = core._last_motion
        if tr is None or L is None: R.append((now,) + (np.nan,) * 12); return
        h = core.heading_tracker.head_fwd_xy; H.append((now, *h)); 
        while H[0][0] < now - 1.0: H.pop(0)
        hs = np.mean([x[1:] for x in H], 0); g = lambda v: np.nan if v is None else np.degrees(np.arctan2(v[1], v[0]))
        R.append((now, *L.pos_ros[:2], g(tr.heading_xy), g(h), core._gaze_opacity if r.quads_gl else 0., L.recenter_gen, g(m.move_dir_xy) if m else np.nan, (m.heading_sigma_deg or np.nan) if m else np.nan, m.is_walking if m else 0, g(hs), np.hypot(*hs), m.v_comp_mps if m else 0))
    r = replay(s, P, on_step=cb); a = np.array(R, float); o = []
    for i in range(0, len(a), 8):
        if a[i, 0] < s.arm + 1 or a[i, 0] > s.flat_end or not a[i, 9] or not np.isfinite(a[i, 7]): continue
        t = path_dir(a[:, :7], a[i, 0], dmin=.5, tmax=3.5, dwalk=.8)
        if t is not None: o.append([t, a[i, 3], a[i, 7], a[i, 4], a[i, 10], a[i, 8], a[i, 12], a[i, 11]])
    return s.who, s.hms, np.array(o).reshape(-1, 8)
def mix(m, h, w): z = (1 - w) * np.exp(1j * np.radians(m)) + w * np.exp(1j * np.radians(h)); return np.degrees(np.angle(z))
if __name__ == "__main__":
    S = [s for s in sessions() if not s.stairs]
    with X(5) as ex: Q = list(ex.map(f, S))
    np.save("/private/tmp/claude-501/s/991947982066/scratchpad/pred.npy", np.array([(w, h, a) for w, h, a in Q], object), allow_pickle=True)
    for who in ("Miguel", "P02", "P03", "P04"):
        a = np.vstack([q[2] for q in Q if q[0] == who]); t = a[:, 0]; print(who, "n", len(a))
        for n, v in {"pista": a[:, 1], "marcha": a[:, 2], "cabeza": a[:, 3], "cabeza 1 s": a[:, 4], "mezcla .3": mix(a[:, 2], a[:, 4], .3), "mezcla .5": mix(a[:, 2], a[:, 4], .5), "mezcla .7": mix(a[:, 2], a[:, 4], .7)}.items():
            e = abs(wrap(v - t)); print(f"   {n:11s} med {np.median(e):5.1f} p90 {np.percentile(e,90):5.1f}  >30° {100*np.mean(e>30):4.1f} %")
        d = abs(wrap(a[:, 2] - a[:, 4]))
        for lo, hi in ((0, 25), (25, 60), (60, 181)):
            k = (d >= lo) & (d < hi)
            if k.sum() > 8: print(f"   desacuerdo {lo}-{hi}°: {100*k.mean():.0f} % | marcha {np.median(abs(wrap(a[k,2]-t[k]))):.0f}°  cabeza {np.median(abs(wrap(a[k,4]-t[k]))):.0f}°  pista {np.median(abs(wrap(a[k,1]-t[k]))):.0f}°")

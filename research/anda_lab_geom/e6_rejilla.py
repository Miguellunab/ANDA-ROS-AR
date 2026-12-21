"""Primera fila visible al bajar la mirada. Para cada aparición de las líneas (opacidad 0 → >0,5):
hueco = distancia entre el borde inferior REAL de la imagen (1080 filas) y la primera fila, medido cuando la mirada ya
se asentó (0,6 s después) y parado; retraso = desde 42° hasta opacidad 0,5; y refases con líneas visibles (debe ser 0)."""
import sys, numpy as np
from banco import sessions, replay
from anda_ar_v03.pose_buffer import display_floor_near_bound_along_track as nb, ros_quat_to_ypr_deg as ypr
P = dict(posture_comp_enabled=True)
G = dict(P, gaze_rephase_enabled=True, display_height_px=1080)
V = {"d2ee535": {}, "postura": P, "refase sin espera m.10": dict(G, gaze_settle_max_s=0., gaze_rephase_margin_frac=.10)}
V.update({f"refase m{m:.2f} e{e}": dict(G, gaze_rephase_margin_frac=m, gaze_settle_max_s=e) for m in (.05, .1, .15, .2) for e in (.35,)})
V["refase m0.10 e0.6"] = dict(G, gaze_rephase_margin_frac=.10, gaze_settle_max_s=.6)
def run(s, over):
    R = []
    def cb(now, r, core):
        L = core.pose_buffer.latest
        if L is None or core.track is None or core.z_floor_m is None: R.append((now, 0, 0, np.nan, np.nan, 0)); return
        op = core._gaze_opacity if r.quads_gl else 0.; pit = ypr(L.quat_ros_xyzw)[1]
        lo, _ = nb(L.pos_ros, L.quat_ros_xyzw, core.z_floor_m, core.track.heading_xy, core.calib.display_optics, height=1080, bottom_margin_frac=0.)
        s0, _ = core.track.world_to_local(L.pos_ros[:2]); half = .5 * core.cfg.thickness_cm / 100
        d = sorted(core.track.world_to_local(l.center_xy)[0] - s0 for l in core.track.lines_by_row.values() if l.in_glasses_fov)
        gap = np.nan; first = np.nan
        if lo is not None:
            v = [x for x in d if x - half >= lo - .005]
            if v: first = v[0]; gap = v[0] - half - max(lo, 0)
        m = core._last_motion; R.append((now, op, pit, gap, first, m.v_comp_mps if m else 0))
    r = replay(s, over, on_step=cb); a = np.array(R, float); ev = [e for e in r["ev"] if e[1] == "GRID_REPHASE"]
    bad = sum(a[max(0, np.searchsorted(a[:, 0], e[0]) - 1), 1] > .02 for e in ev); out = []
    t = a[:, 0]; on = np.flatnonzero((a[1:, 1] > .5) & (a[:-1, 1] <= .5)) + 1
    for i in on:
        if t[i] < s.arm + .5 or t[i] > s.flat_end: continue
        k = np.searchsorted(t, t[i] + .6); w = slice(k, np.searchsorted(t, t[i] + 1.1))
        if k >= len(a) or (a[i:w.stop, 1] < .5).any(): continue
        j = i
        while j > 0 and a[j - 1, 2] >= 42 and t[i] - t[j - 1] < 2: j -= 1
        out.append((t[i] - s.T0, np.nanmedian(a[w, 3]) if np.isfinite(a[w, 3]).any() else np.nan, np.nanmedian(a[w, 4]) if np.isfinite(a[w, 4]).any() else np.nan, np.median(a[w, 5]), t[i] - t[j], np.median(a[w, 2])))
    return np.array(out).reshape(-1, 6), len(ev), bad
if __name__ == "__main__":
    S = [s for s in sessions(sys.argv[1:] or None) if not s.stairs]; T = {}
    from concurrent.futures import ProcessPoolExecutor as X
    ex = X(5)
    for k, v in V.items():
        n = b = 0; A = []
        for s, (a, e, x) in zip(S, ex.map(run, S, [v] * len(S))):
            n += e; b += x; A += [(s.who, *r) for r in a]
        T[k] = A
        q = np.array([r[1:] for r in A]); st = q[:, 3] < .15
        f = lambda z: f"hueco med {100*np.nanmedian(z[:,1]):5.1f} p90 {100*np.nanpercentile(z[:,1],90):5.1f} cm, primera a {np.nanmedian(z[:,2]):.2f} m, ≤12 cm {100*np.mean(z[:,1]<=.12):.0f} %, retraso med {1e3*np.median(z[:,4]):.0f} p90 {1e3*np.percentile(z[:,4],90):.0f} ms"
        print(f"{k:22s} apariciones {len(q)} | parado (n={st.sum()}): {f(q[st])} | andando (n={(~st).sum()}): {f(q[~st])} | refases {n}, con líneas visibles {b}", flush=True)
        print("   por persona, parado:", {w: round(100 * float(np.nanmedian([r[2] for r in A if r[0] == w and r[4] < .15] or [np.nan])), 1) for w in sorted({r[0] for r in A})})

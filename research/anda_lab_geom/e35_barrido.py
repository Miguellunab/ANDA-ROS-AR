"""Barrido rápido del giro: mismo núcleo, sin construir filas (no influyen en el rumbo). Sesiones en caché binaria."""
import sys, pickle, time, json, numpy as np
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor as X
from banco import replay
import e33_giros as G
from anda_ar_v03.spatial_core import SpatialFloorCore
C = Path("/Volumes/HumanDev/ANDA/Cache/claude-tmp/sesiones2.pkl")
SpatialFloorCore._update_track_rows = lambda self, *a, **k: []
def run(s, over):
    R = []
    def cb(now, r, core):
        L = core.pose_buffer.latest; tr = core.track; bad = tr is None or L is None; h = core.heading_tracker
        R.append((now, *((np.nan,) * 6 if bad else (L.pos_ros[0], L.pos_ros[1], np.degrees(np.arctan2(tr.heading_xy[1], tr.heading_xy[0])), np.degrees(np.arctan2(h.head_fwd_xy[1], h.head_fwd_xy[0])), core._gaze_opacity if r.state_code.startswith("ACTIVE") else 0., L.recenter_gen))))
    r = replay(s, over, on_step=cb); return np.array(R, float), r["ev"]
def one(x):
    f, v = x; s = pickle.load(open(f, "rb")); a, ev = run(s, v); ev = [(t, "TRACK_REALIGNED_TO_MOVE" if k == "TRACK_TURN" else k, d) for t, k, d in ev]; return G.giros(a, s), G.judge(a, ev, s), G.err(a, s)
if __name__ == "__main__":   # una toma por fichero y pocos procesos: con todas en cada proceso el Mac se quedó sin memoria
    D = C.with_suffix(""); D.mkdir(exist_ok=True)
    if not any(D.glob("*.pkl")):
        for s in G.todas():
            s.lines = None; pickle.dump(s, open(D / f"{len(s.states):06d}_{s.name}.pkl", "wb"))
    F = sorted(D.glob("*.pkl"), reverse=True); V = {} if "solo" in sys.argv else {"estable": G.cfg()}
    for a in sys.argv[1:]:
        if a != "solo": V["giro " + a] = G.cfg(("giro",), **{k: float(v) for k, v in (z.split("=") for z in a.split(","))})
    with X(4) as ex:
        for k, v in V.items():
            t = time.time(); R = list(ex.map(one, [(f, v) for f in F])); print(G.fila(k, R), f"[{time.time()-t:.0f}s]", flush=True)

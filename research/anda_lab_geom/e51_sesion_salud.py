import sys, numpy as np
from banco import *; import e33_giros as G
s = Session(sys.argv[1])
for k, over in (("como sonó antes", {}), ("con recuperacion", {"health_recover_after_s": .9, "health_recover_same_frame_s": .6})):
    st = []; r = replay(s, {**G.cfg(("giro",)), **over}, on_step=lambda n, q, c: st.append((n, c.health.state)))
    a = np.array([x[0] for x in st]); h = np.array([x[1] != "HEALTHY" for x in st]); l = np.array([x[1] == "LOST" for x in st]); m = a > s.arm; dt = np.diff(a, prepend=a[0])
    rec = [(round(e[0] - s.T0, 1), e[2][:48]) for e in r["ev"] if e[1] == "TRACKER_RECOVERED"]
    print(f"{k:16s} sin líneas por salud {(dt*h*m).sum():.1f} s (sin pose {(dt*l*m).sum():.1f} s) episodios {rec}")

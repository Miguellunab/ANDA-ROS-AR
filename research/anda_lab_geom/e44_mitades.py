"""Una sesión real vista con las dos versiones: giros, y tramo a tramo rumbo de cabeza, camino y pista."""
import sys, numpy as np
from banco import *; from e33_giros import run, giros, judge, wrap, cfg, suave
s = Session(sys.argv[1]); fin = float(sys.argv[2]); s.flat_end = s.T0 + fin; R = {}
for k, v in (("estable", cfg()), ("giro", cfg(("giro",)))):
    a, ev = run(s, v); R[k] = a; print("==", k); print(*giros(a, s), sep="\n"); print(*judge(a, ev, s), sep="\n")
a, b = R["estable"], R["giro"]; q = suave(a); t = a[:, 0] - s.T0; o = []
print(" t   cabeza camino | pista estable / giro")
for x in np.arange(60, fin, .5):
    i = np.searchsorted(t, x); j = np.searchsorted(t, x + .6)
    if j >= len(t): break
    d = q[j] - q[i]; c = np.degrees(np.arctan2(d[1], d[0])) if np.linalg.norm(d) > .1 else np.nan; print(f"{x:5.1f} {a[i,4]:6.0f} {c:6.0f} | {a[i,3]:6.0f} {b[i,3]:6.0f}")

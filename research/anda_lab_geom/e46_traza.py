"""Traza fina cabeza/pista alrededor de los giros de una sesión."""
import sys; from banco import *; from e33_giros import run, cfg
s = Session(sys.argv[1]); a, ev = run(s, cfg(("giro",))); t = a[:, 0] - s.T0
for x0 in map(float, sys.argv[2].split(",")):
    print(f"--- {x0}"); i0 = np.searchsorted(t, x0 - 1.2)
    for i in range(i0, np.searchsorted(t, x0 + 3.2), 4):
        w = (a[min(i + 2, len(a) - 1), 4] - a[i - 2, 4] + 180) % 360 - 180; print(f"{t[i]:.2f} cab {a[i,4]:.0f} ({w/(t[i+2]-t[i-2]):+.0f}/s) pista {a[i,3]:.0f}", end=" | ")
    print()

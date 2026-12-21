"""Cronología de una sesión de anda-giro: giros por mitad, eventos y postura."""
import sys, numpy as np
from banco import *; from e33_giros import run, giros, wrap, cfg
s = Session(sys.argv[1]); T = lambda t: round(t - s.T0, 1); import collections
for e in s.events:
    if e["type"] in ("LAB_ARMED", "LAB_MEJORA", "mark_incident") or any(k in e["type"] for k in ("TRACK", "RECENTER", "INCID", "CORE")): print(T(e["mono_ns"] * 1e-9), e["type"], str(e.get("payload"))[:170])
t = np.array([p["mono_ns"] for p in s.poses]) * 1e-9; g = np.array([p["pose"][:3] for p in s.poses]); st = np.array([p["status"] for p in s.poses])
L = s.lines; lt = np.array([l["mono_ns"] for l in L]) * 1e-9; ms = collections.Counter(); print(list(L[0])[:20])
for a in np.arange(0, t[-1] - s.T0, 4):
    k = (t - s.T0 >= a) & (t - s.T0 < a + 4); m = (lt - s.T0 >= a) & (lt - s.T0 < a + 4)
    if k.any(): q = g[k]; print(f"{a:5.0f}s recorrido {np.linalg.norm(np.diff(q[::10], axis=0), axis=1).sum():.2f} m altura {q[:,1].mean():+.2f} perdido {100*np.mean(st[k]!=0):.0f}% lineas {100*np.mean([bool(L[i]['quads']) for i in np.flatnonzero(m)]):.0f}%")

"""Coste del núcleo por paso, en serie y alternando (Mac en reposo)."""
import numpy as np, time
from banco import sessions, replay
from e11_candidata import cfg, MEJORAS_POR_DEFECTO as M
S = sessions(["14-41", "15-47", "10-55"]); V = {"d2ee535": {}, "todo": cfg(M, .33), "todo 42": cfg(M, .42), **{f"solo {m}": cfg([m], .42) for m in M}, "solo 33 cm": cfg([], .33)}
T = {k: [] for k in V}
for rep in range(3):
    for k, v in V.items():
        c = time.process_time(); r = [replay(s, v) for s in S]; T[k].append((np.median([x["ms"] for x in r]), 1e3 * (time.process_time() - c) / sum(len(x["t"]) for x in r)))
for k, t in T.items(): print(f"{k:14s} paso {min(x[0] for x in t):.3f} ms · total con poses {min(x[1] for x in t):.3f} ms por paso")

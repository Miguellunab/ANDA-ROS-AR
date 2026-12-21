"""Una sesión de anda-giro, mitad por mitad, con la configuración que sonó en cada una (se reproduce con el mismo núcleo)."""
import sys, numpy as np
from banco import *; from e33_giros import giros, judge, wrap, cfg
from e35_barrido import run as _run
s = Session(sys.argv[1]); cut = float(sys.argv[2]); orden = sys.argv[3].split(); s.flat_end = s.T0 + 1e9
from anda_ar_v03.lab_run import MEJORAS
V = {"estable": dict(cfg(), **{c: v[0] for c, v in MEJORAS["giro"].items()}), "giro": cfg(("giro",))}   # la toma grabada ya traía el giro encendido: apagarlo a mano
def run(s, v):
    a, ev = _run(s, v); return a, [(t, "TRACK_REALIGNED_TO_MOVE" if k == "TRACK_TURN" else k, d) for t, k, d in ev]
R = {k: run(s, v) for k, v in V.items()}
for k, h in [(k, h) for h in (0, 1) for k in ("giro", "estable")]:
    real = "SONÓ" if orden[h] == k else "contrafactual"; a, ev = R[k]; lo, hi = (0, cut) if h == 0 else (cut, 1e9)
    G = [g for g in giros(a, s) if lo <= g[2] < hi]; J = [x for x in judge(a, ev, s) if lo <= x[2] - 0 < hi]
    t = a[:, 0] - s.T0; m = (t >= lo) & (t < hi) & np.isfinite(a[:, 3]); tr = a[m, 3]; d = np.abs(wrap(np.diff(tr))); big = d >= 8
    dd = [g[4] if g[4] is not None else 5. for g in G]
    print(f"{k:8s} (mitad {h+1}, {real}): giros {len(G)} retraso med {np.median(dd):.2f} s, p75 {np.percentile(dd,75):.2f}, mal visible {sum(g[5] for g in G):.1f} s | saltos de pista >=8°: {big.sum()} | realineaciones {len(J)}")
    print("   ", [(g[2], g[3], g[4]) for g in G])

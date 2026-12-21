"""¿Qué altura efectiva necesita cada persona? Se ajusta con UNA sesión y se valida en las demás (otro día incluido)."""
import sys, numpy as np, banco, e3_temporal
from banco import OUT, Session, sessions
from e4_suelo import ref, slip
from e11_candidata import cfg, MEJORAS_POR_DEFECTO as M
C = cfg(M, .33); f, u = .08, .19
S = [s for s in sessions() if not s.stairs] + [Session(OUT / "fisicas/sesiones/2026-12-15_09-08-58_P02_anclaje")]; S[-1].flat_end = S[-1].poses[-1]["mono_ns"] * 1e-9 - 4
D = {}
for s in S:
    g = ref(s)
    if g is None or len(g) < 12: continue
    p = np.radians(g[:, 1]); need = g[:, 3] + f * np.sin(p) + u * (1 - np.cos(p)); e = slip(s, C, g)[0]; e = e[np.isfinite(e)]
    D[s.name] = (s, g, float(np.median(need)), float(np.median(e)))
    b = " ".join(f"{lo}-{hi}: {np.median((need-s.H)[(g[:,1]>=lo)&(g[:,1]<hi)]):+.2f}({((g[:,1]>=lo)&(g[:,1]<hi)).sum()})" for lo, hi in ((35, 50), (50, 65), (65, 75), (75, 90)) if ((g[:, 1] >= lo) & (g[:, 1] < hi)).sum() > 3)
    print(f"{s.name[5:46]:42s} H {s.H:.2f} efectiva {np.median(need):.3f} ({np.median(need)-s.H:+.3f}) n={len(g)} patinaje ahora {np.median(e):+.1f} | dif por inclinación {b}", flush=True)
print("\najuste con una sesión -> patinaje en las otras de la misma persona")
for w in ("Miguel", "P02", "P03", "P04"):
    L = [v for v in D.values() if v[0].who == w]; a, b = [], []
    for i, x in enumerate(L):
        for j, y in enumerate(L):
            if i != j: e = slip(y[0], C | {}, y[1])[0] if 0 else 100 * (1 - (np.nan_to_num(0) + (1 - y[3] / 100) * np.median(y[1][:, 3]) + x[2] - x[0].H) / np.median(y[1][:, 3])); a.append(abs(y[3])); b.append(abs(e))
    if a: print(w, f"|patinaje| {np.mean(a):.1f} -> {np.mean(b):.1f}  (peor {max(a):.1f} -> {max(b):.1f}), pares {len(a)}")

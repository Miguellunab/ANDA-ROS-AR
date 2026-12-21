"""Pareado: la misma grabación con y sin quieto/firme. En cada media vuelta: s desde que la cabeza cruza 90° hasta que la pista queda a <20° del
rumbo final, y s con líneas visibles en diagonal (20-160° del rumbo final). Parado sin girar el cuerpo: reorientaciones visibles."""
import sys, json, numpy as np
from banco import OUT, Session
from e8_rumbo import run, wrap
from e11_candidata import cfg
B = ("postura", "rejilla", "rumbo", "mirada"); F = OUT / "fisicas/sesiones"
V = {"validada": cfg(B, .33), "+quieto": cfg((*B, "quieto"), .33), "+firme": cfg((*B, "firme"), .33), "+quieto+firme": cfg((*B, "quieto", "firme"), .33)}
for z in sys.argv[2:]: V[z] = dict(V["+quieto+firme"], **{k: float(v) for k, v in (y.split("=") for y in z.split(","))})
def turns(a):
    """Medias vueltas reales: rumbo de cabeza (media 1 s) que cambia >130° entre 3 s antes y 4 s después."""
    t = a[:, 0]; h = np.unwrap(np.radians(a[:, 4])); h = np.degrees(np.convolve(np.pad(h, 15, "edge"), np.ones(31) / 31, "valid")); out = []; i = 0
    while i < len(a):
        j, e = np.searchsorted(t, t[i] - 3), min(len(a) - 1, np.searchsorted(t, t[i] + 4))
        if abs(h[e] - h[j]) > 130 and abs(h[i] - h[j]) >= 90 and t[e] - t[j] > 6: out.append((i, h[e])); i = np.searchsorted(t, t[i] + 6)
        else: i += 1
    return out
for n in sys.argv[1].split(","):
    s = Session(F / n); k = json.load(open(OUT / f"fisicas/{n}.clave.json"))["pasos"]; fin = k[-1]["mono_ns"] * 1e-9; head = [(p["mono_ns"] * 1e-9, q["mono_ns"] * 1e-9) for p, q in zip(k, k[1:]) if p["etiqueta"].split()[0] in ("cabeza", "guiñada", "ladeo", "vistazo", "balanceo", "base")]
    print("==", n[11:])
    for nm, o in V.items():
        a, ev = run(s, o); a = a[np.isfinite(a).all(1) & (a[:, 0] < fin)]; t = a[:, 0]; D = []; G = []
        for i, h in turns(a):
            m = slice(i, np.searchsorted(t, t[i] + 12)); e = abs(wrap(a[m, 3] - h)); g = np.flatnonzero(e < 20); D.append(t[m][g[0]] - t[i] if len(g) else 12.); G.append(np.sum((e > 20) & (e < 160) & (a[m, 5] > .3)) / 30)
        r = [(round(T - k[0]["mono_ns"] * 1e-9), x[6:10]) for T, x, _ in ev if x in ("TRACK_ANTICIPATED_GAZE", "TRACK_REALIGNED_TO_MOVE") and any(p < T < q for p, q in head) and a[min(len(a)-1, max(0, np.searchsorted(t, T) - 2)), 5] > .3]
        print(f"{nm:16s} medias vueltas {len(D)}: tarda med {np.median(D) if D else 0:.1f} máx {max(D, default=0):.1f} s, en diagonal visible {sum(G):.1f} s en total | fase de cabeza: reorientaciones visibles {len(r)} {r}", flush=True)

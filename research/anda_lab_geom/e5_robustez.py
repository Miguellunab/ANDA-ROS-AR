"""Validación de la postura: (a) un parámetro dejando fuera a cada persona, (b) sensibilidad a la altura escrita,
(c) estabilidad del suelo, eventos y tiempo en negro por variante en todas las sesiones (llanas y escaleras)."""
import numpy as np, collections
from banco import sessions, replay
from e4_suelo import ref, slip
V = {"d2ee535": {}, "postura": dict(posture_comp_enabled=True), "post+.967": dict(posture_comp_enabled=True, floor_vio_scale=.967)}
A = sessions(); S = [(s, ref(s)) for s in A if not s.stairs]; S = [x for x in S if x[1] is not None]
M = lambda s, g, a: s.H - a * (.08 * np.sin(np.radians(g[:, 1])) + .19 * (1 - np.cos(np.radians(g[:, 1]))))
who = sorted({s.who for s, _ in S})
for out in who:
    tr = {w: [x for x in S if x[0].who == w] for w in who if w != out}
    c = lambda a: np.mean([abs(np.median(np.concatenate([100 * (1 - M(s, g, a) / g[:, 3]) for s, g in L]))) ** 1 for L in tr.values()])
    G = np.linspace(0, 2, 81); a = G[np.argmin([c(x) for x in G])]
    e = np.concatenate([slip(s, dict(posture_comp_enabled=True, posture_f_m=.08 * a, posture_u_m=.19 * a), g)[0] for s, g in S if s.who == out])
    b = np.concatenate([slip(s, {}, g)[0] for s, g in S if s.who == out]); e = e[np.isfinite(e)]; b = b[np.isfinite(b)]
    print(f"ajustado sin {out}: factor {a:.2f} | patinaje en {out}: base {np.median(b):+.1f} → {np.median(e):+.1f} cm/m, p90|·| {np.percentile(abs(b),90):.1f} → {np.percentile(abs(e),90):.1f}")
for dH in (-.05, 0, .05):
    print("altura escrita", f"{100*dH:+.0f} cm:", "  ".join(f"{w} {np.median(np.concatenate([(lambda r: 100*(1-np.interp(g[:,0], r['t'], [x.current_height_above_floor_m or np.nan for x in r['st']])/g[:,3]))(replay(s, V['postura'], height=s.H+dH)) for s, g in S if s.who==w])):+.1f}" for w in who))
for s in A:
    o = []
    for k, v in V.items():
        r = replay(s, v); t = r["t"]; m = (t > s.arm + 1) & (t < s.flat_end); st = [x for x, q in zip(r["st"], m) if q]; z = np.array([np.nan if x.z_floor_m is None else x.z_floor_m for x in st]); tt = t[m]
        black = np.mean([not x.quads_gl for x in st]) * 100; bad = 100 * np.mean([x.state_code not in ("SPATIAL_READY", "TRACKING", "GUIDING") for x in st])
        gen = np.array([x.generation if hasattr(x, "generation") else 0 for x in st])
        d1 = np.abs(z[30:] - z[:-30]); d1 = d1[np.isfinite(d1)]       # cambio del suelo en 1 s
        ev = collections.Counter(e[1] for e in r["ev"] if e[0] > s.arm + 1)
        o.append((k, black, 100 * np.nanstd(z), 100 * np.percentile(d1, 95), ev, collections.Counter(x.state_code for x in st)))
    print(f"{s.name[11:42]}  " + " | ".join(f"{k}: sin líneas {b:4.1f}% σz {sd:4.1f} Δ1s p95 {d:4.1f} cm" for k, b, sd, d, _, _ in o))
    base = o[0][4]
    for k, *_, ev, sc in o[1:]:
        q = {x: (base[x], ev[x]) for x in set(base) | set(ev) if base[x] != ev[x]}
        if q: print("      ", k, q)

"""Ángulo entre la pista y el camino realmente andado (recta entre paradas): si no es 0, las líneas se corren de lado al avanzar."""
import sys, json, numpy as np
from banco import OUT, Session
from e8_rumbo import run, wrap
from e11_candidata import cfg, MEJORAS_POR_DEFECTO as M
n = sys.argv[1]; s = Session(OUT / "fisicas/sesiones" / n); k = json.load(open(OUT / f"fisicas/{n}.clave.json"))["pasos"]; t0 = k[0]["mono_ns"] * 1e-9
a, ev = run(s, cfg(M, .36))
for p, q in zip(k, k[1:]):
    if not p["etiqueta"].startswith(("ida", "vuelta")): continue
    w = a[(a[:, 0] > p["mono_ns"] * 1e-9) & (a[:, 0] < q["mono_ns"] * 1e-9)]; v = np.gradient(w[:, 1:3], w[:, 0], axis=0); c = np.convolve(np.hypot(*v.T), np.ones(15) / 15, "same") > .25
    if c.sum() < 20: print(p["etiqueta"], "sin marcha"); continue
    i = np.flatnonzero(c); d = w[i[-1], 1:3] - w[i[0], 1:3]; r = np.degrees(np.arctan2(d[1], d[0])); V = c & (w[:, 5] > .3)
    e = wrap(w[V, 3] - r); h = wrap(w[V, 4] - r); print(f"{p['etiqueta']:10s} camina {np.hypot(*d):.2f} m rumbo {r:6.1f}° | pista-camino med {np.median(e):+5.1f}° ({np.min(e):+.0f}..{np.max(e):+.0f}) | cabeza-camino med {np.median(h):+5.1f}° (p10 {np.percentile(h,10):+.0f} p90 {np.percentile(h,90):+.0f}) | corrimiento por pista {100*np.hypot(*d)*np.sin(np.radians(np.median(e))):+.0f} cm | {[ (x[1],round(x[0]-t0)) for x in ev if p['mono_ns']*1e-9<x[0]<q['mono_ns']*1e-9 and x[1].startswith('TRACK_')]}")

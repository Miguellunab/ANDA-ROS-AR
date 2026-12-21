"""Altura efectiva por persona con reproducción real. Se toma de la PRIMERA sesión de cada persona y se aplica a las demás."""
import numpy as np
from banco import OUT, Session, sessions, replay
from e4_suelo import ref
from e11_candidata import cfg, MEJORAS_POR_DEFECTO as M
C = cfg(M, .33); S = [s for s in sessions() if not s.stairs] + [Session(OUT / "fisicas/sesiones/2026-12-15_09-08-58_P02_anclaje")]; S[-1].flat_end = S[-1].poses[-1]["mono_ns"] * 1e-9 - 4; H1 = {}
def sl(s, g, h):
    r = replay(s, C, height=h); z = np.array([np.nan if x.current_height_above_floor_m is None or x.state_code == "TRACKING_LOST" else x.current_height_above_floor_m for x in r["st"]]); e = 100 * (1 - np.interp(g[:, 0], r["t"], z) / g[:, 3]); e = e[np.isfinite(e)]
    return e, 100 * np.mean([not x.quads_gl for x in r["st"]]), sum(e[1] == "TRACKER_DEGRADED" for e in r["ev"])
for s in S:
    g = ref(s)
    if g is None or len(g) < 12: continue
    if s.who not in H1: p = np.radians(g[:, 1]); H1[s.who] = round(float(np.median(g[:, 3] + .08 * np.sin(p) + .19 * (1 - np.cos(p)))), 2); print(s.who, "configurada", s.H, "-> efectiva", H1[s.who], "(de", s.name[11:19] + ")"); continue
    a, b = sl(s, g, s.H), sl(s, g, H1[s.who]); print(f"  {s.name[5:42]:38s} {np.median(a[0]):+5.1f} (p90 {np.percentile(abs(a[0]),90):4.1f}) -> {np.median(b[0]):+5.1f} (p90 {np.percentile(abs(b[0]),90):4.1f}) cm/m | sin líneas {a[1]:.1f} -> {b[1]:.1f} % | degradados {a[2]} -> {b[2]}", flush=True)

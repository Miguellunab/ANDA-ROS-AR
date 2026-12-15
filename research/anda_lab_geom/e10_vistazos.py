"""Cabeza ≠ intención: se inyectan vistazos laterales (±45°, 1,5 s, cada 6 s) en las marchas reales sin tocar la
trayectoria. Lo que la pista gire de más respecto a la misma sesión sin inyección es culpa de la cabeza."""
import sys, numpy as np
from concurrent.futures import ProcessPoolExecutor as X
from banco import sessions, replay
from e8_rumbo import run, P, wrap, judge, err
def pulse(t, per=6., dur=1.5, A=45.):
    k = int(t // per); x = t % per; r = min(max(x / .3, 0), 1) * min(max((dur - x) / .3, 0), 1); return (1 if k % 2 else -1) * A * r * r * (3 - 2 * r)
def inj(s, A, dur):
    def f(p):
        a = np.radians(pulse(p["mono_ns"] * 1e-9 - s.T0, dur=dur, A=A)) / 2; q = p["pose"]; c, z = np.cos(a), np.sin(a); w, x, y, k = q[3:7]
        return [*q[:3], c*w - z*y, c*x + z*k, c*y + z*w, c*k - z*x]     # giro sobre Y (arriba) del mundo GL
    return f
def one(a):
    s, v, A, dur = a; o = []
    for pm in (None, inj(s, A, dur)):
        R = []
        def cb(now, r, core):
            tr = core.track; m = core._last_motion; R.append((now, np.nan if tr is None else np.degrees(np.arctan2(tr.heading_xy[1], tr.heading_xy[0])), bool(m and m.is_walking), core._gaze_opacity))
        r = replay(s, v, on_step=cb, pose_map=pm); o.append((np.array(R, float), r["ev"]))
    a, b = o[0][0], o[1][0]; k = (a[:, 0] > s.arm + 1) & (a[:, 0] < s.flat_end) & (a[:, 2] > 0); d = abs(wrap(a[k, 1] - b[k, 1])); n = lambda ev: sum(e[1] in ("TRACK_REALIGNED_TO_MOVE", "TRACK_ANTICIPATED_GAZE") for e in ev)
    return s.who, d[np.isfinite(d)], n(o[0][1]), n(o[1][1])
if __name__ == "__main__":
    S = [s for s in sessions() if not s.stairs]; 
    from e11_candidata import cfg, MEJORAS_POR_DEFECTO
    V = {"d2ee535": {}, "candidata, mirada<75": dict(cfg(MEJORAS_POR_DEFECTO, .33), gaze_small_turn_deg=75.), "candidata": cfg(MEJORAS_POR_DEFECTO, .33)}
    with X(5) as ex:
        for A, dur in ((45, 1.5), (60, 3.)):
            for k, v in V.items():
                Q = list(ex.map(one, [(s, v, A, dur) for s in S])); d = np.concatenate([q[1] for q in Q])
                print(f"vistazo {A}° {dur}s  {k:25s} andando, pista desviada >20°: {100*np.mean(d>20):4.1f} %  p90 {np.percentile(d,90):.0f}°  realineaciones {sum(q[2] for q in Q)} → {sum(q[3] for q in Q)}", flush=True)

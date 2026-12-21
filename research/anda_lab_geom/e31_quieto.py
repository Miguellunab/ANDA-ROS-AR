"""Prueba `quieto` (A = validada, B = + quieto + firme): lo que de verdad pasó en cada paso, con los sucesos grabados en la placa."""
import sys, json, numpy as np
from banco import OUT, Session
from e8_rumbo import wrap
from anda_ar_v03.pose_buffer import gl_pose_to_ros, head_forward_xy_from_quat
n = sys.argv[1]; s = Session(OUT / "fisicas/sesiones" / n); k = json.load(open(OUT / f"fisicas/{n}.clave.json"))["pasos"]; t0 = k[0]["mono_ns"] * 1e-9
t = np.array([p["mono_ns"] for p in s.poses]) * 1e-9; ok = np.array([p["status"] == 0 for p in s.poses]); P = []; Y = []
for p in s.poses:
    a, q = gl_pose_to_ros(p["pose"])[:2]; h = head_forward_xy_from_quat(q); P.append(a[:2]); Y.append(np.degrees(np.arctan2(h[1], h[0])))
P, Y = np.array(P), np.array(Y); w = 18; c = np.cumsum(np.vstack([[0, 0], P]), 0); i = np.arange(len(P)); lo, hi = np.maximum(0, i - w), np.minimum(len(P), i + w + 1); Q = (c[hi] - c[lo]) / (hi - lo)[:, None]
lt = np.array([x["mono_ns"] for x in s.lines]) * 1e-9; ev = [(e["mono_ns"] * 1e-9, e["type"], (e.get("payload") or {}).get("detail", "")) for e in s.events]
def track(x):   # rumbo de la pista en ROS a partir de la primera línea dibujada (GL: x derecha, z atrás)
    q = np.array(x["quads"][0][:12]).reshape(4, 3); g = q[1] - q[0]; r = np.array([-g[2], -g[0]]); r /= np.linalg.norm(r); f = np.array([-r[1], r[0]]); return np.degrees(np.arctan2(f[1], f[0]))
T = {}
for p, q in zip(k, k[1:]):
    a, b = p["mono_ns"] * 1e-9, q["mono_ns"] * 1e-9; m = (t > a) & (t < b) & ok; L = [(x["mono_ns"] * 1e-9, track(x)) for x in s.lines if a < x["mono_ns"] * 1e-9 < b and x["quads"]]
    tot = ((lt > a) & (lt < b)).sum(); E = [(round(u - a, 1), y[5:], d[:60]) for u, y, d in ev if a < u < b and y.startswith(("CORE_TRACK_", "CORE_TRACKING_LOST"))]
    if not L or m.sum() < 5: print(f"{p['etiqueta']:12s} sin líneas o pose {E}"); continue
    d = np.linalg.norm(np.diff(Q[m], axis=0), axis=1).sum(); y = np.unwrap(np.radians(Y[m])); A = [abs(wrap(np.interp(u, t, np.unwrap(np.radians(Y))) * 180 / np.pi - h)) for u, h in L]; err = []
    for u, h in L:
        j = np.searchsorted(t, u); e = j
        while e < len(t) - 1 and t[e] - t[j] < 3 and np.linalg.norm(Q[e] - Q[j]) < .5: e += 1
        v = Q[e] - Q[j]
        if np.linalg.norm(v) >= .5: err.append(abs(wrap(np.degrees(np.arctan2(v[1], v[0])) - h)))
    v = p["etiqueta"].split()[-1]; T.setdefault(v, []).append((err, sum(1 for x in E if x[1].startswith("TRACK_A") or x[1].startswith("TRACK_R"))))
    print(f"{p['etiqueta']:12s} {a-t0:4.0f}s dura {b-a:3.0f} líneas {100*len(L)/max(1,tot):3.0f}% camina {d:.1f} m cabeza gira {np.degrees(np.ptp(y)):3.0f}° | pista-camino med {np.median(err) if err else np.nan:4.0f}° (n={len(err)}) | {E}")
for v in "AB":
    e = np.concatenate([np.array(x[0]) for x in T.get(v, [])]); print(v, f"pista-camino andando med {np.median(e):.1f}° p90 {np.percentile(e,90):.0f}° >15° {100*np.mean(e>15):.0f} % >30° {100*np.mean(e>30):.0f} % | reorientaciones {sum(x[1] for x in T[v])}")

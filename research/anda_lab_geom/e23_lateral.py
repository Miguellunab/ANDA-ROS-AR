"""Movimiento lateral de las líneas mientras se camina. (a) escalón entre filas vecinas: cada fila nace centrada en la cabeza de
ese instante; (b) desvío de la fila cercana respecto a la persona; (c) cambio del rumbo de la pista."""
import sys, json, numpy as np
from banco import OUT, Session
def tramo(s, a, b):
    R = []
    pt = np.array([p["mono_ns"] for p in s.poses]) * 1e-9
    for x in s.lines:
        t = x["mono_ns"] * 1e-9
        if not a < t < b or not x["quads"]: continue
        q = np.array(x["quads"], float); q = q[q[:, 12] > .3]
        if not len(q): continue
        c = q[:, :12].reshape(-1, 4, 3)[:, :, [0, 2]]; tg = c[:, 1] - c[:, 0]; ang = np.degrees(np.arctan2(tg[:, 1], tg[:, 0])); i = min(len(pt) - 1, np.searchsorted(pt, t)); p = np.array(s.poses[i]["pose"][:3])[[0, 2]]
        e = tg[0] / np.linalg.norm(tg[0]); m = np.abs(ang - ang[0]) < 1; u = c.mean(1)[m] @ e; d = np.abs(c.mean(1)[m] @ np.array([-e[1], e[0]]) - p @ np.array([-e[1], e[0]])); n = d < 2.2
        if n.sum() < 2: continue
        o = np.argsort(d[n]); un = u[n][o]; R.append((t, ang[0], np.ptp(un), np.abs(np.diff(un)).max(), un[0] - p @ e, np.ptp(ang)))
    return np.array(R)
if __name__ == "__main__":
    n = sys.argv[1]; s = Session(OUT / "fisicas/sesiones" / n); k = json.load(open(OUT / f"fisicas/{n}.clave.json"))["pasos"]; t0 = k[0]["mono_ns"] * 1e-9
    for a, b in zip(k, k[1:]):
        r = tramo(s, a["mono_ns"] * 1e-9, b["mono_ns"] * 1e-9)
        if len(r) < 4: continue
        j = [e["type"] for e in s.events if a["mono_ns"] < e["mono_ns"] < b["mono_ns"] and e["type"].startswith(("TRACK_", "GRID"))]
        print(f"{a['etiqueta']:16s} {a['mono_ns']*1e-9-t0:5.0f} s n={len(r):3d} | filas <2,2 m: abanico med {100*np.median(r[:,2]):4.1f} máx {100*r[:,2].max():4.1f} cm, escalón máx {100*r[:,3].max():4.1f} | fila cercana vs cabeza {100*r[:,4].min():+5.0f}..{100*r[:,4].max():+5.0f} cm | rumbo {np.ptp(r[:,1]):4.1f}° | {j}")

"""Cuerpo quieto y giro/ladeo de cabeza: cuánto y por qué se reorienta la pista. Serie de guiñada de cabeza, ladeo e inclinación."""
import sys, json, numpy as np
from banco import OUT, Session, replay
from e8_rumbo import wrap
from e11_candidata import cfg
from anda_ar_v03.pose_buffer import ros_quat_to_ypr_deg as ypr
n = sys.argv[1]; s = Session(OUT / "fisicas/sesiones" / n); k = json.load(open(OUT / f"fisicas/{n}.clave.json"))["pasos"]; t0 = k[0]["mono_ns"] * 1e-9; R = []
def cb(now, r, c):
    L = c.pose_buffer.latest
    if L is None or c.track is None: return
    y = ypr(L.quat_ros_xyzw); h = c.heading_tracker.head_fwd_xy; a = c.track.heading_xy; R.append((now - t0, np.degrees(np.arctan2(h[1], h[0])), np.degrees(np.arctan2(a[1], a[0])), y[1], y[2], y[0]))
r = replay(s, cfg(("postura", "rejilla", "rumbo", "mirada"), .33), on_step=cb); a = np.array(R)
for q in np.arange(30, 112, 1.0):
    w = a[(a[:, 0] >= q) & (a[:, 0] < q + 1)]
    if len(w): print(f"{q:5.0f} cabeza {w[-1,1]:6.0f} (dif pista {wrap(w[-1,1]-w[-1,2]):+4.0f}) pista {w[-1,2]:6.0f} inclinación {w[-1,3]:3.0f} ladeo {w[-1,4]:+5.0f} | {[e['etiqueta'] for e in k if q <= e['mono_ns']*1e-9-t0 < q+1]} {[(x[1][6:], x[2][:70]) for x in r['ev'] if x[1].startswith('TRACK_') and q <= x[0]-t0 < q+1]}")

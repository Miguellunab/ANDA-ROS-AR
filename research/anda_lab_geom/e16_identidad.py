"""Huella de todo lo que sale del núcleo, para comparar dos versiones del código (ANDA_CODIGO=otro worktree)."""
import hashlib
from banco import sessions, replay, W
h = hashlib.sha256(); n = 0
for s in sessions():
    r = replay(s); n += len(r["st"])
    for x in r["st"]: h.update(repr((x.state_code, x.z_floor_m, x.quads_gl, x.gaze_opacity)).encode())
    h.update(repr(r["ev"]).encode())
print(W.name, n, "pasos", h.hexdigest()[:16])

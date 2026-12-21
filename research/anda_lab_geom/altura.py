"""Altura de ojos efectiva (la que hay que pasar a `--ojos`) a partir de una sesión caminada: altura.py SESION [...]"""
import sys, numpy as np, e3_temporal
from banco import D, OUT, Session
from e4_suelo import ref
F = OUT / "fisicas/sesiones"
for n in sys.argv[1:]:
    d = (F if (F / n).exists() else D) / n; e3_temporal.D = d.parent; l = OUT / "sensores" / f"{n}.bin"
    if not l.exists(): l.symlink_to(d / "sensores_1.bin")
    e3_temporal.run(n); s = Session(d); g = ref(s)
    if g is None or len(g) < 20: print(n, "pocas medidas: hay que caminar mirando al piso al menos un minuto"); continue
    p = np.radians(g[:, 1]); h = g[:, 3] + .08 * np.sin(p) + .19 * (1 - np.cos(p)); print(f"{n}: configurada {s.H:.2f} m, efectiva {np.median(h):.2f} m (n={len(g)}, dispersión {100*np.percentile(abs(h-np.median(h)),68):.0f} cm)")

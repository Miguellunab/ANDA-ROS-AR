"""Giros en dos pasos: 1er salto >=25° y otro del mismo lado >=20° antes de 2,5 s; tiempo en diagonal."""
import sys; from banco import *; from e33_giros import run, cfg, wrap
s = Session(sys.argv[1])
for l in (0., .35, .5, .65):
    a, ev = run(s, cfg(("giro",), turn_lead_s=l)); t = a[:, 0]; d = wrap(np.diff(a[:, 3])); k = np.flatnonzero(np.abs(d) > 8)
    par = [(round(t[i + 1] - s.T0, 1), round(d[i]), round(t[j] - t[i], 2), round(d[j])) for i, j in zip(k, k[1:]) if abs(d[i]) >= 25 and t[j] - t[i] < 2.5]
    dos = [p for p in par if p[1] * p[3] > 0 and abs(p[3]) >= 20]
    print(l, "dos pasos:", len(dos), "diagonal %.1f s" % sum(p[2] for p in dos), dos, "| corrige atrás:", [p for p in par if p[1] * p[3] < 0 and abs(p[3]) >= 15])

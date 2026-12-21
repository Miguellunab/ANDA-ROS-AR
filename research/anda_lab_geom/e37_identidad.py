"""Huella de todas las líneas dibujadas con la configuración estable; ANDA_CODIGO elige el código."""
import sys, hashlib, json
from banco import *
from anda_ar_v03.lab_run import MEJORAS, MEJORAS_POR_DEFECTO, LINE_SPACING_M
R = Path("/Volumes/HumanDev/ANDA"); h = hashlib.sha256(); n = 0
for d in [D / "2026-12-14_15-47-40_P03_marcha-sala-principal-60s", D / "2026-12-14_10-55-30_Miguel_04-Marcha-3m", *(R / "pruebas-oficina").glob("P*/version-*/2026-12-16_1[45]*")]:
    r = replay(Session(d), dict({c: v[1] for m in MEJORAS_POR_DEFECTO for c, v in MEJORAS[m].items()}, step_spacing_m=LINE_SPACING_M))
    for q in r["st"]: h.update(json.dumps([q.state_code, q.track_heading_deg, q.quads_gl]).encode()); n += 1
print(W.name, n, "pasos", h.hexdigest()[:20], f"{r['ms']:.2f} ms/paso")

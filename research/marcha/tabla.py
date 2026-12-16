"""Resumen anda-go de todas las tomas grabadas."""
from pathlib import Path
from validar import *
for n, (d, s) in tomas().items():
    r = G.resumir(Path(d)); v = lambda k: "-" if r[k] is None else f"{r[k]:g}"
    if r["pasos"] >= 5: print(f"{n[5:52]:47s} {v('andando_s'):>5}s pasos {v('pasos'):>3} dist {v('distancia_m'):>5} cad {v('cadencia_ppm'):>4} largo {v('paso_medio_m'):>5} vel {v('velocidad_ms'):>5} pausas {v('pausas')} bpm {v('metronomo_bpm')} {r['calidad']}")

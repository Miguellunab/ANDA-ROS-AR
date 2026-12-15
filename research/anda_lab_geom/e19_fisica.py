"""Sesión física con versiones alternadas (guia.py): lo que de verdad se dibujó en cada tramo, medido contra el piso real.
También reproduce la sesión entera con cada versión: mismas cabezas y pasos, así que la comparación es pareada."""
import sys, json, numpy as np, banco, e3_temporal
from banco import OUT, Session, replay
from e4_suelo import ref, slip
from e6_rejilla import run as first_row
from e8_rumbo import run as hrun, judge
from e11_candidata import cfg, MEJORAS_POR_DEFECTO as M, MEJORAS
OFF = {k: v[0] for n in MEJORAS for k, v in MEJORAS[n].items()}   # la sesión arranca con las mejoras puestas: hay que apagarlas
FIN = {"2026-12-15_09-08-58_P02_anclaje": 14.5}   # s desde la última marca hasta «Terminamos»: después se quita las gafas
F = OUT / "fisicas/sesiones"; e3_temporal.D = F
def main(n):
    s = Session(F / n); e3_temporal.run(n); g = ref(s); k = json.load(open(OUT / f"fisicas/{n}.clave.json"))["pasos"]
    sp = [(p["mono_ns"] * 1e-9, p["etiqueta"].split()[1]) for p in k if p["etiqueta"].startswith("version")]; fin = next((p["mono_ns"] for p in k if p["etiqueta"] == "fin"), (k[-1]["mono_ns"] + FIN.get(n, 13.5) * 1e9)) * 1e-9; sp.append((fin, None)); s.flat_end = fin
    t = np.array([x["mono_ns"] for x in s.lines]) * 1e-9; h = np.array([x.get("h_above_floor_m") or np.nan for x in s.lines], float); vis = np.array([bool(x["quads"]) for x in s.lines])
    hv = np.interp(g[:, 0], t[np.isfinite(h)], h[np.isfinite(h)]); real = 100 * (1 - hv / g[:, 3]); T = {"A": OFF, "B": cfg(M, .36)}
    sl = {v: slip(s, o | {"step_spacing_m": .36}, g)[0] for v, o in T.items()}
    print(n, f"medidas del piso {len(g)}, h* mediana {np.median(g[:,3]):.3f} m"); R = {"A": [], "B": []}
    for i in range(len(sp) - 1):
        a, b, v = sp[i][0] + 1, sp[i + 1][0], sp[i][1]; m = (g[:, 0] > a) & (g[:, 0] < b) & np.isfinite(real); w = (t > a) & (t < b); R[v].append(real[m])
        ev = [e for e in s.events if a < e["mono_ns"] * 1e-9 < b]; c = lambda x: sum(e["type"].startswith(x) for e in ev)
        q = lambda x: f"{np.nanmedian(x[m]):+5.1f}" if m.sum() else "  -- "
        print(f" ronda {i+1} {v}: {b-a:3.0f} s  n={m.sum():3d} inclinación {np.median(g[m,1]) if m.any() else 0:3.0f}° | patinaje visto {q(real)} cm/m | reproducida A {q(sl['A'])} B {q(sl['B'])} | con líneas {100*vis[w].mean():3.0f} % | TRACK {c('TRACK_')} REFASE {c('GRID_')} perdidas {c('CORE_TRACKING_LOST')}")
    for v in R: x = np.concatenate(R[v]); print(f" {v}: visto mediana {np.median(x):+.1f}, |p90| {np.percentile(abs(x),90):.1f} cm/m (n={len(x)})")
    for v, o in T.items():
        o = o | {"step_spacing_m": .36}; a, ev, bad = first_row(s, o); y = a[a[:, 3] < .15]; hd, e = hrun(s, o); J = [x[4] for x in judge(hd, e, s)]
        x = sl[v][np.isfinite(sl[v])]; print(f" sesión completa {v}: patinaje {np.median(x):+.1f} |p90| {np.percentile(abs(x),90):.1f} | hueco parado {100*np.nanmedian(y[:,1]) if len(y) else np.nan:.1f} cm (n={len(y)}) andando {100*np.nanmedian(a[:,1]) if len(a) else np.nan:.1f} (n={len(a)}) | giros", {r: J.count(r) for r in sorted(set(J))}, f"| refases {ev} visibles {bad}")
for n in sys.argv[1:]: main(n)

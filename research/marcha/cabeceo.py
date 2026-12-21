"""Filtro de cabeceo: no cuenta un paso mientras la cabeza se inclina deprisa. Sobre la compensación del cuello (10/15 cm)."""
from cuello import *
def pasos(x, anc, um, lf=.1, lu=.15):
    t, p, e, ok, M = x; r = G.analizar(t, p+lf*M[:, :, 1]-lu*M[:, :, 2], e, ok, anc); el = np.degrees(np.arcsin(np.clip(M[:, 2, 1], -1, 1)))
    u = np.array([s["t"] for s in r["pasos"]]); vel = []
    for s in u:   # cambio máximo de inclinación en ±0,35 s alrededor del pico de la señal
        m = (t > s+.15-.35) & (t < s+.15+.35); vel.append(np.ptp(el[m]) if m.any() else 0)
    vel = np.array(vel); return u[vel < um] if len(u) else u, r, vel
if __name__ == "__main__":
    ref = {n: (carga(tomas()[n][0]), json.load(open(OUT+f"pies/{n}.json"))) for n in sorted(tomas()) if "escalera" not in n and os.path.exists(OUT+f"pies/{n}.json")}
    ref = {n: v for n, v in ref.items() if len(pares(v[1])) >= 6}
    go = [(carga(s), G.leer_lineas(Path(s)/"lines.jsonl")[0]) for s in sorted(glob.glob(A+"pruebas-oficina/P01/resumenes-go/revisar/2*"), reverse=True)]
    al = np.concatenate([pasos(x, None, 1e9)[2] for x, R in ref.values()]); print("inclinación en 0,7 s durante pasos de referencia: p50 %.0f p95 %.0f p99 %.0f max %.0f" % tuple(np.percentile(al, [50, 95, 99, 100])))
    for um in (1e9, 30, 25, 20, 15, 12):
        z = [0, 0, 0]
        for x, R in ref.values():
            d = pasos(x, None, um)[0]
            for a, b in pares(R): h = .5*(b["t"]-a["t"]); z[min(2, int(((d > b["t"]-h) & (d <= b["t"]+h)).sum()))] += 1
        print("umbral", um, "perdidos/bien/dobles", z, "anda-go", [len(pasos(x, an, um)[0]) for x, an in go])
    for x, an in go: d, r, v = pasos(x, an, 1e9); print("dudosos", [(round(a-r["inicio"], 1), round(b)) for a, b in zip(d, v) if b > 12])
    for n in sorted(tomas()):
        if n in ref or motor(tomas()[n][0]) is None: continue
        if any(k in n for k in ("Estabilidad", "Rotacion", "_cabeza", "_quieto")):
            x = carga(tomas()[n][0]); d, r, v = pasos(x, None, 20); p = x[1]; print(n[5:55], "gafas", len(pasos(x, None, 1e9, 0, 0)[0]), "cuello", len(v), "cuello+cabeceo", len(d), "distancia", round(r["distancia_m"], 1), "extensión", np.ptp(p[x[3]][:, :2], axis=0).round(1))

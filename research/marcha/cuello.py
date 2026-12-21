"""¿Mejora contar con el cuello en vez de con las gafas? Compara variantes con la referencia de cámaras, las sesiones de
anda-go y las tomas sin caminar. cuello = gafas - R·(palanca); eje 1 del motor = atrás, eje 2 = arriba."""
from pathlib import Path
import validar as V; from validar import *
def carga(d):
    t, p, e, ok = G.leer_motor(Path(d)/"motor.jsonl", cuello=False); tq, _, q = motor(str(d)); M = qmat(q); i = np.clip(np.searchsorted(tq, t), 0, len(tq)-1); return t, p, e, ok, M[i]
def ritmo(ps, k):
    """Quita el paso más débil cuando, sin él, el hueco queda por debajo de k veces el ritmo local."""
    ps = list(ps)
    while len(ps) >= 6:
        c = []
        for i in range(1, len(ps)-1):
            T = np.median(np.diff(ps[max(0, i-5):i+6])); h = (ps[i+1]-ps[i-1])/T
            if h < k: c.append((h, i))
        if not c: break
        ps.pop(min(c)[1])
    return ps
def evalua(D, lf, lu, k=0):
    def corre(x, anc=None):
        t, p, e, ok, M = x; r = G.analizar(t, p + lf*M[:, :, 1] - lu*M[:, :, 2], e, ok, anc); u = [s["t"] for s in r["pasos"]]; return np.array(ritmo(u, k) if k else u), r
    z = {0: 0, 1: 0, 2: 0}; corto = []; giro = []
    for n, (x, R) in D["ref"].items():
        d, _ = corre(x)
        for a, b in pares(R):
            h = .5*(b["t"]-a["t"]); c = min(2, int(((d > b["t"]-h) & (d <= b["t"]+h)).sum())); z[c] += 1
            u = ang(a["rumbo"], b["rumbo"]); L = (b["x"]-a["x"])*np.cos(u)+(b["y"]-a["y"])*np.sin(u)
            if L < .25: corto.append(c == 1)
            if dang(a["rumbo"], b["rumbo"]) > 20: giro.append(c == 1)
    N = sum(z.values()); go = [corre(x, an) for x, an in D["go"]]; q = [len(corre(x)[0]) for x in D["quieto"]]
    print(f"atrás {100*lf:2.0f} arriba {100*lu:2.0f} ritmo {k}: bien {100*z[1]/N:.1f} perdidos {z[0]} dobles {z[2]} de {N} | cortos {100*np.mean(corto):.0f}% (n={len(corto)}) girando {100*np.mean(giro):.0f}% (n={len(giro)}) | anda-go {[len(g[0]) for g in go]} dist {[round(g[1]['distancia_m'],1) for g in go]} | sin caminar {sum(q)} en {len(q)} tomas"); return go
if __name__ == "__main__":
    D = dict(ref={}, go=[], quieto=[])
    for n in sorted(tomas()):
        f = OUT+f"pies/{n}.json"
        if "escalera" not in n and os.path.exists(f) and len(pares(json.load(open(f)))) >= 6: D["ref"][n] = (carga(tomas()[n][0]), json.load(open(f)))
        elif any(k in n for k in ("Estabilidad", "Rotacion", "_cabeza", "_quieto")) and motor(tomas()[n][0]) is not None: D["quieto"].append(carga(tomas()[n][0]))
    for s in sorted(glob.glob(A+"pruebas-oficina/P01/resumenes-go/revisar/2*"), reverse=True): D["go"].append((carga(s), G.leer_lineas(Path(s)/"lines.jsonl")[0]))
    for a in ((0, 0), (.06, .09), (.08, .12), (.1, .15), (.12, .18), (.15, .15)): go = evalua(D, *a)
    for k in (1.15, 1.25, 1.35, 1.45, 1.55): evalua(D, 0, 0, k); go = evalua(D, .1, .15, k)
    for d, r in go: print([round(x-r["inicio"], 1) for x in d])
    r = [corr for corr in [evalua(D, .1, .15)]][0]
    for d, x in r: print([round(u-x["inicio"], 1) for u in d])

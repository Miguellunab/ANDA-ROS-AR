"""Pasos de más con zancada lenta (P04, 16-dic 14:53): ¿se separan por la altura del pico? Apoyos de P04 leídos a ojo en las cámaras."""
from validar import *; from pathlib import Path
REAL = [13.1, 15.0, 16.3, 17.4, 18.5, 19.7, 21.3, 22.3, 23.5, 24.5, 25.8, 27.0, 28.1, 29.4, 31.1, 33.4, 34.35, 35.4, 36.5, 38.1, 39.4, 40.9, 42.05, 44.0, 47.5, 49.0, 50.1, 51.4, 52.6, 55.4, 57.5, 58.9]   # s desde el anclaje
def pasos(d, abs_, rel, anc=None):
    r = G.analizar(*G.leer_motor(Path(d)/"motor.jsonl"), anc); o = []
    for tr in r["tramos"]:
        v = [x["t"] for x in r["pasos"] if tr.t[0]-1 <= x["t"] <= tr.t[-1]]
        o += [(x, float(np.interp(x+G.DESFASE_APOYO_S, tr.t, tr.senal))) for x in v]
    t = np.array([a for a, _ in o]); h = np.array([b for _, b in o]); k = np.ones(len(t), bool)
    for i in range(len(t)): k[i] = h[i] >= max(abs_, rel*np.median(h[max(0, i-5):i+6]))
    return t[k]
def emparejar(d, R, tol=.55):
    usados = set(); b = 0
    for x in R:
        c = [i for i in range(len(d)) if i not in usados and abs(d[i]-x) < tol]
        if c: usados.add(min(c, key=lambda i: abs(d[i]-x))); b += 1
    return b, len(R)-b, len(d)-len(usados)
if __name__ == "__main__":
    src = open(G.__file__).read().replace("self.t, self.v = g, v", "self.t, self.v, self.senal = g, v, senal"); assert "self.senal" in src
    exec(compile(src, G.__file__, "exec"), G.__dict__)
    T = tomas(); p4 = [T[n][0] for n in T if "14-53-43" in n][0]; a4 = G.leer_lineas(Path(p4)/"lines.jsonl")[0]
    REF = {n: json.load(open(OUT+f"pies/{n}.json")) for n in sorted(T) if "escalera" not in n and "14-53-43" not in n and os.path.exists(OUT+f"pies/{n}.json")}; REF = {n: R for n, R in REF.items() if len(pares(R)) >= 6}
    GO = sorted(glob.glob(A+"pruebas-oficina/P02/resumenes-go/revisar/2*"))+[T[n][0] for n in T if "14-41-58" in n]
    for ab, re_ in ((0, 0), (.2, 0), (.3, 0), (.4, 0), (.5, 0), (.6, 0), (0, .3), (0, .4), (0, .5), (0, .6)):
        z = [0]*3; co = []
        for n, R in REF.items():
            d = pasos(T[n][0], ab, re_)
            for a, b in pares(R):
                h = .5*(b["t"]-a["t"]); c = min(2, int(((d > b["t"]-h) & (d <= b["t"]+h)).sum())); z[c] += 1; u = ang(a["rumbo"], b["rumbo"])
                if (b["x"]-a["x"])*np.cos(u)+(b["y"]-a["y"])*np.sin(u) < .25: co.append(c == 1)
        d4 = pasos(p4, ab, re_, a4)-a4; m = d4 < 60; print(f"mín {ab:.1f} rel {re_:.1f}: ref perdidos/bien/dobles {z} cortos {100*np.mean(co):.0f}% (n={len(co)}) | P04 bien/perdidos/de más {emparejar(d4[m], REAL)} total {m.sum()} de {len(REAL)} | P02 {[len(pasos(s, ab, re_, G.leer_lineas(Path(s)/'lines.jsonl')[0])) for s in GO]}")

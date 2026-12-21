"""¿Se puede quitar el falso paso de antes de arrancar (el peso cambia de pie) subiendo la velocidad mínima?"""
from validar import *; from pathlib import Path
src = open(G.__file__).read(); REF = {n: json.load(open(OUT+f"pies/{n}.json")) for n in sorted(tomas()) if "escalera" not in n and "14-41-58" not in n and os.path.exists(OUT+f"pies/{n}.json")}; REF = {n: R for n, R in REF.items() if len(pares(R)) >= 6}
GO = sorted(glob.glob(A+"pruebas-oficina/P02/resumenes-go/revisar/2*"))+[tomas()[n][0] for n in tomas() if "14-41-58" in n]
for vm in (.12, .14, .15, .16, .18, .20):
    ns = {"__name__": "g", "__file__": G.__file__}; mod = type(sys)("g"); sys.modules["g"] = mod; exec(compile(src.replace("v[i] > 0.12", f"v[i] > {vm}"), "g", "exec"), mod.__dict__); z = [0]*3; co = []
    for n, R in REF.items():
        d = np.array([x["t"] for x in mod.analizar(*mod.leer_motor(Path(tomas()[n][0])/"motor.jsonl"))["pasos"]])
        for a, b in pares(R): h = .5*(b["t"]-a["t"]); k = min(2, int(((d > b["t"]-h) & (d <= b["t"]+h)).sum())); z[k] += 1; co += [k == 1] if np.hypot(b["x"]-a["x"], b["y"]-a["y"]) < .3 else []
    print(f"v mínima {vm:.2f}: perdidos/bien/dobles {z} cortos {100*np.mean(co):.0f}% (n={len(co)}) | sesiones", [mod.resumir(Path(s))["pasos"] for s in GO])

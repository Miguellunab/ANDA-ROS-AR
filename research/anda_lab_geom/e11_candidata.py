"""Candidata completa frente a d2ee535 en las mismas sesiones, por persona: patinaje, primera fila, realineaciones, negro y coste."""
import sys, json, collections, numpy as np
from concurrent.futures import ProcessPoolExecutor as X
from banco import sessions, replay
from e4_suelo import ref, slip
from e6_rejilla import run as first_row
from e8_rumbo import run as hrun, judge, err
from anda_ar_v03.lab_run import MEJORAS, MEJORAS_POR_DEFECTO, LINE_SPACING_M
def cfg(names, sp): return dict({k: v[1] for n in names for k, v in MEJORAS[n].items()}, step_spacing_m=sp)
V = {"d2ee535": {}, "candidata": cfg(MEJORAS_POR_DEFECTO, LINE_SPACING_M)}
if "--ablacion" in sys.argv:
    V["candidata a 42 cm"] = cfg(MEJORAS_POR_DEFECTO, .42)
    for n in MEJORAS_POR_DEFECTO: V[f"sin {n}"] = cfg([m for m in MEJORAS_POR_DEFECTO if m != n], LINE_SPACING_M)
    V["con escala"] = cfg([*MEJORAS_POR_DEFECTO, "escala"], LINE_SPACING_M)
def one(x):
    s, v = x; g = ref(s) if not s.stairs else None; o = dict(who=s.who, stairs=s.stairs)
    if g is not None: e = slip(s, v, g)[0]; o["slip"] = e[np.isfinite(e)]
    a, n, bad = first_row(s, v); o["first"] = a; o["rep"] = (n, bad)
    h, ev = hrun(s, v); o["J"] = judge(h, ev, s) if not s.stairs else []; o["err"] = err(h, s) if not s.stairs else np.zeros(0)
    r = replay(s, v); t = r["t"]; k = (t > s.arm + 1) & (t < s.flat_end); st = [q for q, w in zip(r["st"], k) if w]
    o["black"] = (sum(not q.quads_gl for q in st), len(st)); o["lost"] = sum(q.state_code == "TRACKING_LOST" for q in st); o["ms"] = r["ms"]; o["deg"] = collections.Counter(e[1] for e in r["ev"])["TRACKER_DEGRADED"]
    return o
if __name__ == "__main__":
    S = sessions(); out = {}
    with X(5) as ex:
        for k, v in V.items():
            R = list(ex.map(one, [(s, v) for s in S])); line = {}
            for w in ("Miguel", "P02", "P03", "P04", "todos"):
                q = [r for r in R if w in (r["who"], "todos")]; f = [r for r in q if not r["stairs"]]
                sl = np.concatenate([r["slip"] for r in f if "slip" in r]); a = np.vstack([r["first"] for r in f]); st = a[a[:, 3] < .15]; J = [x for r in f for x in r["J"]]; c = collections.Counter(x[4] for x in J); e = np.concatenate([r["err"] for r in f])
                line[w] = dict(patinaje=round(float(np.median(sl)), 1), patinaje_p90=round(float(np.percentile(abs(sl), 90)), 1), hueco_cm=round(100 * float(np.nanmedian(st[:, 1])), 1), hueco_p90=round(100 * float(np.nanpercentile(st[:, 1], 90)), 1), primera_m=round(float(np.nanmedian(st[:, 2])), 2), aciertos=c["acierto"], malas=c["falsa"] + c["vuelve"], realineaciones=len(J), rumbo_med=round(float(np.median(e)), 1), negro=round(100 * sum(r["black"][0] for r in q) / sum(r["black"][1] for r in q), 2), perdido=sum(r["lost"] for r in q), degradados=sum(r["deg"] for r in q), ms=round(float(np.median([r["ms"] for r in q])), 2), refases_vistos=int(sum(r["rep"][1] for r in q)))
            out[k] = line; print(k); [print("  ", w, json.dumps(d, ensure_ascii=False)) for w, d in line.items()]; sys.stdout.flush()
    json.dump(out, open("/Volumes/HumanDev/ANDA/Results/anda-lab-geometria-20261215/datos/candidata.json", "w"), indent=1, ensure_ascii=False)

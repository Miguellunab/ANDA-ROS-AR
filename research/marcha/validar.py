"""Valida gait_session (lo que usa anda-go) contra los apoyos vistos por las cámaras. Uso: python validar.py"""
import sys; from comun import *
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../src/anda_ar_v03/anda_ar_v03"))
import gait_session as G
ang = lambda a, b: np.angle(np.exp(1j*a) + np.exp(1j*b)); dang = lambda a, b: abs(np.degrees(np.angle(np.exp(1j*(b-a)))))
quien = lambda n: "P01" if ("Miguel" in n or "P01" in n) else n.split("_")[2]
pares = lambda R: [(a, b) for a, b in zip(R, R[1:]) if a["lado"] != b["lado"] and .45 < b["t"]-a["t"] < 1.7]
def toma(n):
    t, p, e, ok = G.leer_motor(__import__("pathlib").Path(tomas()[n][0])/"motor.jsonl"); return G.analizar(t, p, e, ok)
def filas():
    F = []; C = []
    for n in sorted(tomas()):
        f = OUT + f"pies/{n}.json"
        if "escalera" in n or not os.path.exists(f): continue
        R = json.load(open(f))
        if len(pares(R)) < 6: continue
        r = toma(n); d = np.array([x["t"] for x in r["pasos"]])
        for a, b in pares(R):
            h = .5*(b["t"]-a["t"]); k = int(((d > b["t"]-h) & (d <= b["t"]+h)).sum())
            u = ang(a["rumbo"], b["rumbo"]); L = (b["x"]-a["x"])*np.cos(u) + (b["y"]-a["y"])*np.sin(u); C.append((quien(n), n, k, L, dang(a["rumbo"], b["rumbo"]), max(a["disp"], b["disp"])))
            i, j = np.argmin(abs(d-a["t"])), np.argmin(abs(d-b["t"]))
            if j == i+1 and max(abs(d[i]-a["t"]), abs(d[j]-b["t"])) < .4 and r["pasos"][j]["largo"] and dang(a["rumbo"], b["rumbo"]) < 20 and max(a["disp"], b["disp"]) < .03:
                F.append((quien(n), n, L, r["pasos"][j]["largo"], b["t"]-a["t"], d[j]-d[i], d[i]-a["t"], a["t"]))
    return C, F
if __name__ == "__main__":
    C, F = filas(); q = np.array([c[0] for c in C]); k = np.array([c[2] for c in C]); LC = np.array([c[3] for c in C]); fq = np.array([f[0] for f in F]); X = np.array([f[2:] for f in F], float)
    print("longitudes imposibles:", int(((X[:, 0] < .02) | (X[:, 0] > 1.2)).sum()), "de", len(X))
    for w in ("P01", "P02", "P03", "P04", "P02-P04", "todos"):
        m = (q == w) | (w == "todos") | ((w == "P02-P04") & (q != "P01")); f = (fq == w) | (w == "todos") | ((w == "P02-P04") & (fq != "P01")); x = X[f]; er = x[:, 1]-x[:, 0]
        print(f"{w:8s} pasos ref {m.sum():3d}: detectado una vez {100*np.mean(k[m]==1):.0f}% perdidos {100*np.mean(k[m]==0):.1f}% dobles {100*np.mean(k[m]>1):.1f}% | longitud n={f.sum()} cámara {x[:,0].mean():.3f} anda-go {x[:,1].mean():.3f} sesgo {100*er.mean():+.1f} error por paso {100*er.std():.1f} cm r {np.corrcoef(x[:,0],x[:,1])[0,1]:.2f} | intervalo error {1e3*(x[:,3]-x[:,2]).std():.0f} ms r {np.corrcoef(x[:,3],x[:,2])[0,1]:.2f} | instante {1e3*x[:,4].mean():+.0f}±{1e3*x[:,4].std():.0f} ms")
    for a, b in ((0, .25), (.25, .35), (.35, .45), (.45, .9)): m = (LC >= a) & (LC < b); print(f"  paso real {a:.2f}-{b:.2f} m: n={m.sum()} detectado {100*np.mean(k[m]==1):.0f}%")
    L, M = X[:, 0], X[:, 1]; a, b = np.percentile(L, [25, 75]); print(f"corto (<{a:.2f} m) frente a largo (>{b:.2f} m): {100*np.mean(np.r_[M[L<a] < np.median(M), M[L>b] >= np.median(M)]):.0f}% bien separados")
    S = {}
    for f in F: S.setdefault(f[1], []).append(f[2:])
    print("por toma (n, media cám/go cm, CV longitud cám/go, CV intervalo cám/go):"); T = []
    for n, v in S.items():
        v = np.array(v); cv = lambda z: 100*z.std(ddof=1)/z.mean()
        if len(v) >= 12: T.append((v[:, 0].mean(), v[:, 1].mean(), cv(v[:, 0]), cv(v[:, 1]), cv(v[:, 2]), cv(v[:, 3]))); print(f"  {n[5:45]:40s} {len(v):2d}  {100*T[-1][0]:.0f}/{100*T[-1][1]:.0f}  {T[-1][2]:.0f}/{T[-1][3]:.0f}  {T[-1][4]:.0f}/{T[-1][5]:.0f}")
    T = np.array(T); print("entre tomas: r media %.2f (error %.1f cm) | r CV longitud %.2f | r CV intervalo %.2f | n=%d" % (np.corrcoef(T[:,0],T[:,1])[0,1], 100*(T[:,1]-T[:,0]).std(), np.corrcoef(T[:,2],T[:,3])[0,1], np.corrcoef(T[:,4],T[:,5])[0,1], len(T)))

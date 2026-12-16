"""Filtro lineal aprendido (ridge) que marca el instante y el lado del apoyo. Validación dejando fuera sesión o persona."""
from combinado import *
P = dict(prom=.4, dmin=.35, w=.3, hi=3.)   # los de gait_session
def canales(n, s, con_imu):
    t = s["t"]; g = np.gradient; S = np.stack([banda(s["P"][:, i], 0, .25) for i in (0, 1)], 1); D = g(S, 1/FS, axis=0); D /= np.maximum(np.hypot(*D.T), .02)[:, None]
    ch = [banda(s["vade"], .5, 6)/.08, banda(s["P"][:, 2], .5, 6)/.008]; la = [banda(s["lat"], .25, 6)/.02, g(banda(s["lat"], .25, 6), 1/FS)/.08]
    if con_imu:
        I = imu(tomas()[n][1]); R = qmat(s["q"]/np.linalg.norm(s["q"], axis=1)[:, None]); w = np.ones(17)/17
        J = np.stack([np.interp(t, I[:, 0], np.convolve(I[:, k], w, "same")) for k in range(2, 8)], 1)
        a = np.einsum("nij,nj->ni", R, J[:, 3:]); W = np.einsum("nij,nj->ni", R, J[:, :3]); f = (a[:, :2]*D).sum(1); l = a[:, 1]*D[:, 0] - a[:, 0]*D[:, 1]
        ch += [banda(a[:, 2], .5, 12), banda(f, .5, 12), banda(W[:, 1]*D[:, 0]-W[:, 0]*D[:, 1], .5, 12)/.2]; la += [banda(l, .25, 12), banda(W[:, 2], .25, 12)/.2, banda((W[:, :2]*D).sum(1), .25, 12)/.2]
    return np.stack(ch, 1), np.stack(la, 1)
LAG = np.arange(-42, 43, 3)
def lags(x): 
    n = len(x); i = np.clip(np.arange(n)[:, None] + LAG, 0, n-1); return x[i].reshape(n, -1)
def prep(C, con_imu):
    r = []
    for n, s, R in C:
        c, l = canales(n, s, con_imu); t = s["t"]; y = np.zeros(len(t)); yl = np.zeros(len(t)); m = np.zeros(len(t), bool)
        for a, b in pares(R): m |= (t > a["t"]-.25) & (t < b["t"]+.25)
        for a in R: k = np.exp(-.5*((t-a["t"])/.07)**2); y += k; yl += k*(1 if a["lado"] == "I" else -1)
        r.append((n, s, R, np.clip(lags(c), -6, 6), np.clip(lags(l), -6, 6), y, yl, m))
    return r
def ajustar(D, lam=300.):
    def rr(X, y): X1 = np.c_[np.ones(len(X)), X]; return np.linalg.solve(X1.T@X1 + lam*np.eye(X1.shape[1]), X1.T@y)
    return rr(np.vstack([d[3][d[7]] for d in D]), np.concatenate([d[5][d[7]] for d in D])), rr(np.vstack([d[4][d[7]] for d in D]), np.concatenate([d[6][d[7]] for d in D]))
def aplicar(k, d, prom=.12):
    o = np.c_[np.ones(len(d[3])), d[3]]@k[0]; ol = np.c_[np.ones(len(d[4])), d[4]]@k[1]; t = d[1]["t"]; i = [i for i, p in picos(o, .4, prom) if d[1]["v"][i] > .12]
    return t[i], np.where(ol[i] > 0, "I", "D"), ol[i]
FUERA = []
def medir(res):
    c = np.zeros(4, int); T = []; lado = []
    for (n, s, R), (d, ld) in res:
        c += puntuar_tol(d, R); b = np.stack([banda(s["P"][:, i], 0, .45) for i in (0, 1)], 1); Sv = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(b, axis=0).T))]); t = s["t"]
        if len(d) < 3: continue
        for a, e in pares(R):
            i, j = np.argmin(abs(d-a["t"])), np.argmin(abs(d-e["t"]))
            if abs(d[i]-a["t"]) < .35: lado.append(ld[i] == a["lado"])
            if j != i+1 or abs(d[i]-a["t"]) > .4 or abs(d[j]-e["t"]) > .4: continue
            giro = abs(np.degrees(np.angle(np.exp(1j*(e["rumbo"]-a["rumbo"])))))
            if giro > 20 or a["disp"] > .03 or e["disp"] > .03: continue
            h = np.angle(np.exp(1j*a["rumbo"]) + np.exp(1j*e["rumbo"])); u = np.array([np.cos(h), np.sin(h)]); L = (e["x"]-a["x"])*u[0]+(e["y"]-a["y"])*u[1]
            if not .02 < L < 1.2: FUERA.append((n[5:30], round(a['t']-t[0], 1), a['lado'], round(L, 2))); continue
            T.append((L, np.interp(d[j], t, Sv)-np.interp(d[i], t, Sv), e["t"]-a["t"], d[j]-d[i], d[i]-a["t"], R and quien(n) != "P01"))
    T = np.array(T, float); r = np.corrcoef(T[:, 0], T[:, 1])[0, 1]
    return f"1 paso {100*c[1]/c.sum():3.0f}% (perd {c[0]}, dobl {c[2:].sum()}, n {c.sum()}) | instante sd {1e3*T[:,4].std():3.0f} ms | intervalo sd {1e3*(T[:,3]-T[:,2]).std():3.0f} ms r {np.corrcoef(T[:,2],T[:,3])[0,1]:.2f} | largo por paso r {r:.2f} error {100*(T[:,1]-T[:,0]).std():.1f} cm sesgo {100*(T[:,1]-T[:,0]).mean():+.1f} | lado {100*np.mean(lado):.0f}%"
def puntuar_tol(d, R):
    c = np.zeros(4, int); f = np.median([d[np.argmin(abs(d-a["t"]))]-a["t"] for a in R]) if len(d) else 0
    for a, b in pares(R): h = .5*(b["t"]-a["t"]); c[min(3, ((d-f > b["t"]-h) & (d-f <= b["t"]+h)).sum())] += 1   # uno por apoyo
    return c
def refinar(k, d, tol=.3):
    """Cuenta el detector combinado; el filtro mueve cada paso a su máximo cercano y da el lado."""
    s = d[1]; t = s["t"]; b = d_comb(s, **P); o = np.c_[np.ones(len(d[3])), d[3]]@k[0]; ol = np.c_[np.ones(len(d[4])), d[4]]@k[1]; r = []
    for x in b - DESF:
        i0, i1 = np.searchsorted(t, [x-tol, x+tol]); i = i0 + int(np.argmax(o[i0:i1] - 1.5*((t[i0:i1]-x)/1.)**2)) if i1 > i0 else np.searchsorted(t, x)
        i = min(max(i, 0), len(t)-1); r.append((t[i], ol[i]))
    r = np.array(sorted(r)).reshape(-1, 2); return r[:, 0], np.where(r[:, 1] > 0, "I", "D"), r[:, 1]
DESF = .15   # el máximo de la señal combinada llega ~150 ms después del primer apoyo visto por la cámara
if __name__ == "__main__":
    C = conjunto(); base = [((n, s, R), (lambda d: (d, np.array(["I"]*len(d))))(d_comb(s, **P))) for n, s, R in C]
    for w in ("P01", "otros"): print("combinado      ", w, medir([r for r in base if (quien(r[0][0]) == "P01") == (w == "P01")]))
    for con in (False, True):
        D = prep(C, con); nom = "pose+IMU" if con else "solo pose"
        for lam in (30., 1000.):
            k = ajustar([d for d in D if quien(d[0]) == "P01"], lam)
            print(f"{nom} lam{lam:.0f} entrenado P01 -> otros:", medir([((d[0], d[1], d[2]), aplicar(k, d)[:2]) for d in D if quien(d[0]) != "P01"]))
        r = []
        for q in sorted({quien(d[0]) for d in D}):   # dejar una persona fuera; para P01, dejar una sesión fuera
            for d in [d for d in D if quien(d[0]) == q]:
                k = ajustar([e for e in D if (quien(e[0]) != q if q != "P01" else e[0] != d[0])], 300.); r.append(((d[0], d[1], d[2]), refinar(k, d)[:2]))
        for q in ("P01", "P02", "P03", "P04"): print(f"{nom} REFINADO dejando fuera {q}:", medir([x for x in r if quien(x[0][0]) == q]))
        print(f"{nom} REFINADO todos:", medir(r))
    print("pares descartados por longitud imposible:", sorted(set(FUERA)))

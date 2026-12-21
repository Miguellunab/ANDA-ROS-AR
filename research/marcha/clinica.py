"""Investigación: variabilidad, arranque, giros, fatiga, ritmo con el metrónomo, lado/asimetría e índice de congelamiento."""
from pathlib import Path
from validar import *
import filtro as Fi
rng = np.random.default_rng(0)
def yaw(t, q):
    """Giro acumulado alrededor de la vertical (vale también mirando al suelo)."""
    R = qmat(q/np.linalg.norm(q, axis=1)[:, None]); d = np.einsum("nij,nkj->nik", R[1:], R[:-1]); return np.r_[0, np.cumsum((d[:, 1, 0]-d[:, 0, 1])/2)]
def carga(n):
    d = Path(tomas()[n][0]); t, p, e, ok = G.leer_motor(d/"motor.jsonl"); an, _ = G.leer_lineas(d/"lines.jsonl"); r = G.analizar(t, p, e, ok, an)
    tm, pm, q = motor(str(d)); g = np.arange(tm[0], tm[-1], 1/60); Y = np.degrees(np.interp(g, tm, yaw(tm, q))); r["g"] = g; r["yaw"] = G.banda(Y, 0, .5); r["ancla"] = an; return r
def giros(r, minimo=60., vel=20.):
    w = np.gradient(r["yaw"], 1/60); m = abs(w) > vel; c = np.flatnonzero(np.diff(np.r_[0, m.astype(int), 0])); o = []
    for a, b in zip(c[::2], c[1::2]):
        D = r["yaw"][b-1]-r["yaw"][a]
        if abs(D) >= minimo: ta, tb = r["g"][a], r["g"][b-1]; o.append((ta, tb-ta, D, sum(ta <= x["t"] <= tb for x in r["pasos"])))
    return o
N = [n for n in tomas() if motor(tomas()[n][0]) is not None and "escalera" not in n]; DAT = {n: carga(n) for n in N}; DAT = {n: r for n, r in DAT.items() if len(r["pasos"]) >= 20}
Ruta = [n for n in DAT if "auditoria" in n]
def rectos(r):
    """Pasos en recto y a ritmo: sin giro (<15° en el paso) ni junto al arranque o la parada."""
    o = []; P = r["pasos"]
    for i, x in enumerate(P):
        if x["largo"] is None or i < 2 or i+1 >= len(P) or P[i-1]["largo"] is None or P[i+1]["largo"] is None: continue
        if abs(np.interp(x["t"], r["g"], r["yaw"]) - np.interp(x["t"]-x["dt"], r["g"], r["yaw"])) < 15: o.append((x["t"], x["dt"], x["largo"]))
    return np.array(o).reshape(-1, 3)
cv = lambda z: 100*np.std(z, ddof=1)/np.mean(z)
print("== 1. VARIABILIDAD (CV %, todos los pasos seguidos / solo rectos a ritmo)")
T = []
for n, r in DAT.items():
    a = np.array([(x["dt"], x["largo"]) for x in r["pasos"] if x["largo"]]); b = rectos(r)
    if len(b) < 12: continue
    T.append((quien(n), n in Ruta, cv(a[:, 0]), cv(a[:, 1]), cv(b[:, 1]), cv(b[:, 2]), len(b), b[:, 2].mean())); print(f"  {n[5:45]:40s} tiempo {T[-1][2]:.0f}/{T[-1][4]:.0f}  longitud {T[-1][3]:.0f}/{T[-1][5]:.0f}  n rectos {len(b)}")
U = np.array([t[2:] for t in T if t[1]]); print("  misma ruta, 9 tomas P01: CV tiempo rectos %.1f ± %.1f | CV longitud rectos %.1f ± %.1f | longitud media %.3f ± %.3f m" % (U[:,2].mean(), U[:,2].std(ddof=1), U[:,3].mean(), U[:,3].std(ddof=1), U[:,5].mean(), U[:,5].std(ddof=1)))
print("== 2. ARRANQUE")
for n, r in DAT.items():
    if not r["pasos"]: continue
    o = []
    for tr in r["tramos"]:
        c = np.flatnonzero(np.diff(tr.andando.astype(int)) == 1)
        for i in c:
            p = tr.pasos[(tr.pasos > tr.t[i]-1.2)]
            if len(p) and i > 60: o.append(p[0]-tr.t[i])
    print(f"  {n[5:45]:40s} anclaje→primer paso {r['pasos'][0]['t']-r['ancla']:5.1f} s | arranques {len(o)}  salida del cuerpo→primer apoyo: mediana {np.median(o) if o else np.nan:.2f} s, máx {max(o) if o else np.nan:.2f}")
print("== 3. GIROS (>60° seguidos)")
for n, r in DAT.items(): g = giros(r); print(f"  {n[5:45]:40s} {len(g):2d} giros  dur mediana {np.median([x[1] for x in g]) if g else 0:.1f} s  grados {[int(x[2]) for x in g][:12]}  pasos/giro {np.mean([x[3] for x in g]) if g else 0:.1f}")
print("== 4. FATIGA (primer tercio → último, pasos rectos; IC95 por remuestreo)")
for n, r in DAT.items():
    b = rectos(r); k = len(b)//3
    if k < 8: continue
    def dif(j): x, y = b[:k, j], b[-k:, j]; B = [rng.choice(y, k).mean()/rng.choice(x, k).mean()-1 for _ in range(2000)]; return 100*(y.mean()/x.mean()-1), *np.percentile(100*np.array(B), [2.5, 97.5])
    print(f"  {n[5:45]:40s} tercio {k:2d} pasos  longitud %+.0f %% [%.0f, %.0f]   tiempo %+.0f %% [%.0f, %.0f]" % (*dif(2), *dif(1)))
print("== 5. RITMO: concentración de fase con el golpe de 1,2 s (50 BPM); sin audio = azar")
for n in Ruta:
    t = np.array([x["t"] for x in DAT[n]["pasos"]]); R = {T0: abs(np.exp(2j*np.pi*t/T0).mean()) for T0 in (1.2, .6)}; nulo = np.percentile([abs(np.exp(2j*np.pi*rng.random(len(t))).mean()) for _ in range(2000)], 95)
    dt = np.array([x["dt"] for x in DAT[n]["pasos"] if x["dt"]]); print(f"  {n[5:45]:40s} R(1,2 s) {R[1.2]:.2f}  R(0,6 s) {R[.6]:.2f}  umbral 95 % {nulo:.2f}  pasos con intervalo 1,2±0,1 s: {100*np.mean(abs(dt-1.2)<.1):.0f} %")
print("== 6. LADO Y ASIMETRÍA (filtro con IMU, sin ver esa toma)")
C = Fi.conjunto(); D = Fi.prep(C, True); Z = []
for d in D:
    q = quien(d[0]); k = Fi.ajustar([e for e in D if (quien(e[0]) != q if q != "P01" else e[0] != d[0])], 300.); t = d[1]["t"]; ol = np.c_[np.ones(len(d[4])), d[4]]@k[1]
    r = toma(d[0]); ps = r["pasos"]; R = d[2]; lg = {"I": [], "D": []}; lc = {"I": [], "D": []}; ok = []; alt = []; ant = None
    for x in ps:
        s = "I" if np.interp(x["t"], t, ol) > 0 else "D"; x["lado"] = s
        if x["largo"]: lg[s].append(x["largo"]); alt.append(s != ant)
        ant = s
    for a, b in pares(R):
        j = min(ps, key=lambda x: abs(x["t"]-b["t"]))
        if abs(j["t"]-b["t"]) < .4: ok.append(j["lado"] == b["lado"])
        if dang(a["rumbo"], b["rumbo"]) < 20 and max(a["disp"], b["disp"]) < .03: u = ang(a["rumbo"], b["rumbo"]); lc[b["lado"]].append((b["x"]-a["x"])*np.cos(u)+(b["y"]-a["y"])*np.sin(u))
    as_ = lambda l: 200*(np.mean(l["I"])-np.mean(l["D"]))/(np.mean(l["I"])+np.mean(l["D"])) if min(len(l["I"]), len(l["D"])) >= 5 else np.nan
    Z.append((100*np.mean(ok), len(ok), as_(lg), as_(lc))); print(f"  {d[0][5:45]:40s} lado correcto {Z[-1][0]:3.0f} % (n={len(ok)})  alternancia {100*np.mean(alt):.0f} %  asimetría longitud: anda-go {Z[-1][2]:+.0f} %  cámara {Z[-1][3]:+.0f} %")
Z = np.array(Z); m = np.isfinite(Z[:, 2:]).all(1); print("  lado total %.1f %%; asimetría r=%.2f n=%d" % (np.average(Z[:, 0], weights=Z[:, 1]), np.corrcoef(Z[m, 2], Z[m, 3])[0, 1], m.sum()))
print("== 7. ÍNDICE DE CONGELAMIENTO (potencia 3–8 Hz / 0,5–3 Hz de la aceleración vertical, ventanas de 4 s, personas sanas)")
A_ = {"anda": [], "pausa": []}
for n, r in DAT.items():
    if not tomas()[n][1]: continue
    I = imu(tomas()[n][1]); s = Fi.remuestrear(n); g = s["t"]; R = qmat(s["q"]/np.linalg.norm(s["q"], axis=1)[:, None]); w = np.ones(17)/17
    a = sum(R[:, 2, k]*np.interp(g, I[:, 0], np.convolve(I[:, 5+k], w, "same")) for k in range(3))
    for i in range(0, len(g)-240, 60):
        x = a[i:i+240]; x = (x-x.mean())*np.hanning(240); S = abs(np.fft.rfft(x))**2; f = np.fft.rfftfreq(240, 1/60); lo, hi = S[(f >= .5) & (f < 3)].sum(), S[(f >= 3) & (f < 8)].sum(); v = np.interp(g[i:i+240], s["t"], s["v"])
        if g[i] < r["ancla"]: continue
        if v.min() > .15: A_["anda"].append((hi/lo, np.sqrt(hi+lo)))
        elif v.max() < .1: A_["pausa"].append((hi/lo, np.sqrt(hi+lo)))
for k, v in A_.items(): v = np.array(v); print(f"  {k}: n={len(v)}  índice mediana {np.median(v[:,0]):.2f}  p95 {np.percentile(v[:,0],95):.2f}  | energía total mediana {np.median(v[:,1]):.1f}")

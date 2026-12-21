"""¿Distingue el par estéreo suelo libre de pared? Sin red neuronal: rectificar a 320x240, StereoBM, puntos al mundo y rejilla de 10 cm.
Verdad parcial: por donde la persona camina después (±0,15 m) era suelo libre => cortar ahí es un falso corte."""
import json, struct, sys, time, cv2, numpy as np
from concurrent.futures import ProcessPoolExecutor as X
from pathlib import Path
from banco import D, OUT, Session, jl
from e2_estereo import H, calib, qmat
cv2.setNumThreads(1)
W, HH, F = 320, 240, 125.; CELL = .10; FAR = 4.0; SAT = True; VOT = 4; CERCA = .65; NMIN = 3
OUTD = Path("/volumes/HumanDev/ANDA/Results/giro-suelo-20261218".replace("/volumes", "/Volumes")); OUTD.mkdir(exist_ok=True)
import os
for _x in os.environ.get("SUELO", "").split(): _k, _v = _x.split("="); globals()[_k] = float(_v)   # llega también a los procesos hijos
def rectif(cams):
    (R0, t0, K0, k0), (R1, t1, K1, k1) = cams; c0, c1 = -R0.T @ t0, -R1.T @ t1        # centros en IMU
    x = c1 - c0; B = np.linalg.norm(x); x = x / B; z = R0[2] + R1[2]; z -= x * (z @ x); z /= np.linalg.norm(z); y = np.cross(z, x); Rr = np.stack([x, y, z])
    P = np.array([[F, 0, W / 2], [0, F, HH / 2], [0, 0, 1.]]); M = []
    for R, K, k in ((R0, K0, k0), (R1, K1, k1)):
        M.append(cv2.fisheye.initUndistortRectifyMap(np.array([[K[0], 0, K[2]], [0, K[1], K[3]], [0, 0, 1.]]), np.array(k, float), Rr @ R.T, P, (W, HH), cv2.CV_16SC2))
    return Rr, c0, B, M
def frames(name, step, p=None):
    with open(p or OUT / "sensores" / f"{name}.bin", "rb") as f:
        n = 0
        while True:
            h = f.read(24)
            if len(h) < 24: return
            k, sz, t, _ = H.unpack(h); body = f.read(sz)
            if k != b"J" or len(body) < sz: continue
            n += 1
            if n % step: continue
            _, _, nl, nr = struct.unpack_from("<IIII", body)
            yield t, cv2.imdecode(np.frombuffer(body, np.uint8, nl, 16), 0), cv2.imdecode(np.frombuffer(body, np.uint8, nr, 16 + nl), 0)
def puntos(L, R, rec, bm, stats=None):
    Rr, c0, B, M = rec; t0 = time.perf_counter()
    a, b = [cv2.remap(i, m[0], m[1], cv2.INTER_LINEAR) for i, m in zip((L, R), M)]; d = bm.compute(a, b).astype(np.float32) / 16
    v, u = np.nonzero(d[::3, ::3] > 2.); v = v * 3; u = u * 3; Z = F * B / d[v, u]; ok = Z < FAR + 1; u, v, Z = u[ok], v[ok], Z[ok]
    P = np.stack([(u - W / 2) / F * Z, (v - HH / 2) / F * Z, Z], 1) @ Rr + c0
    if SAT: s = cv2.dilate((a > 245).astype(np.uint8), np.ones((11, 11), np.uint8))[v, u] == 0; P = P[s]   # bordes quemados
    if stats is not None: stats.append(1e3 * (time.perf_counter() - t0))
    return P, a, d
def motor(d):
    m = [r for r in jl(Path(d) / "motor.jsonl") if r.get("k") == "p" and r["valid"]]
    return np.array([r["t"] for r in m]), np.array([r["p"] for r in m]), np.array([r["q"] for r in m]), np.array([r["e"] for r in m])
def corredor(G, p, f, ancho=.25):
    """Primera distancia con obstáculo en el corredor de las líneas. G: dict celda -> votos con signo."""
    l = np.array([-f[1], f[0]])
    for s in np.arange(CERCA, FAR, CELL):
        n = 0
        for u in np.arange(-ancho, ancho + .01, CELL):
            q = p + s * f + u * l; n += G.get((int(np.floor(q[0] / CELL)), int(np.floor(q[1] / CELL))), 0) >= VOT
        if n >= 2: return s
    return None
def run(a):
    name, d, H_ = a; rec = rectif(calib(d)); mt, mp, mq, me = motor(d); bm = cv2.StereoBM_create(48, 11); bm.setUniquenessRatio(12); bm.setTextureThreshold(8); bm.setSpeckleWindowSize(60); bm.setSpeckleRange(2)
    G = {}; st = []; rows = []; dz = 0.; ep = None
    for t, L, R in frames(name, 3, ruta(d)):
        j = np.searchsorted(mt, t - 2_000_000)
        if j >= len(mt) or abs(mt[j] - t) > 2e7: continue
        if ep != me[j]: G = {}; ep = me[j]
        p, Rwi = mp[j], qmat(mq[j]); P, im, dis = puntos(L, R, rec, bm, st); Pw = P @ Rwi.T + p; zf = np.median(mp[max(0, j - 2000):j + 1, 2]) - H_   # la altura lenta de la cabeza
        h = Pw[:, 2] - zf; g = h[np.abs(h) < .35]                                          # corrige la altura con el propio suelo
        if len(g) > 60: hh, e = np.histogram(g, 35, (-.35, .35)); hh = np.convolve(hh, np.ones(5), "same"); k = int(hh.argmax()); dz = .85 * dz + .15 * (e[k] + .01)
        h = h - dz; r = np.linalg.norm(Pw[:, :2] - p[:2], axis=1); c = np.floor(Pw[:, :2] / CELL).astype(int)
        for m, w in (((h > .25) & (h < 1.9) & (r < FAR) & (r > CERCA), 1), ((np.abs(h) < .12) & (r < FAR), -2)):
            cc, n = np.unique(c[m], axis=0, return_counts=True)
            for k, q in zip(map(tuple, cc), n):
                if q >= NMIN: G[k] = int(np.clip(G.get(k, 0) + w, -4, 8))
        f = -Rwi[:2, 1] + Rwi[:2, 2]; f = f / (np.linalg.norm(f) + 1e-9); i1 = np.searchsorted(mt, t + 6e9); fut = mp[j:i1:20][me[j:i1:20] == ep, :2] - p[:2]
        s = fut @ f; lat = np.abs(fut @ np.array([-f[1], f[0]])); reach = s[lat < .2].max() if (lat < .2).any() else 0.     # hasta dónde llegó andando por ese corredor
        rows.append((t * 1e-9, corredor(G, p[:2], f) or np.nan, reach, np.degrees(np.arcsin(np.clip(Rwi[2, 1], -1, 1))), (np.abs(h) < .12).sum(), (h > .25).sum(), len(h)))
    return name, np.array(rows), np.array(st)
def ruta(d):
    return Path(d) / "sensores_1.bin" if "pruebas-oficina" in str(d) else None
def nuevas():
    o = []
    for f in sorted(Path("/Volumes/HumanDev/ANDA/pruebas-oficina").glob("P*/version-*/2026*/sensores_1.bin")):
        if f.stat().st_size > 1e6 and "estatura" not in f.parent.name: o.append((f.parent.name, f.parent, json.load(open(f.parent / "meta.json"))["args"]["eye_height"]))
    return o
def lista():
    o = []
    for n in sorted(x.stem for x in (OUT / "sensores").glob("*.bin")):
        for b in (D, OUT / "fisicas/sesiones"):
            if (b / n).exists() and "escal" not in n and "cabeza" not in n and "Estabil" not in n: o.append((n, b / n, {"Miguel": 1.57, "P02": 1.58, "P03": 1.57, "P04": 1.75}[n[20:].split("_")[0]]))
    return o
if __name__ == "__main__":
    for x in [y for y in sys.argv[1:] if "=" in y]: k, v = x.split("="); globals()[k] = float(v)
    A = nuevas() if "nuevas" in sys.argv else lista(); R = []
    with X(7) as ex:
        for n, a, st in ex.map(run, A):
            c, reach = a[:, 1], a[:, 2]; w = reach > CERCA + .15; fc = w & (c < reach - .15)
            "-v" in sys.argv or print(f"{n[5:45]:40s} n={len(a)} corta {100*np.mean(np.isfinite(c)):.0f}% dist med {np.nanmedian(c):.1f} m | falso corte {100*fc.sum()/max(1,w.sum()):.1f}% de {w.sum()} | {np.median(st):.1f} ms", flush=True); R.append(a)
    a = np.vstack(R); w = a[:, 2] > CERCA + .15; print(os.environ.get('SUELO'), f"TOTAL falso corte {100*np.mean(a[w,1] < a[w,2]-.15):.1f}% (n={w.sum()}) corta {100*np.mean(np.isfinite(a[:,1])):.0f}%")

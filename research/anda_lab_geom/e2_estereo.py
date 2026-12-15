"""Altura real IMU-suelo medida con el par estéreo (referencia independiente del núcleo y de la deriva del motor).

Barrido de planos horizontales: la gravedad la da la orientación del motor; para cada altura h se proyectan parches del
suelo (0,5-2,6 m por delante) en L0 y R0 y se busca el h de máxima correlación. No usa la posición del motor.
"""
import struct, sys, cv2, numpy as np, re, yaml
from pathlib import Path
from banco import D, OUT, jl
cv2.setNumThreads(1)
H = struct.Struct("<c3xIqq")
def calib(d):
    txt = open(d / "config/kalibr_imucam_chain.yaml").read().replace("%YAML:1.0", "")
    y = yaml.safe_load(txt); o = []
    for c in ("cam0", "cam1"):
        T = np.array(y[c]["T_cam_imu"]); o.append((T[:3, :3], T[:3, 3], y[c]["intrinsics"], y[c]["distortion_coeffs"]))
    return o
def proj(P, K, k):
    r = np.hypot(P[..., 0], P[..., 1]) + 1e-12; th = np.arctan2(r, P[..., 2]); t2 = th * th
    td = th * (1 + t2 * (k[0] + t2 * (k[1] + t2 * (k[2] + t2 * k[3])))); s = td / r
    return K[0] * P[..., 0] * s + K[2], K[1] * P[..., 1] * s + K[3], th
def qmat(q):
    w, x, y, z = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)], [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)], [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])
# parches: 0,26 m con 11x11 muestras
fw = np.arange(0.5, 2.7, 0.22); lt = np.arange(-0.69, 0.7, 0.23); g = np.linspace(-.13, .13, 10)
C = np.array([(a, b) for a in fw for b in lt]); GX, GY = np.meshgrid(g, g, indexing="ij")
PX = (C[:, 0, None] + GX.ravel()).astype(np.float32); PY = (C[:, 1, None] + GY.ravel()).astype(np.float32)
HS = np.arange(1.05, 2.25, 0.02).astype(np.float32)
def measure(L, R, Rwi, cams):
    Rwi = Rwi.astype(np.float32); cams = [(a.astype(np.float32), b.astype(np.float32), K, k) for a, b, K, k in cams]
    # dirección horizontal de la mirada: cuerpo IMU +Y atrás -> frente = -Y; si se mira muy abajo, usar +Z (arriba de la cabeza)
    f = -Rwi[:, 1]; u = Rwi[:, 2]; lft = Rwi[:, 0]; hf = np.cross(lft, np.array([0, 0, 1], np.float32)); n = np.linalg.norm(hf)
    if n < 0.3: return None
    hf /= n; hl = np.cross(np.array([0, 0, 1], np.float32), hf)
    if hf @ (f + u) < 0: hf, hl = -hf, -hl
    XY = PX[..., None] * hf + PY[..., None] * hl                              # (P,81,3)
    score = np.full((len(HS), len(C)), np.nan, np.float32); tex = np.zeros((len(HS), len(C)), np.float32)
    P = XY[None] - HS[:, None, None, None] * np.array([0, 0, 1], np.float32); Pi = P @ Rwi   # en IMU
    S = []
    for (Rc, tc, K, k), im in zip(cams, (L, R)):
        Pc = Pi @ Rc.T + tc; uu, vv, th = proj(Pc, K, k); ok = (th < 1.15) & (uu > 4) & (uu < 635) & (vv > 4) & (vv < 475)
        sh = uu.shape; v = cv2.remap(im, uu.reshape(sh[0] * sh[1], -1).astype(np.float32), vv.reshape(sh[0] * sh[1], -1).astype(np.float32), cv2.INTER_LINEAR).reshape(sh)
        S.append((v, ok.all(-1)))
    (a, oa), (b, ob) = S; a = a - a.mean(-1, keepdims=True); b = b - b.mean(-1, keepdims=True); sa = np.sqrt((a * a).mean(-1)); sb = np.sqrt((b * b).mean(-1))
    z = (a * b).mean(-1) / (sa * sb + 1.5); good = oa & ob & (np.minimum(sa, sb) > 1.2); full = (oa & ob).all(0)
    if full.sum() < 8: return None
    # voto por parche: solo cuenta el tramo cercano a su propio máximo y si ese máximo destaca
    z = np.where(good, z, 0)[:, full]; mx = z.max(0); rng = mx - np.percentile(z, 30, axis=0)
    v = np.clip((z - (mx - 0.12)) / 0.12, 0, 1) * np.clip((mx - 0.6) / 0.3, 0, 1) * np.clip(rng / 0.3, 0, 1)
    return v.sum(1).astype(np.float32)
def run(name, step=5):
    d = D / name; out = OUT / "datos" / f"estereo_{name}.npy"
    if out.exists(): return np.load(out)
    cams = calib(d); m = [r for r in jl(d / "motor.jsonl") if r.get("k") == "p"]; mt = np.array([r["t"] for r in m]); rows = []; n = 0
    with open(OUT / "sensores" / f"{name}.bin", "rb") as f:
        while True:
            h = f.read(24)
            if len(h) < 24: break
            k, sz, t, _ = H.unpack(h); body = f.read(sz)
            if k != b"J" or len(body) < sz: continue
            n += 1
            if n % step: continue
            j = int(np.searchsorted(mt, t)); j = min(j, len(m) - 1)
            if not m[j]["valid"] or abs(mt[j] - t) > 2e7: continue
            w, hh, nl, nr = struct.unpack_from("<IIII", body)
            L = cv2.imdecode(np.frombuffer(body, np.uint8, nl, 16), 0).astype(np.float32); R = cv2.imdecode(np.frombuffer(body, np.uint8, nr, 16 + nl), 0).astype(np.float32)
            # paso alto y anulación de zonas saturadas (reflejos)
            L, R = [np.where(cv2.dilate((i > 245).astype(np.uint8), np.ones((9, 9))) > 0, 0, np.clip(i - cv2.GaussianBlur(i, (0, 0), 12), -40, 40)).astype(np.float32) for i in (L, R)]
            Rwi = qmat(m[j]["q"]); r = measure(L, R, Rwi, cams)
            if r is None: continue
            pitch = np.degrees(np.arcsin(np.clip(Rwi[2, 1], -1, 1)))   # frente=-Y: baja si Y apunta arriba
            rows.append(np.r_[t * 1e-9, pitch, m[j]["p"][2], r])
    a = np.array(rows); np.save(out, a); return a
def aggregate(a, win=1.5):
    """Suma curvas de ±win s desplazadas por el movimiento vertical del motor. Devuelve t, pitch, z_motor, h, contraste."""
    out = []; dh = HS[1] - HS[0]
    for i in range(0, len(a), 2):
        k = np.abs(a[:, 0] - a[i, 0]) <= win; c = np.zeros(len(HS))
        for r in a[k]:
            c += np.interp(HS + (r[2] - a[i, 2]), HS, r[3:], 0, 0)   # h del cuadro r = h_i + (z_r - z_i)
        c = np.convolve(c, np.ones(3) / 3, "same"); j = int(np.argmax(c))
        if 2 < j < len(HS) - 3 and c[j] > 0:
            far = np.abs(HS - HS[j]) > 0.08; w = slice(j - 2, j + 3); out.append((a[i, 0], a[i, 1], a[i, 2], (c[w] * HS[w]).sum() / c[w].sum(), 1 - c[far].max() / c[j], k.sum()))
    return np.array(out).reshape(-1, 6)
if __name__ == "__main__":
    import concurrent.futures as cf
    names = sys.argv[1:] or sorted(p.stem for p in (OUT / "sensores").glob("*.bin"))
    with cf.ProcessPoolExecutor(3) as ex:
        for nm, a in zip(names, ex.map(run, names)):
            g_ = aggregate(a); b = g_[g_[:, 4] > 0.08] if len(g_) else g_
            bins = [(-20, 20), (20, 35), (35, 50), (50, 65), (65, 90)]
            print(f"{nm[11:42]:32s} n={len(g_)} claras={len(b)} ", " ".join("  -- " if ((b[:, 1] >= lo) & (b[:, 1] < hi)).sum() < 4 else f"{np.median(b[(b[:,1]>=lo)&(b[:,1]<hi),3]):.3f}" for lo, hi in bins), flush=True)

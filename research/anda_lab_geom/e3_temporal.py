"""Altura de suelo "sin patinaje": plano que hace coincidir la textura del suelo entre dos instantes de L0 según la pose
del motor (en sus unidades, escala incluida). Dibujar a otra altura Hv hace patinar las líneas 1-Hv/h* por metro."""
import struct, sys, cv2, numpy as np
from banco import D, OUT, jl
from e2_estereo import H, calib, proj, qmat, HS, PX, PY, aggregate
def prep(b):
    i = cv2.imdecode(b, 0).astype(np.float32)
    return np.where(cv2.dilate((i > 245).astype(np.uint8), np.ones((9, 9))) > 0, 0, np.clip(i - cv2.GaussianBlur(i, (0, 0), 12), -40, 40)).astype(np.float32)
def samp(im, P, pos, Rwi, cam):
    Rc, tc, K, k = cam; Pc = ((P - pos) @ Rwi) @ Rc.T + tc; uu, vv, th = proj(Pc, K, k)
    ok = (th < 1.15) & (uu > 4) & (uu < 635) & (vv > 4) & (vv < 475); sh = uu.shape
    return cv2.remap(im, uu.reshape(sh[0]*sh[1], -1).astype(np.float32), vv.reshape(sh[0]*sh[1], -1).astype(np.float32), cv2.INTER_LINEAR).reshape(sh), ok.all(-1)
def curve(A, B, cam):
    (ia, pa, Ra), (ib, pb, Rb) = [(i, p_.astype(np.float32), r_.astype(np.float32)) for i, p_, r_ in (A, B)]; pb = pb - pa; pa = pa * 0; cam = (cam[0].astype(np.float32), cam[1].astype(np.float32), *cam[2:]); lft = Ra[:, 0]; hf = np.cross(lft, np.array([0, 0, 1], np.float32)); n = np.linalg.norm(hf)
    if n < .3: return None
    hf /= n; hf = -hf if hf @ (-Ra[:, 1] + Ra[:, 2]) < 0 else hf; hl = np.cross(np.array([0, 0, 1], np.float32), hf)
    P = pa + PX[..., None] * hf + PY[..., None] * hl; P = P[None] - HS[:, None, None, None] * np.array([0, 0, 1], np.float32)
    a, oa = samp(ia, P, pa, Ra, cam); b, ob = samp(ib, P, pb, Rb, cam); full = (oa & ob).all(0)
    if full.sum() < 8: return None
    a = a[:, full]; b = b[:, full]; a = a - a.mean(-1, keepdims=True); b = b - b.mean(-1, keepdims=True); sa = np.sqrt((a*a).mean(-1)); sb = np.sqrt((b*b).mean(-1))
    z = np.where(np.minimum(sa, sb) > 1.2, (a*b).mean(-1) / (sa*sb + 1.5), 0); mx = z.max(0); rng = mx - np.percentile(z, 30, axis=0)
    return (np.clip((z - (mx - .12)) / .12, 0, 1) * np.clip((mx - .6) / .3, 0, 1) * np.clip(rng / .3, 0, 1)).sum(1).astype(np.float32)
def run(name, step=4):
    out = OUT / "datos" / f"temporal_{name}.npy"
    if out.exists(): return np.load(out)
    d = D / name; cam = calib(d)[0]; m = [r for r in jl(d / "motor.jsonl") if r.get("k") == "p"]; mt = np.array([r["t"] for r in m]); hist = []; rows = []; n = 0
    with open(OUT / "sensores" / f"{name}.bin", "rb") as f:
        while True:
            h = f.read(24)
            if len(h) < 24: break
            k, sz, t, _ = H.unpack(h); body = f.read(sz)
            if k != b"J" or len(body) < sz: continue
            j = min(int(np.searchsorted(mt, t - 2_000_000)), len(m) - 1)
            if not m[j]["valid"] or abs(mt[j] - t) > 2e7: hist.clear(); continue
            nl = struct.unpack_from("<I", body, 8)[0]; cur = (prep(np.frombuffer(body, np.uint8, nl, 16)), np.array(m[j]["p"]), qmat(m[j]["q"])); e = m[j]["e"]
            hist = [x for x in hist if t - x[0] < 1.3e9 and x[2] == e]; n += 1
            if n % step == 0:
                for tt, c, _ in reversed(hist):     # par más reciente con ≥0,22 m de avance
                    if np.linalg.norm(c[1][:2] - cur[1][:2]) >= 0.22:
                        r = curve(cur, c, cam)
                        if r is not None: rows.append(np.r_[t * 1e-9, np.degrees(np.arcsin(np.clip(cur[2][2, 1], -1, 1))), cur[1][2], r])
                        break
            hist.append((t, cur, e))
    a = np.array(rows) if rows else np.zeros((0, 3 + len(HS))); np.save(out, a); return a
if __name__ == "__main__":
    import concurrent.futures as cf
    names = sys.argv[1:] or sorted(p.stem for p in (OUT / "sensores").glob("*.bin"))
    with cf.ProcessPoolExecutor(3) as ex:
        for nm, a in zip(names, ex.map(run, names)):
            g = aggregate(a); bins = [(-20, 20), (20, 35), (35, 50), (50, 65), (65, 90)]
            print(f"{nm[11:42]:32s} n={len(g)}", " ".join("  -- " if ((g[:, 1] >= lo) & (g[:, 1] < hi)).sum() < 4 else f"{np.median(g[(g[:,1]>=lo)&(g[:,1]<hi),3]):.3f}" for lo, hi in bins), flush=True)

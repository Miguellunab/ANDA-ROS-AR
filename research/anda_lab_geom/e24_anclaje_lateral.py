"""Anclaje horizontal real: desplazamiento aparente del piso (cm, adelante/derecha) entre dos imágenes de L0 según la pose del motor.
Se fija la altura con el modelo de postura y se busca, por parche, el corrimiento que hace coincidir la textura. Ajuste robusto t + giro."""
import sys, json, struct, cv2, numpy as np
from banco import OUT, Session, jl
from e2_estereo import H, calib, proj, qmat
from e3_temporal import prep
cv2.setNumThreads(4); g = np.linspace(-.1, .1, 9); GX, GY = np.meshgrid(g, g, indexing="ij"); Gx, Gy = GX.ravel(), GY.ravel()
C = np.array([(a, b) for a in np.arange(.2, 2., .2) for b in np.arange(-.6, .61, .2)]); S = np.arange(-.08, .081, .01); SX, SY = np.meshgrid(S, S, indexing="ij")
def samp(im, P, pos, R, cam):
    Rc, tc, K, k = cam; Pc = ((P - pos) @ R) @ Rc.T + tc; u, v, th = proj(Pc, K, k); ok = (th < 1.1) & (u > 4) & (u < 635) & (v > 4) & (v < 475)
    sh = u.shape; return cv2.remap(im, u.reshape(-1, sh[-1]).astype(np.float32), v.reshape(-1, sh[-1]).astype(np.float32), cv2.INTER_LINEAR).reshape(sh), ok.all(-1)
def pair(A, B, cam, heye):
    (ia, pa, Ra), (ib, pb, Rb) = A, B; l = Ra[:, 0]; hf = np.cross(l, [0, 0, 1.]); n = np.linalg.norm(hf)
    if n < .3: return None
    hf /= n; hf = -hf if hf @ (-Ra[:, 1] + Ra[:, 2]) < 0 else hf; hr = -np.cross([0, 0, 1.], hf); org = np.array([pa[0], pa[1], pa[2] - heye])
    loc = np.stack([C[:, 0, None] + Gx, C[:, 1, None] + Gy], -1); P = org + loc[..., :1] * hf + loc[..., 1:] * hr; a, oa = samp(ia, P, pa, Ra, cam)
    if oa.sum() < 6: return None
    P, a, c = P[oa], a[oa], C[oa]; sh = SX.ravel()[:, None] * hf + SY.ravel()[:, None] * hr; b, ob = samp(ib, P[:, None] + sh[None, :, None], pb, Rb, cam)
    a = a - a.mean(-1, keepdims=True); b = b - b.mean(-1, keepdims=True); sa, sb = np.sqrt((a * a).mean(-1)), np.sqrt((b * b).mean(-1)); z = np.where(ob, np.einsum("pk,psk->ps", a, b) / a.shape[-1] / (sa[:, None] * sb + 1.5), 0)
    z = z.reshape(len(P), len(S), len(S)); z[sa < 1.5] = 0
    mx = z.reshape(len(P), -1).max(1); good = (mx > .6) & (mx - np.percentile(z.reshape(len(P), -1), 50, axis=1) > .3)
    if good.sum() < 5: return None
    v = np.clip((z[good] - (mx[good] - .15)[:, None, None]) / .15, 0, 1).sum(0); i, j = np.unravel_index(v.argmax(), v.shape)
    if i in (0, len(S) - 1) or j in (0, len(S) - 1): return None
    w = v[i-1:i+2, j-1:j+2]; d = np.arange(-1, 2) * .01; return S[i] + (w.sum(1) @ d) / w.sum(), S[j] + (w.sum(0) @ d) / w.sum(), good.sum(), v.max() / good.sum(), hf, hr
def run(n, heff, dt=.5, step=3):
    out = OUT / "datos" / f"lateral_{n}_{dt}.npy"
    if out.exists(): return np.load(out)
    d = OUT / "fisicas/sesiones" / n; cam = calib(d)[0]; m = [r for r in jl(d / "motor.jsonl") if r.get("k") == "p"]; mt = np.array([r["t"] for r in m]); hist = []; rows = []; k0 = 0
    with open(OUT / "sensores" / f"{n}.bin", "rb") as f:
        while len(h := f.read(24)) == 24:
            k, sz, t, _ = H.unpack(h); body = f.read(sz)
            if k != b"J" or len(body) < sz: continue
            j = min(int(np.searchsorted(mt, t - 2_000_000)), len(m) - 1); k0 += 1
            if not m[j]["valid"] or abs(mt[j] - t) > 2e7: hist = []; continue
            nl = struct.unpack_from("<I", body, 8)[0]; hist = [x for x in hist if t - x[0] < dt * 1e9 + 1e8 and x[2] == m[j]["e"]]
            cur = (prep(np.frombuffer(body, np.uint8, nl, 16)), np.array(m[j]["p"]), qmat(m[j]["q"])); R = cur[2]; pit = np.arccos(np.clip(abs((np.cross([0, 0, 1.], R[:, 0]) / np.linalg.norm(np.cross([0, 0, 1.], R[:, 0]))) @ R[:, 1]), 0, 1))
            if k0 % step == 0:
                c = next((x for x in hist if t - x[0] < dt * 1e9), None)
                if c is not None and t - c[0] > dt * .8e9:
                    pd = np.arcsin(np.clip(R[2, 1], -1, 1)); he = heff - .08 * np.sin(max(pd, 0)) - .19 * (1 - np.cos(pd)); r = pair(cur, c[1], cam, he)
                    if r:
                        yaw = lambda q: np.arctan2(q[1, 0], q[0, 0]); dp = cur[1] - c[1][1]
                        rows.append([t * 1e-9, np.degrees(pd), r[0], r[1], r[2], r[3], dp @ r[4], dp @ r[5], np.degrees(np.angle(np.exp(1j * (yaw(R) - yaw(c[1][2]))))), np.degrees(np.arcsin(R[2, 0]) - np.arcsin(c[1][2][2, 0])), (t - c[0]) * 1e-9])
            hist.append((t, cur, m[j]["e"]))
    a = np.array(rows); np.save(out, a); return a
if __name__ == "__main__":
    n, heff = sys.argv[1], float(sys.argv[2])
    for dt in (.5, 1.):
        a = run(n, heff, dt); print(f"dt={dt}: {len(a)} pares; adelante med {100*np.median(a[:,2]):+.2f} cm p90|·| {100*np.percentile(abs(a[:,2]),90):.1f}; derecha med {100*np.median(a[:,3]):+.2f} p90|·| {100*np.percentile(abs(a[:,3]),90):.1f}")
        X = np.c_[np.ones(len(a)), a[:, 6], a[:, 7], a[:, 8] / 10, a[:, 9] / 10]
        for c, nm in ((2, "adelante"), (3, "derecha")):
            w = np.ones(len(a))
            for _ in range(15): b = np.linalg.lstsq(X * w[:, None], a[:, c] * w, rcond=None)[0]; w = np.sqrt(1 / np.maximum(1, abs(a[:, c] - X @ b) / .01))
            print(f"  {nm}: const {100*b[0]:+.2f} cm | por m avanzado {100*b[1]:+.1f} | por m lateral {100*b[2]:+.1f} | por 10° de guiñada {100*b[3]:+.2f} | por 10° de ladeo {100*b[4]:+.2f} cm | resto p68 {100*np.percentile(abs(a[:,c]-X@b),68):.1f}")

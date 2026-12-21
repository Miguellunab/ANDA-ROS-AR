"""Líneas de la versión estable sobre la imagen real: verde = se mantiene, rojo = el estéreo la quitaría (hay algo delante o encima)."""
import sys, e40_suelo as S; from e40_suelo import *; from e2_estereo import proj
def vista(name, d, H_, cada, out, N=8):
    cams = calib(d); rec = rectif(cams); mt, mp, mq, me = motor(d); bm = cv2.StereoBM_create(48, 11); bm.setUniquenessRatio(12); bm.setTextureThreshold(8); bm.setSpeckleWindowSize(60); bm.setSpeckleRange(2); G = {}; dz = 0.; ep = None; T = []; (Rc, tc, K, k) = cams[0]; u_ = 0; tot = cut = 0
    for i, (t, L, R) in enumerate(frames(name, 3, ruta(d))):
        j = np.searchsorted(mt, t - 2_000_000)
        if j >= len(mt) or abs(mt[j] - t) > 2e7: continue
        if ep != me[j]: G = {}; ep = me[j]
        p, Rwi = mp[j], qmat(mq[j]); P, *_ = puntos(L, R, rec, bm); Pw = P @ Rwi.T + p; zf = np.median(mp[max(0, j - 2000):j + 1, 2]) - H_; h = Pw[:, 2] - zf; g = h[np.abs(h) < .35]
        if len(g) > 60: hh, e = np.histogram(g, 35, (-.35, .35)); hh = np.convolve(hh, np.ones(5), "same"); q = int(hh.argmax()); dz = .85 * dz + .15 * (e[q] + .01)
        h = h - dz; r = np.linalg.norm(Pw[:, :2] - p[:2], axis=1); c = np.floor(Pw[:, :2] / CELL).astype(int)
        for m, w in (((h > .25) & (h < 1.9) & (r < FAR) & (r > CERCA), 1), ((np.abs(h) < .12) & (r < FAR), -2)):
            cc, n = np.unique(c[m], axis=0, return_counts=True)
            for kk, q in zip(map(tuple, cc), n):
                if q >= NMIN: G[kk] = int(np.clip(G.get(kk, 0) + w, -4, 8))
        pit = np.degrees(np.arcsin(np.clip(Rwi[2, 1], -1, 1)))
        if pit < 42 or i < 60: continue
        f = -Rwi[:2, 1] + Rwi[:2, 2]; f /= np.linalg.norm(f); l = np.array([-f[1], f[0]]); D_ = corredor(G, p[:2], f) or 99.; s = np.arange(.4, 3.4, .33); tot += len(s); cut += (s > D_ - .1).sum(); u_ += 1
        if u_ % cada: continue
        im = cv2.cvtColor(L, cv2.COLOR_GRAY2BGR)
        for a in s:
            q = np.array([[*(p[:2] + a * f + b * l), zf + dz] for b in np.linspace(-.3, .3, 9)]); x, y, th = proj((q - p) @ Rwi @ Rc.T + tc, K, k)
            if (th < 1.3).all(): cv2.polylines(im, [np.stack([x, y], 1).astype(int)], False, (0, 0, 255) if a > D_ - .1 else (0, 255, 0), 4)
        cv2.putText(im, f"{name[5:24]} corte {D_:.1f} m", (6, 20), 0, .6, (0, 255, 255), 2); T.append(cv2.resize(im, (480, 360)))
        if len(T) == N: break
    print(name[:30], f"líneas que quitaría: {100*cut/max(1,tot):.0f}%"); n = len(T) // 2 * 2; cv2.imwrite(str(out), np.vstack([np.hstack(T[a:a + 2]) for a in range(0, min(n, 8), 2)]))
if __name__ == "__main__":
    A = {n[:19]: (n, d, H_) for n, d, H_ in [*lista(), *nuevas()]}; vista(*A["2026-12-16_14-41-58"], 24, OUTD / "l1.png"); vista(*A["2026-12-16_15-09-34"], 24, OUTD / "l2.png")

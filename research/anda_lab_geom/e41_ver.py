import sys, cv2, numpy as np
from e40_suelo import *
def vista(name, d, H_, quiero, out):
    rec = rectif(calib(d)); mt, mp, mq, me = motor(d); bm = cv2.StereoBM_create(48, 11); bm.setUniquenessRatio(12); bm.setTextureThreshold(8); bm.setSpeckleWindowSize(60); bm.setSpeckleRange(2); T = []
    Rr, c0, B, M = rec
    for i, (t, L, R) in enumerate(frames(name, 3)):
        if i not in quiero: continue
        j = np.searchsorted(mt, t - 2_000_000); p, Rwi = mp[j], qmat(mq[j]); P, im, dis = puntos(L, R, rec, bm); b = cv2.remap(R, M[1][0], M[1][1], 1)
        zf = np.median(mp[max(0, j - 2000):j + 1, 2]) - H_; v, u = np.mgrid[0:HH, 0:W]; Z = np.where(dis > 2, F * B / np.maximum(dis, .1), np.nan)
        Q = np.stack([(u - W / 2) / F * Z, (v - HH / 2) / F * Z, Z], -1) @ Rr + c0; Qw = Q @ Rwi.T + p; h = Qw[..., 2] - zf; r = np.linalg.norm(Qw[..., :2] - p[:2], axis=-1)
        c = cv2.cvtColor(im, cv2.COLOR_GRAY2BGR); o = c.copy(); o[(np.abs(h) < .12) & (r < FAR)] = (0, 200, 0); o[(h > .25) & (h < 1.9) & (r < FAR)] = (0, 0, 230); o[(h < -.12)] = (230, 120, 0)
        x = np.hstack([c, cv2.cvtColor(b, cv2.COLOR_GRAY2BGR), cv2.addWeighted(c, .5, o, .5, 0)]); cv2.putText(x, f"{name[11:30]} #{i} pitch {np.degrees(np.arcsin(Rwi[2,1])):.0f} cerca-suelo {np.nanmedian(h[(np.abs(h)<.3)]) if (np.abs(h)<.3).any() else 9:.2f}", (4, 14), 0, .45, (0, 255, 255), 1); T.append(x)
    cv2.imwrite(str(out), np.vstack(T))
if __name__ == "__main__":
    A = {n[:19]: (n, d, H_) for n, d, H_ in lista()}
    vista(*A["2026-12-15_14-26-31"], (150, 260, 400, 560), OUTD / "v1.png"); vista(*A["2026-12-14_15-49-38"], (150, 220, 300, 400), OUTD / "v2.png")

"""Comprobación visual: puntos del suelo marcados en un cuadro de L0 y reproyectados en otro tras andar ≥0,35 m, con el
suelo de d2ee535 (rojo) y con la postura (verde). El que sigue sobre la misma marca del piso es el correcto."""
import struct, sys, cv2, numpy as np
from banco import sessions, replay, jl, D, OUT
from e2_estereo import H, calib, proj, qmat
def main(sel, k0):
    s = sessions([sel])[0]; cam = calib(s.d)[0]; Rc, tc, K, kd = cam; m = [r for r in jl(s.d / "motor.jsonl") if r.get("k") == "p"]; mt = np.array([r["t"] for r in m]); F = []
    with open(OUT / "sensores" / f"{s.name}.bin", "rb") as f:
        while len(h := f.read(24)) == 24:
            k, sz, t, _ = H.unpack(h); b = f.read(sz)
            if k != b"J" or len(b) < sz: continue
            j = min(int(np.searchsorted(mt, t - 2_000_000)), len(m) - 1)
            if m[j]["valid"] and abs(mt[j] - t) < 2e7: F.append((t * 1e-9, np.frombuffer(b, np.uint8, struct.unpack_from("<I", b, 8)[0], 16), np.array(m[j]["p"]), qmat(m[j]["q"]), m[j]["e"]))
    hv = {}
    for n, v in {"antes": {}, "nuevo": dict(posture_comp_enabled=True)}.items():
        r = replay(s, v); hv[n] = (r["t"], np.array([x.current_height_above_floor_m or np.nan for x in r["st"]]))
    pit = np.array([np.degrees(np.arcsin(x[3][2, 1])) for x in F]); P = np.array([x[2] for x in F]); T = np.array([x[0] for x in F]); c = []
    for i in range(0, len(F) - 30, 10):
        for j in range(i + 4, min(i + 30, len(F))):
            if F[i][4] == F[j][4] and .35 < np.linalg.norm(P[j, :2] - P[i, :2]) < .5 and 45 < pit[i] < 80 and abs(pit[i] - pit[j]) < 6 and s.arm + 3 < T[i] < s.flat_end: c.append((i, j)); break
    print(s.name, len(c), "pares"); rows = []
    for i, j in [c[int(q * (len(c) - 1))] for q in k0]:
        A, B = F[i], F[j]; ims = [cv2.createCLAHE(3, (8, 8)).apply(cv2.imdecode(x[1], 0)) for x in (A, B)]; ims = [cv2.cvtColor(x, cv2.COLOR_GRAY2BGR) for x in ims]
        fw = B[2][:2] - A[2][:2]; fw /= np.linalg.norm(fw); side = np.array([-fw[1], fw[0]]); h0 = np.interp(A[0], *hv["nuevo"])
        for d in (.25, .55, .85):
            for u in (-.3, 0, .3):
                w = np.r_[A[2][:2] + d * fw + u * side, A[2][2] - h0]; ray = w - A[2]
                for n, col in (("antes", (60, 60, 255)), ("nuevo", (80, 230, 80))):
                    X = A[2] + ray * np.interp(A[0], *hv[n]) / h0
                    for im, f in zip(ims, (A, B)):
                        x, y, th = proj(((X[None] - f[2]) @ f[3]) @ Rc.T + tc, K, kd)
                        if th[0] < 1.3: cv2.drawMarker(im, (int(x[0]), int(y[0])), col, cv2.MARKER_CROSS if n == "nuevo" else cv2.MARKER_TILTED_CROSS, 14, 2)
        rows.append(np.hstack(ims))
    out = OUT / "datos" / f"visual_{s.hms}.png"; cv2.imwrite(str(out), np.vstack(rows)); print(out)
main(sys.argv[1], [.2, .7])

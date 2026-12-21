#!/usr/bin/env python3
"""L0->R0 a partir de grabaciones stream.h, con los intrínsecos ya medidos de cada cámara (corre en el PC/Mac, OpenCV).

  stereo_extrinsics.py SESION.stream [...] --left rig_left0.json --right rig_right0.json --out rig.json
                       [--prior perfil.json] [--baseline-m 0.141] [--every 0.5]

Dos métodos, según lo que se vea:
  charuco   tablero 5x7 de 25 mm (boards.py) visible a la vez en las dos cámaras: rotación y traslación MÉTRICAS.
  esencial  puntos naturales (SIFT + matriz esencial): rotación y dirección de la traslación. La escala NO se observa:
            sale de --baseline-m o del perfil --prior, y queda escrito como supuesto.
La salida es un rig.json que entiende rig_to_kalibr.py (x_R0 = R x_L0 + t)."""
import argparse
import json
import math
import struct
import sys
from pathlib import Path

import cv2 as cv
import numpy as np

HEADER = struct.Struct("<c3xIqq")


def frames(path, every):
    last = -1e18
    with open(path, "rb") as f:
        while len(raw := f.read(HEADER.size)) == HEADER.size:
            kind, size, t_ns, _ = HEADER.unpack(raw)
            if kind != b"F" or t_ns * 1e-9 - last < every:
                f.seek(size, 1)
                continue
            data = f.read(size)
            if len(data) < size:
                break
            w, h = struct.unpack_from("<II", data)
            last = t_ns * 1e-9
            img = np.frombuffer(data, np.uint8, 2 * w * h, 8)
            yield img[: w * h].reshape(h, w), img[w * h :].reshape(h, w)


def optics(path, name):
    o = json.loads(Path(path).read_text())["optics"][name]
    K = np.array(o["K"], float)
    D = np.array(o["D"], float).reshape(-1)[:4]
    return o, K, D


def normalized(points, K, D):
    return cv.fisheye.undistortPoints(points.reshape(-1, 1, 2).astype(np.float64), K, D).reshape(-1, 2)


def rotation_angle(A, B=np.eye(3)):
    return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(A @ B.T) - 1) / 2))))


def sampson_px(a, b, R, t, f):
    """Distancia de Sampson en píxeles equivalentes, sobre puntos normalizados."""
    tx = np.array([[0, -t[2], t[1]], [t[2], 0, -t[0]], [-t[1], t[0], 0]])
    E = tx @ R
    ha, hb = np.c_[a, np.ones(len(a))], np.c_[b, np.ones(len(b))]
    Ea, Etb = ha @ E.T, hb @ E
    num = np.sum(hb * Ea, axis=1)
    return f * np.abs(num) / np.sqrt(Ea[:, 0] ** 2 + Ea[:, 1] ** 2 + Etb[:, 0] ** 2 + Etb[:, 1] ** 2)


def main():
    cli = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    cli.add_argument("streams", nargs="+")
    cli.add_argument("--left", required=True)
    cli.add_argument("--right", required=True)
    cli.add_argument("--out", required=True)
    cli.add_argument("--prior", help="perfil {r,t} de referencia (p. ej. DroidDeck luma-ultra-640x480.json)")
    cli.add_argument("--baseline-m", type=float)
    cli.add_argument("--every", type=float, default=0.5)
    cli.add_argument("--square-mm", type=float, default=25.0)
    a = cli.parse_args()

    lo, KL, DL = optics(a.left, "left0")
    ro, KR, DR = optics(a.right, "right0")
    f = float(np.mean([KL[0, 0], KL[1, 1], KR[0, 0], KR[1, 1]]))
    prior = json.loads(Path(a.prior).read_text()) if a.prior else None

    board = cv.aruco.CharucoBoard((5, 7), a.square_mm / 1000, a.square_mm / 1000 * 0.7,
                                  cv.aruco.getPredefinedDictionary(cv.aruco.DICT_4X4_50))
    detector = cv.aruco.CharucoDetector(board)
    obj_all = board.getChessboardCorners()
    sift = cv.SIFT_create(nfeatures=2500, contrastThreshold=0.02)
    matcher = cv.BFMatcher(cv.NORM_L2)

    views, nat_a, nat_b, count = [], [], [], 0
    for path in a.streams:
        for left, right in frames(path, a.every):
            count += 1
            cl, il, _, _ = detector.detectBoard(left)
            cr, ir, _, _ = detector.detectBoard(right)
            if il is not None and ir is not None:
                common = sorted(set(il.ravel()) & set(ir.ravel()))
                if len(common) >= 8:
                    ml = {int(i): p[0] for i, p in zip(il.ravel(), cl)}
                    mr = {int(i): p[0] for i, p in zip(ir.ravel(), cr)}
                    views.append((obj_all[common].astype(np.float32),
                                  normalized(np.array([ml[i] for i in common]), KL, DL).astype(np.float32),
                                  normalized(np.array([mr[i] for i in common]), KR, DR).astype(np.float32)))
            kl, dl = sift.detectAndCompute(left, None)
            kr, dr = sift.detectAndCompute(right, None)
            if dl is None or dr is None or len(dl) < 8 or len(dr) < 8:
                continue
            back = {m.queryIdx: m.trainIdx for m in matcher.match(dr, dl)}
            good = [m for m, n in matcher.knnMatch(dl, dr, k=2)
                    if m.distance < 0.75 * n.distance and back.get(m.trainIdx) == m.queryIdx]
            if good:
                nat_a.append(normalized(np.float32([kl[m.queryIdx].pt for m in good]), KL, DL))
                nat_b.append(normalized(np.float32([kr[m.trainIdx].pt for m in good]), KR, DR))

    report = {"frames_used": count, "charuco_views": len(views)}
    R = t = None
    if len(views) >= 6:
        I = np.eye(3) * f
        I[2, 2] = 1
        obj = [v[0] for v in views]
        left_px = [(v[1] * f).reshape(-1, 1, 2) for v in views]
        right_px = [(v[2] * f).reshape(-1, 1, 2) for v in views]
        # Coordenadas ya sin distorsión, escaladas por f: intrínseco fijo diag(f, f, 1).
        out = cv.stereoCalibrate(obj, left_px, right_px, I.copy(), np.zeros(5), I.copy(), np.zeros(5),
                                 lo["size_px"], flags=cv.CALIB_FIX_INTRINSIC,
                                 criteria=(cv.TERM_CRITERIA_COUNT + cv.TERM_CRITERIA_EPS, 100, 1e-7))
        rms, R, t = out[0], out[5], out[6].reshape(3)
        report.update(method="charuco", stereo_rms_px=float(rms), baseline_m=float(np.linalg.norm(t)),
                      scale="métrica, del tablero")

    if nat_a:
        pa, pb = np.vstack(nat_a), np.vstack(nat_b)
        report["natural_matches"] = len(pa)
        cv.setRNGSeed(1)
        E, mask = cv.findEssentialMat(pa, pb, np.eye(3), cv.USAC_MAGSAC, 0.9999, 1.0 / f)
        if E is not None:
            E = E[:3]
            _, Re, te, _ = cv.recoverPose(E, pa, pb, np.eye(3), mask=mask.copy())
            te = te.reshape(3)
            inl = mask.ravel() > 0
            report["essential"] = {"inliers": int(inl.sum()), "sampson_median_px": float(np.median(sampson_px(pa[inl], pb[inl], Re, te, f))),
                                   "rotation_deg": rotation_angle(Re), "t_dir": [round(float(x), 4) for x in te]}
            if R is None:
                length = a.baseline_m or (float(np.linalg.norm(prior["t"])) if prior else None)
                if not length:
                    sys.exit("sin tablero: falta la escala (--baseline-m o --prior)")
                R, t = Re, te * length
                report.update(method="esencial", baseline_m=length,
                              scale="SUPUESTA: " + ("--baseline-m" if a.baseline_m else "perfil de referencia"))
        if R is not None:
            res = sampson_px(pa, pb, R, t / np.linalg.norm(t), f)
            report["chosen_sampson_px"] = {"median": float(np.median(res)), "inliers_2px_pct": float(100 * np.mean(res < 2))}
    if R is None:
        sys.exit(f"no hay datos suficientes: {report}")

    if prior:
        Rp, tp = np.array(prior["r"], float).reshape(3, 3), np.array(prior["t"], float)
        report["vs_prior"] = {"rotation_diff_deg": rotation_angle(R, Rp),
                              "t_dir_diff_deg": math.degrees(math.acos(max(-1, min(1, float(t @ tp / np.linalg.norm(t) / np.linalg.norm(tp)))))),
                              "prior_baseline_m": float(np.linalg.norm(tp))}
        if nat_a:
            res = sampson_px(pa, pb, Rp, tp / np.linalg.norm(tp), f)
            report["vs_prior"]["prior_sampson_median_px"] = float(np.median(res))

    rig = {"optics": {"left0": lo, "right0": ro},
           "transforms": {"left0_a_right0": {"R": R.tolist(), "t_m": [float(x) for x in t]}},
           "extrinsics_report": report,
           "sources": {"left0": str(Path(a.left).resolve()), "right0": str(Path(a.right).resolve()),
                       "streams": [str(Path(s).resolve()) for s in a.streams]}}
    Path(a.out).write_text(json.dumps(rig, indent=1, ensure_ascii=False))
    print(json.dumps(report, indent=1, ensure_ascii=False))


if __name__ == "__main__":
    main()

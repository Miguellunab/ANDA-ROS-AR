#!/usr/bin/env python3
"""Calibración pinhole y rectificación USB→CSI con resoluciones nativas independientes."""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np


def write_json(path, content):
    with path.open("x") as stream:
        json.dump(content, stream, indent=2, allow_nan=False)
        stream.write("\n")


def load_capture(directory):
    data = json.loads((directory / "capture.json").read_text())
    if data["schema"] != 1:
        raise ValueError(f"Esquema de captura desconocido en {directory}")
    return data


def mode(camera):
    keys = ("device", "camera", "size", "fourcc", "sensor", "output", "requested_fps")
    result = {key: camera[key] for key in keys if key in camera}
    controls = camera.get("requested_controls")
    if isinstance(controls, str):
        result["usb_focus_controls"] = sorted(item for item in controls.split(",") if "focus" in item)
    lens = controls.get("LensPosition") if isinstance(controls, dict) else None
    if lens is not None:
        result["csi_lens_position"] = lens
    return result


def read_image(directory, name, size):
    path = directory / name
    image = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
    if image is None or image.shape[1::-1] != tuple(size):
        raise ValueError(f"Imagen ausente o de resolución inesperada: {path}")
    return image


def corners(directory, name, size, pattern):
    image = read_image(directory, name, size)
    found, points = cv2.findChessboardCornersSB(image, pattern)
    if not found:
        print(f"Tablero no detectado: {directory / name}")
        return None
    return points


def board(pattern, square_m):
    grid = np.zeros((pattern[0] * pattern[1], 3), np.float32)
    grid[:, :2] = np.mgrid[:pattern[0], :pattern[1]].T.reshape(-1, 2) * square_m
    return grid


def require_views(points):
    if len(points) < 10:
        raise ValueError(f"Solo {len(points)} vistas útiles. Se requieren al menos 10 poses distintas.")
    centers = np.array([view.reshape(-1, 2).mean(axis=0) for view in points])
    if len(np.unique(np.round(centers / 8), axis=0)) < 6:
        raise ValueError("Distribución insuficiente de centros del tablero en el encuadre")


def ros_yaml(path, name, size, K, D):
    def matrix(key, rows, cols, data):
        values = ", ".join(str(float(value)) for value in np.asarray(data).ravel())
        return f"{key}:\n  rows: {rows}\n  cols: {cols}\n  data: [{values}]\n"

    w, h = size
    content = f"image_width: {w}\nimage_height: {h}\ncamera_name: {json.dumps(name)}\n"
    content += "distortion_model: plumb_bob\n"
    content += matrix("camera_matrix", 3, 3, K)
    content += matrix("distortion_coefficients", 1, D.size, D)
    content += matrix("rectification_matrix", 3, 3, np.eye(3))
    content += matrix("projection_matrix", 3, 4, np.column_stack((K, np.zeros(3))))
    with path.open("x") as stream:
        stream.write(content)


def mono(args, pattern, grid):
    points, used = [], []
    selected = None
    for directory in args.sessions:
        camera = load_capture(directory)["cameras"][args.side]
        if selected is None:
            selected = mode(camera)
        if mode(camera) != selected:
            raise ValueError(f"Modo o cámara diferente en {directory}")
        for name in camera["images"]:
            coords = corners(directory, name, selected["size"], pattern)
            if coords is not None:
                points.append(coords)
                used.append(str(directory / name))
                break

    require_views(points)
    size = tuple(selected["size"])
    rms, K, D, rotations, translations = cv2.calibrateCamera([grid] * len(points), points, size, None, None)
    samples = []
    for name, observed, r, t in zip(used, points, rotations, translations):
        projected, _ = cv2.projectPoints(grid, r, t, K, D)
        error = np.sqrt(np.mean(np.sum((observed - projected) ** 2, axis=-1)))
        samples.append({"image": name, "rms_px": float(error)})
    args.out.mkdir(parents=True, exist_ok=False)
    write_json(args.out / "intrinsics.json", {
        "schema": 1, "side": args.side, "camera_mode": selected, "model": "pinhole/plumb_bob",
        "K": K.tolist(), "D": D.ravel().tolist(), "rms_native_px": float(rms), "views": samples,
    })
    ros_yaml(args.out / "camera.yaml", args.side, size, K, D)
    print(f"{args.side}: {rms:.3f} px RMS ({len(points)} vistas), {args.out}")


def board_pose(grid, image_points, K, D):
    ok, rvec, tvec = cv2.solvePnP(grid, image_points, K, D)
    if not ok:
        raise ValueError("No se pudo estimar la pose del tablero")
    return cv2.Rodrigues(rvec)[0], tvec.ravel()


def orient_pairs(grid, pts_a, pts_b, Ka, Da, Kb, Db):
    # El tablero rectangular puede detectarse invertido 180°. La pose relativa de
    # ambas cámaras debe ser consistente a través de vistas con inclinaciones variadas.
    hypotheses = []
    for a, b in zip(pts_a, pts_b):
        ra, ta = board_pose(grid, a, Ka, Da)
        options = []
        for order in (b, b[::-1].copy()):
            rb, tb = board_pose(grid, order, Kb, Db)
            r = rb @ ra.T
            options.append((r, tb - r @ ta, order))
        hypotheses.append(options)

    def error(a, b):
        return np.linalg.norm(a[0] - b[0]) + np.linalg.norm(a[1] - b[1]) / .15

    anchor = min(
        (option for options in hypotheses for option in options),
        key=lambda candidate: np.median([min(error(candidate, item) for item in row) for row in hypotheses]),
    )
    return [min(row, key=lambda item: error(anchor, item))[2] for row in hypotheses]


def scale(size, canvas):
    return np.diag([canvas[0] / size[0], canvas[1] / size[1], 1.])


def stereo(args, pattern, grid):
    intrinsics = [json.loads(path.read_text()) for path in (args.usb_intrinsics, args.csi_intrinsics)]
    sides = ("usb", "csi")
    for side, item in zip(sides, intrinsics):
        if item["side"] != side or item["schema"] != 1 or item["model"] != "pinhole/plumb_bob":
            raise ValueError(f"Intrínsecos incompatibles para {side}")
    a, b = intrinsics
    Ka, Da, Kb, Db = (np.array(x, dtype=np.float64) for x in (a["K"], a["D"], b["K"], b["D"]))
    sizes = [tuple(item["camera_mode"]["size"]) for item in intrinsics]
    usb, csi, used = [], [], []
    for directory in args.sessions:
        capture = load_capture(directory)
        for side, item in zip(sides, intrinsics):
            if mode(capture["cameras"][side]) != item["camera_mode"]:
                raise ValueError(f"Modo y calibración {side} no coinciden en {directory}")
        for pair in capture["pairs"]:
            pa, pb = [corners(directory, pair[side], size, pattern) for side, size in zip(sides, sizes)]
            if pa is not None and pb is not None:
                usb.append(pa)
                csi.append(pb)
                used.append(str(directory))
                break

    require_views(usb)
    require_views(csi)
    csi = orient_pairs(grid, usb, csi, Ka, Da, Kb, Db)
    canvas = tuple(args.canvas)
    sa, sb = [scale(size, canvas) for size in sizes]
    us = [p * np.diag(sa)[:2].astype(np.float32) for p in usb]
    cs = [p * np.diag(sb)[:2].astype(np.float32) for p in csi]
    rms, _, _, _, _, R, T, _, _ = cv2.stereoCalibrate(
        [grid] * len(us), us, cs, sa @ Ka, Da, sb @ Kb, Db, canvas, flags=cv2.CALIB_FIX_INTRINSIC,
    )
    baseline = float(np.linalg.norm(T))
    if not np.isfinite(T).all() or not np.isfinite(rms) or baseline < 0.001 or rms > args.max_rms_px:
        raise ValueError(f"Calibración inválida. Baseline={baseline:.4f} m, RMS={rms:.3f} px")
    Ra, Rb, Pa, Pb, Q, *rois = cv2.stereoRectify(
        sa @ Ka, Da, sb @ Kb, Db, canvas, R, T, flags=cv2.CALIB_ZERO_DISPARITY,
        alpha=0, newImageSize=canvas,
    )
    if abs(Pb[0, 3]) < 1e-9 or abs(Pb[1, 3]) > 1e-9:
        raise ValueError("La evaluación offline requiere una línea base predominantemente horizontal")

    view_metrics = []
    for directory, ua, cb in zip(used, usb, csi):
        p = cv2.undistortPoints(ua, Ka, Da, R=Ra, P=Pa)
        q = cv2.undistortPoints(cb, Kb, Db, R=Rb, P=Pb)
        view_metrics.append({"session": directory,
                             "vertical_error_p95_px": float(np.percentile(abs(p[:, 0, 1] - q[:, 0, 1]), 95))})
    if max(sample["vertical_error_p95_px"] for sample in view_metrics) > args.max_vertical_px:
        raise ValueError("Error epipolar excesivo. Repite vistas con tablero fijo y revisa enfoque, RMS y modos")
    write_json(args.out, {
        "schema": 1, "model": "pinhole/plumb_bob", "canvas": canvas,
        "frame_convention": "X right, Y down, Z forward; X_csi = R_csi_from_usb X_usb + T_csi_from_usb_m",
        "R_csi_from_usb": R.tolist(), "T_csi_from_usb_m": T.ravel().tolist(),
        "baseline_m": baseline, "stereo_rms_canvas_px": float(rms), "views": view_metrics,
        "Q": Q.tolist(), "cameras": {
            side: {"camera_mode": i["camera_mode"], "K": i["K"], "D": i["D"],
                   "R_rect": r.tolist(), "P_rect": p.tolist(), "roi": roi}
            for side, i, r, p, roi in zip(sides, intrinsics, (Ra, Rb), (Pa, Pb), rois)
        },
    })
    print(f"RMS {rms:.3f} px en el lienzo, baseline {baseline:.4f} m, {args.out}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--board", required=True, type=lambda s: tuple(map(int, s.split("x"))))
    common.add_argument("--square-m", required=True, type=float)
    common.add_argument("--out", required=True, type=Path)
    common.add_argument("sessions", nargs="+", type=Path)
    commands = parser.add_subparsers(dest="operation", required=True)
    single = commands.add_parser("mono", parents=[common])
    single.add_argument("--side", choices=("usb", "csi"), required=True)
    pair = commands.add_parser("stereo", parents=[common])
    pair.add_argument("--usb-intrinsics", type=Path, required=True)
    pair.add_argument("--csi-intrinsics", type=Path, required=True)
    pair.add_argument("--canvas", default=(640, 480), type=lambda s: tuple(map(int, s.split("x"))))
    pair.add_argument("--max-rms-px", default=1.5, type=float)
    pair.add_argument("--max-vertical-px", default=2.0, type=float)
    args = parser.parse_args()
    pattern = args.board
    if len(pattern) != 2 or min(pattern) < 3 or pattern[0] == pattern[1] or not 0 < args.square_m < 1:
        parser.error("Usa un tablero rectangular, esquinas internas columnasxfilas y lado medido en metros")
    if args.operation == "stereo":
        if len(args.canvas) != 2 or min(args.canvas) < 128:
            parser.error("Tamaño de lienzo inválido")
        if not (0 < args.max_rms_px <= 5 and 0 < args.max_vertical_px <= 5):
            parser.error("Umbrales de calibración fuera del intervalo permitido (0,5] px")
    operation = mono if args.operation == "mono" else stereo
    operation(args, pattern, board(pattern, args.square_m))


if __name__ == "__main__":
    main()

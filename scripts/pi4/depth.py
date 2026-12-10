#!/usr/bin/env python3
"""Rectificación y disparidad offline a partir de un par con escena inmóvil."""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from calibrate import load_capture, mode, read_image, write_json


def rectify(image, calibration, canvas):
    K, D, R, P = [np.array(calibration[key], dtype=np.float64) for key in ("K", "D", "R_rect", "P_rect")]
    maps = cv2.initUndistortRectifyMap(K, D, R, P, canvas, cv2.CV_32FC1)
    rectified = cv2.remap(image, *maps, cv2.INTER_LINEAR)
    height, width = image.shape
    x, y = maps
    valid = (x >= 0) & (x < width - 1) & (y >= 0) & (y < height - 1)
    return rectified, valid


def match(left, right, maximum):
    matcher = cv2.StereoSGBM_create(
        minDisparity=0, numDisparities=maximum, blockSize=5,
        P1=8 * 5**2, P2=32 * 5**2, uniquenessRatio=12, speckleWindowSize=75, speckleRange=2,
    )
    return matcher.compute(left, right).astype(np.float32) / 16


def disparity(left, right, support_left, support_right, maximum):
    da = match(left, right, maximum)
    db = np.fliplr(match(np.fliplr(right), np.fliplr(left), maximum))
    y, x = np.indices(da.shape)
    x2 = np.rint(x - da).astype(int)
    bounded_x = np.clip(x2, 0, da.shape[1] - 1)
    lr = np.abs(da - db[y, bounded_x])
    valid = (da > 0) & support_left & (x2 >= 0) & support_right[y, bounded_x] & (lr <= 1)
    return np.where(valid, da, np.nan).astype(np.float32), valid


def save_image(path, image):
    if not cv2.imwrite(str(path), image):
        raise OSError(f"No se pudo guardar {path}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--calibration", type=Path, required=True)
    parser.add_argument("--session", type=Path, required=True)
    parser.add_argument("--pair", type=int, default=0)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--static-scene", action="store_true", required=True)
    parser.add_argument("--rectify-only", action="store_true")
    parser.add_argument("--num-disparities", type=int, default=64)
    parser.add_argument("--max-rx-ms", type=float, default=80)
    args = parser.parse_args()
    if not 0 < args.max_rx_ms <= 500:
        parser.error("Tolerancia de recepción fuera de (0, 500] ms")
    cal = json.loads(args.calibration.read_text())
    if cal["schema"] != 1 or cal["model"] != "pinhole/plumb_bob":
        parser.error("Calibración de esquema o modelo incompatible")
    capture = load_capture(args.session)
    if not 0 <= args.pair < len(capture["pairs"]):
        parser.error("Par ausente en capture.json")
    pair = capture["pairs"][args.pair]
    if abs(pair["csi_minus_usb_rx_ms"]) > args.max_rx_ms:
        parser.error("Se excedió la tolerancia de recepción del par")
    canvas = tuple(cal["canvas"])
    rectified, valid_regions = [], []
    for side in ("usb", "csi"):
        camera = capture["cameras"][side]
        if mode(camera) != cal["cameras"][side]["camera_mode"]:
            parser.error(f"Modo de captura distinto de la calibración de {side}")
        img = read_image(args.session, pair[side], camera["size"])
        rect, valid = rectify(img, cal["cameras"][side], canvas)
        rectified.append(rect)
        valid_regions.append(valid)

    if not args.rectify_only and (args.num_disparities % 16 or not 0 < args.num_disparities < canvas[0] // 2):
        parser.error("num-disparities debe ser múltiplo positivo de 16 y menor que medio lienzo")
    args.out.mkdir(parents=True, exist_ok=False)
    for side, img in zip(("usb", "csi"), rectified):
        save_image(args.out / f"{side}-rectified.png", img)
    report = {
        "schema": 1, "pair": pair, "static_scene_operator_confirmed": True, "exposure_sync_validated": False,
        "frame": "usb_optical_rectified", "units": "m", "calibration": str(args.calibration),
    }
    if not args.rectify_only:
        sign = int(np.sign(-cal["cameras"]["csi"]["P_rect"][0][3]))
        if sign == 0:
            raise ValueError("La calibración carece de línea base horizontal")
        if sign < 0:
            d, valid = disparity(
                *(np.fliplr(array) for array in (*rectified, *valid_regions)), args.num_disparities,
            )
            d, valid = -np.fliplr(d), np.fliplr(valid).copy()
        else:
            d, valid = disparity(*rectified, *valid_regions, args.num_disparities)
        xyz = cv2.reprojectImageTo3D(np.where(valid, d, 0), np.array(cal["Q"], dtype=np.float64))
        z = xyz[:, :, 2]
        valid &= np.isfinite(z) & (z > 0)
        z = np.where(valid, z, np.nan)
        d[~valid] = np.nan
        np.savez_compressed(args.out / "depth.npz", depth_m=z, disparity_px=d, valid=valid)
        save_image(args.out / "valid.png", valid.astype(np.uint8) * 255)
        report.update(
            valid_fraction=float(np.mean(valid)), median_depth_m=float(np.median(z[valid])) if valid.any() else None,
            left_right_max_error_px=1, num_disparities=args.num_disparities,
        )
    write_json(args.out / "quality.json", report)
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()

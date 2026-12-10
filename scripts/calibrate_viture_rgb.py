#!/usr/bin/env python3
"""Calibración intrínseca de la cámara RGB frontal VITURE con tablero de ajedrez."""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import List

import cv2
import numpy as np
import yaml


def collect_images(images_dir: Path | None, session_dir: Path | None) -> List[Path]:
    src = images_dir if images_dir is not None else (session_dir / "rgb" if session_dir is not None else None)
    if src is None or not src.is_dir():
        raise FileNotFoundError(f"Carpeta de imágenes no encontrada: {src}")
    files = sorted([p for p in src.iterdir() if p.suffix.lower() in {".jpg", ".jpeg", ".png"}])
    if not files:
        raise RuntimeError(f"No se encontraron imágenes en {src}")
    return files


def main(argv: List[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Calibra K y D de la cámara RGB frontal con tablero de ajedrez.")
    src_grp = parser.add_mutually_exclusive_group(required=True)
    src_grp.add_argument("--session", type=Path, help="Sesión grabada con rgb/frame_*.jpg")
    src_grp.add_argument("--images", type=Path, help="Carpeta con capturas del tablero")
    parser.add_argument("--cols", type=int, default=9, help="Esquinas internas horizontales (defecto 9)")
    parser.add_argument("--rows", type=int, default=6, help="Esquinas internas verticales (defecto 6)")
    parser.add_argument("--square-mm", type=float, default=25.0, help="Tamaño del cuadro en mm (defecto 25.0)")
    parser.add_argument("--stride", type=int, default=2, help="Evaluar 1 de cada N fotogramas")
    parser.add_argument(
        "--out-yaml",
        type=Path,
        default=Path("/Volumes/HumanDev/ANDA-ROS-AR/config/v030/viture_calibration.yaml"),
    )
    args = parser.parse_args(argv)

    files = collect_images(args.images, args.session)[:: max(1, args.stride)]
    pattern = (args.cols, args.rows)
    objp = np.zeros((args.cols * args.rows, 3), np.float32)
    objp[:, :2] = np.mgrid[0 : args.cols, 0 : args.rows].T.reshape(-1, 2) * (args.square_mm / 1000.0)

    objpoints = []
    imgpoints = []
    img_size = None
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)

    for p in files:
        img = cv2.imread(str(p), cv2.IMREAD_COLOR)
        if img is None:
            continue
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        if img_size is None:
            img_size = (gray.shape[1], gray.shape[0])
        found, corners = cv2.findChessboardCorners(
            gray, pattern, cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
        )
        if found:
            refined = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
            objpoints.append(objp)
            imgpoints.append(refined)

    print(f"Detecciones válidas: {len(objpoints)} / {len(files)} imágenes evaluadas")
    if len(objpoints) < 8 or img_size is None:
        print("ERROR: Se requieren al menos 8 vistas válidas del tablero para calibrar K y D.")
        return 1

    rms, K, D, _, _ = cv2.calibrateCamera(objpoints, imgpoints, img_size, None, None)
    hfov_deg = float(np.degrees(2.0 * np.arctan(img_size[0] / (2.0 * K[0, 0]))))
    print(f"Calibración completada: RMS={rms:.3f} px | size={img_size[0]}x{img_size[1]} | HFOV={hfov_deg:.2f} deg")
    print("K =\n", K)
    print("D =", D.ravel())

    data = yaml.safe_load(args.out_yaml.read_text(encoding="utf-8")) if args.out_yaml.is_file() else {}
    data.setdefault("rgb_camera", {})
    data["rgb_camera"]["calibrated"] = True
    data["rgb_camera"]["calibration_note"] = f"Calibrado con tablero {args.cols}x{args.rows} ({len(objpoints)} vistas, RMS={rms:.3f}px)"
    data["rgb_camera"]["image_width"] = int(img_size[0])
    data["rgb_camera"]["image_height"] = int(img_size[1])
    data["rgb_camera"]["nominal_hfov_deg"] = round(hfov_deg, 2)
    data["rgb_camera"]["camera_matrix"] = [[round(float(v), 6) for v in row] for row in K]
    data["rgb_camera"]["distortion_coefficients"] = [round(float(v), 8) for v in D.ravel()]
    args.out_yaml.write_text(yaml.safe_dump(data, sort_keys=False, allow_unicode=True), encoding="utf-8")
    print(f"Guardado en {args.out_yaml}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

#!/usr/bin/env python3
"""Captura de banco USB/CSI en Raspberry Pi OS, con tiempos de procedencia explícita."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack, contextmanager
import csv
import json
import math
from pathlib import Path
import time
import subprocess

import cv2
import numpy as np


@contextmanager
def usb_camera(args):
    cap = cv2.VideoCapture(args.usb_device, cv2.CAP_V4L2)
    try:
        if not cap.isOpened():
            raise ValueError(f"No se abrió {args.usb_device} con V4L2")
        w, h = args.usb_size
        for prop, value in (
            (cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*args.usb_fourcc)),
            (cv2.CAP_PROP_FRAME_WIDTH, w),
            (cv2.CAP_PROP_FRAME_HEIGHT, h),
            (cv2.CAP_PROP_FPS, args.usb_fps),
        ):
            if not cap.set(prop, value):
                raise ValueError(f"V4L2 rechazó la propiedad {prop}={value}")
        fourcc = int(cap.get(cv2.CAP_PROP_FOURCC))
        actual = {
            "device": args.usb_device,
            "reported_fps": cap.get(cv2.CAP_PROP_FPS),
            "fourcc": "".join(chr(fourcc >> shift & 255) for shift in (0, 8, 16, 24)),
        }
        if actual["fourcc"] != args.usb_fourcc:
            raise ValueError(f"V4L2 negoció el formato {actual['fourcc']!r}")
        if not math.isfinite(actual["reported_fps"]) or abs(actual["reported_fps"] - args.usb_fps) > 0.5:
            raise ValueError(f"V4L2 negoció {actual['reported_fps']} FPS")

        control_cmd = ["v4l2-ctl", "--device", args.usb_device]
        actual["requested_controls"] = args.usb_controls
        if args.usb_controls:
            subprocess.run([*control_cmd, "--set-ctrl", args.usb_controls], check=True)

        def read():
            ok, image = cap.read()
            received_ns = time.monotonic_ns()
            if not ok:
                raise RuntimeError("V4L2 no entregó un cuadro")
            return received_ns, image, {}

        yield read, actual
        actual["controls_end"] = subprocess.check_output([*control_cmd, "--list-ctrls"], text=True).strip()
    finally:
        cap.release()


@contextmanager
def csi_camera(args):
    from picamera2 import Picamera2
    cameras = Picamera2.global_camera_info()
    camera = Picamera2(args.csi_index)
    try:
        controls = {"FrameRate": args.csi_fps}
        if args.csi_exposure_us is not None:
            controls.update(AeEnable=False, ExposureTime=args.csi_exposure_us, AnalogueGain=args.csi_gain)
        if args.csi_lens_position is not None:
            from libcamera import controls as libcamera_controls
            controls.update(AfMode=libcamera_controls.AfModeEnum.Manual, LensPosition=args.csi_lens_position)
        config = camera.create_video_configuration(
            main={"size": args.csi_size, "format": "RGB888"}, controls=controls, queue=False,
        )
        camera.configure(config)
        camera.start()

        def read():
            request = camera.capture_request()
            received_ns = time.monotonic_ns()
            try:
                metadata = request.get_metadata()
                timings = {key: metadata.get(key) for key in ("SensorTimestamp", "ExposureTime", "FrameDuration", "AnalogueGain", "LensPosition")}
                return received_ns, request.make_array("main"), timings
            finally:
                request.release()

        active = camera.camera_configuration()
        actual = {
            "camera": cameras[args.csi_index], "output": active["main"],
            "sensor": active.get("sensor"), "requested_controls": {
                key: int(value) if key == "AfMode" else value for key, value in controls.items()
            },
        }
        yield read, actual
    finally:
        camera.close()


def parse_values(raw, count, separator):
    try:
        values = tuple(map(int, raw.split(separator)))
    except ValueError as exc:
        raise argparse.ArgumentTypeError(raw) from exc
    if len(values) != count or min(values) < 0:
        raise argparse.ArgumentTypeError(raw)
    return values


def run_stream(reader, size, roi, start_ns, end_ns, save_ns, shots):
    rows, images = [], []
    next_save = start_ns
    while time.monotonic_ns() < end_ns:
        received_ns, image, metadata = reader()
        if received_ns < start_ns:
            continue
        if received_ns >= end_ns:
            break
        if image.shape[:2] != size[::-1]:
            raise ValueError(f"Resolución negociada {image.shape[1::-1]}, solicitada {size}")
        level = None
        if roi is not None:
            x, y, w, h = roi
            level = float(np.mean(image[y:y + h, x:x + w]))
        row = {"seq": len(rows), "host_rx_ns": received_ns, "roi_mean": level, "image": "", **metadata}
        rows.append(row)
        if len(images) < shots and received_ns >= next_save:
            images.append((row, image))
            next_save += save_ns
    if not rows:
        raise RuntimeError("No se recibieron cuadros dentro de la ventana de prueba")
    return rows, images


def pair_samples(left, right, tolerance_ms):
    """Candidatos uno a uno por proximidad de recepción, solo para escenas estáticas."""
    candidates = []
    for a, _ in left:
        for b, _ in right:
            delta = (b["host_rx_ns"] - a["host_rx_ns"]) * 1e-6
            if abs(delta) <= tolerance_ms:
                candidates.append((abs(delta), a["seq"], b["seq"], delta))
    left_names = {row["seq"]: row["image"] for row, _ in left}
    right_names = {row["seq"]: row["image"] for row, _ in right}
    paired, used_left, used_right = [], set(), set()
    for _, a, b, delta in sorted(candidates):
        if a in used_left or b in used_right:
            continue
        used_left.add(a)
        used_right.add(b)
        paired.append({"usb": left_names[a], "csi": right_names[b], "csi_minus_usb_rx_ms": delta})
    return paired


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--usb-device")
    parser.add_argument("--usb-size", type=lambda s: parse_values(s, 2, "x"), default=(640, 480))
    parser.add_argument("--usb-fps", type=float, default=15)
    parser.add_argument("--usb-fourcc", choices=("YUYV", "MJPG"), default="YUYV")
    parser.add_argument("--usb-controls", help="Controles v4l2-ctl nombre=valor separados por comas")
    parser.add_argument("--usb-roi", type=lambda s: parse_values(s, 4, ","))
    parser.add_argument("--csi-index", type=int)
    parser.add_argument("--csi-size", type=lambda s: parse_values(s, 2, "x"), default=(640, 480))
    parser.add_argument("--csi-fps", type=float, default=15)
    parser.add_argument("--csi-exposure-us", type=int)
    parser.add_argument("--csi-gain", type=float, default=1)
    parser.add_argument("--csi-lens-position", type=float)
    parser.add_argument("--csi-roi", type=lambda s: parse_values(s, 4, ","))
    parser.add_argument("--seconds", type=float, default=5)
    parser.add_argument("--shots", type=int, default=3, help="Imágenes PNG máximas por cámara; 0 guarda solo CSV")
    parser.add_argument("--save-every", type=float, default=1)
    parser.add_argument("--pair-ms", type=float, default=80)
    args = parser.parse_args()
    if args.usb_device is None and args.csi_index is None:
        parser.error("Selecciona --usb-device, --csi-index o ambos")
    if not (0 < args.seconds <= 30 and 0 <= args.shots <= 24
            and 0 < args.save_every <= 30 and 0 < args.pair_ms <= 500):
        parser.error("Límites de banco: 30 s, 24 PNG por cámara y 500 ms de tolerancia de recepción")
    if args.shots * sum(math.prod(size) for size in (args.usb_size, args.csi_size)) * 3 > 192 * 1024**2:
        parser.error("Reduce la resolución o el número de PNG para acotar la RAM")
    for s, fps, roi in ((args.usb_size, args.usb_fps, args.usb_roi), (args.csi_size, args.csi_fps, args.csi_roi)):
        if min(s) <= 0 or not (math.isfinite(fps) and fps > 0):
            parser.error("Resolución y frecuencia deben ser positivas")
        if roi is not None:
            x, y, w, h = roi
            if not (w and h and x + w <= s[0] and y + h <= s[1]):
                parser.error("ROI fuera de la imagen; usa x,y,ancho,alto")
    if args.csi_index is not None and args.csi_index < 0:
        parser.error("El índice CSI debe ser no negativo")
    if args.csi_lens_position is not None and not (math.isfinite(args.csi_lens_position) and args.csi_lens_position >= 0):
        parser.error("LensPosition debe ser no negativa y finita")
    if args.csi_exposure_us is not None and not (
        0 < args.csi_exposure_us <= 1e6 / args.csi_fps and math.isfinite(args.csi_gain) and args.csi_gain > 0
    ):
        parser.error("Exposición CSI fuera del período o ganancia inválida")

    args.out.mkdir(parents=True, exist_ok=False)
    saved = {}
    manifest = {
        "schema": 1, "clock": "host CLOCK_MONOTONIC at application delivery",
        "sensor_timestamp": "CSI metadata only, raw; not paired against USB",
        "cameras": {}, "pairs": [],
    }
    with ExitStack() as stack:
        devices = {}
        if args.usb_device is not None:
            devices["usb"] = stack.enter_context(usb_camera(args))
        if args.csi_index is not None:
            devices["csi"] = stack.enter_context(csi_camera(args))
        pool = stack.enter_context(ThreadPoolExecutor(max_workers=len(devices)))
        start = time.monotonic_ns() + 1_500_000_000
        end = start + int(args.seconds * 1e9)
        futures = {
            name: pool.submit(run_stream, reader, getattr(args, name + "_size"), getattr(args, name + "_roi"),
                              start, end, int(args.save_every * 1e9), args.shots)
            for name, (reader, _) in devices.items()
        }
        for name, future in futures.items():
            rows, images = future.result()
            saved[name] = rows, images

    for name, (rows, images) in saved.items():
        for row, image in images:
            row["image"] = f"{name}-{row['seq']:04}.png"
            if not cv2.imwrite(str(args.out / row["image"]), image, [cv2.IMWRITE_PNG_COMPRESSION, 1]):
                raise OSError(f"No se pudo guardar {row['image']}")
        with (args.out / f"{name}.csv").open("x", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
        span = (rows[-1]["host_rx_ns"] - rows[0]["host_rx_ns"]) * 1e-9
        manifest["cameras"][name] = {
            **devices[name][1], "size": getattr(args, name + "_size"), "requested_fps": getattr(args, name + "_fps"),
            "frames": len(rows), "observed_rx_fps": (len(rows) - 1) / span if span > 0 else None,
            "roi": getattr(args, name + "_roi"), "images": [row["image"] for row, _ in images],
        }
    if "usb" in saved and "csi" in saved:
        manifest["pair_rx_limit_ms"] = args.pair_ms
        manifest["pairs"] = pair_samples(saved["usb"][1], saved["csi"][1], args.pair_ms)
    report = json.dumps(manifest, indent=2, allow_nan=False)
    (args.out / "capture.json").write_text(report + "\n")
    print(report)


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Analizador de sesiones CSV grabadas por viture_carina_bridge para pruebas fisicas."""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
import statistics
import sys


def _wrap_deg(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


def _unwrap_deg_series(values: list[float]) -> list[float]:
    if not values:
        return []
    out = [values[0]]
    for val in values[1:]:
        delta = _wrap_deg(val - out[-1])
        out.append(out[-1] + delta)
    return out


def analyze_pose_csv(
    pose_csv: Path,
    *,
    expected_distance_m: float | None = None,
    expected_yaw_deg: float | None = None,
) -> dict:
    rows = []
    with pose_csv.open("r", encoding="utf-8", newline="") as fh:
        reader = csv.DictReader(fh)
        for row in reader:
            rows.append(row)

    if not rows:
        raise ValueError(f"Sin filas en {pose_csv}")

    t_ns = [int(r["recv_mono_ns"]) for r in rows]
    duration_s = max(0.0, (t_ns[-1] - t_ns[0]) * 1e-9)
    eff_hz = (len(rows) - 1) / duration_s if duration_s > 0.0 and len(rows) > 1 else 0.0

    statuses = [int(r["status"]) for r in rows]
    rcs = [int(r["rc"]) for r in rows]
    valid_rows = [r for r in rows if int(r["rc"]) == 0 and int(r["status"]) == 0]
    unstable_count = sum(1 for r in rows if int(r["rc"]) == 0 and int(r["status"]) != 0)
    error_count = sum(1 for r in rows if int(r["rc"]) != 0)

    target = valid_rows if valid_rows else rows
    xs = [float(r["ros_x"]) for r in target]
    ys = [float(r["ros_y"]) for r in target]
    zs = [float(r["ros_z"]) for r in target]
    yaws = _unwrap_deg_series([float(r["yaw_deg"]) for r in target])
    pitches = [float(r["pitch_deg"]) for r in target]
    rolls = [float(r["roll_deg"]) for r in target]

    path_len = sum(
        math.sqrt((xs[i] - xs[i - 1]) ** 2 + (ys[i] - ys[i - 1]) ** 2 + (zs[i] - zs[i - 1]) ** 2)
        for i in range(1, len(target))
    )
    net_disp = math.sqrt((xs[-1] - xs[0]) ** 2 + (ys[-1] - ys[0]) ** 2 + (zs[-1] - zs[0]) ** 2)
    net_xy = math.hypot(xs[-1] - xs[0], ys[-1] - ys[0])

    max_radius = max(
        math.sqrt((x - xs[0]) ** 2 + (y - ys[0]) ** 2 + (z - zs[0]) ** 2)
        for x, y, z in zip(xs, ys, zs)
    )

    yaw_delta = yaws[-1] - yaws[0]
    yaw_span = max(yaws) - min(yaws)
    pitch_span = max(pitches) - min(pitches)
    roll_span = max(rolls) - min(rolls)

    res = {
        "pose_csv": str(pose_csv),
        "samples_total": len(rows),
        "samples_valid_stable": len(valid_rows),
        "samples_unstable": unstable_count,
        "samples_error": error_count,
        "duration_s": round(duration_s, 4),
        "effective_hz": round(eff_hz, 2),
        "start_ros_m": [round(xs[0], 5), round(ys[0], 5), round(zs[0], 5)],
        "end_ros_m": [round(xs[-1], 5), round(ys[-1], 5), round(zs[-1], 5)],
        "net_displacement_m": round(net_disp, 5),
        "net_horizontal_xy_m": round(net_xy, 5),
        "total_path_length_m": round(path_len, 5),
        "max_excursion_from_start_m": round(max_radius, 5),
        "pos_std_m": [
            round(statistics.pstdev(xs), 5) if len(xs) > 1 else 0.0,
            round(statistics.pstdev(ys), 5) if len(ys) > 1 else 0.0,
            round(statistics.pstdev(zs), 5) if len(zs) > 1 else 0.0,
        ],
        "yaw_delta_deg": round(yaw_delta, 3),
        "yaw_span_deg": round(yaw_span, 3),
        "pitch_span_deg": round(pitch_span, 3),
        "roll_span_deg": round(roll_span, 3),
        "ypr_std_deg": [
            round(statistics.pstdev(yaws), 4) if len(yaws) > 1 else 0.0,
            round(statistics.pstdev(pitches), 4) if len(pitches) > 1 else 0.0,
            round(statistics.pstdev(rolls), 4) if len(rolls) > 1 else 0.0,
        ],
    }

    if expected_distance_m is not None and expected_distance_m > 0.0:
        res["expected_distance_m"] = expected_distance_m
        res["scale_ratio_net"] = round(net_disp / expected_distance_m, 4)
        res["scale_error_pct"] = round(((net_disp - expected_distance_m) / expected_distance_m) * 100.0, 2)

    if expected_yaw_deg is not None:
        res["expected_yaw_deg"] = expected_yaw_deg
        res["yaw_error_deg"] = round(abs(yaw_delta) - abs(expected_yaw_deg), 3)

    return res


def analyze_imu_csv(imu_csv: Path) -> dict:
    rows = []
    with imu_csv.open("r", encoding="utf-8", newline="") as fh:
        reader = csv.DictReader(fh)
        for row in reader:
            rows.append(row)

    if not rows:
        return {"imu_csv": str(imu_csv), "samples": 0}

    t_ns = [int(r["recv_mono_ns"]) for r in rows]
    duration_s = max(0.0, (t_ns[-1] - t_ns[0]) * 1e-9)
    eff_hz = (len(rows) - 1) / duration_s if duration_s > 0.0 and len(rows) > 1 else 0.0

    ax = [float(r["ax"]) for r in rows]
    ay = [float(r["ay"]) for r in rows]
    az = [float(r["az"]) for r in rows]
    gx = [float(r["gx"]) for r in rows]
    gy = [float(r["gy"]) for r in rows]
    gz = [float(r["gz"]) for r in rows]
    anorm = [float(r["accel_norm"]) for r in rows]

    return {
        "imu_csv": str(imu_csv),
        "samples": len(rows),
        "duration_s": round(duration_s, 4),
        "effective_hz": round(eff_hz, 2),
        "accel_mean": [round(statistics.fmean(ax), 5), round(statistics.fmean(ay), 5), round(statistics.fmean(az), 5)],
        "accel_norm_mean": round(statistics.fmean(anorm), 5),
        "accel_norm_std": round(statistics.pstdev(anorm), 5) if len(anorm) > 1 else 0.0,
        "gyro_mean": [round(statistics.fmean(gx), 6), round(statistics.fmean(gy), 6), round(statistics.fmean(gz), 6)],
        "gyro_std": [
            round(statistics.pstdev(gx), 6) if len(gx) > 1 else 0.0,
            round(statistics.pstdev(gy), 6) if len(gy) > 1 else 0.0,
            round(statistics.pstdev(gz), 6) if len(gz) > 1 else 0.0,
        ],
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Analiza CSV de pose e IMU de VITURE Carina")
    parser.add_argument("pose_csv", type=Path, help="Ruta a <prefijo>_pose.csv")
    parser.add_argument("--imu", type=Path, default=None, help="Ruta opcional a <prefijo>_imu.csv")
    parser.add_argument("--expected-distance-m", type=float, default=None, help="Distancia real recorrida (m)")
    parser.add_argument("--expected-yaw-deg", type=float, default=None, help="Giro real esperado (grados)")
    parser.add_argument("--json", action="store_true", help="Salida en formato JSON")
    args = parser.parse_args()

    report: dict = {
        "pose": analyze_pose_csv(
            args.pose_csv,
            expected_distance_m=args.expected_distance_m,
            expected_yaw_deg=args.expected_yaw_deg,
        )
    }
    if args.imu is not None:
        report["imu"] = analyze_imu_csv(args.imu)

    if args.json:
        print(json.dumps(report, indent=2, ensure_ascii=False))
    else:
        p = report["pose"]
        print("=== Resumen Pose 6DoF ===")
        print(
            f"Muestras   : total={p['samples_total']} | estables={p['samples_valid_stable']} | "
            f"inestables={p['samples_unstable']} | errores={p['samples_error']}"
        )
        print(f"Frecuencia : {p['effective_hz']} Hz en {p['duration_s']} s")
        print(
            f"Distancia  : neta={p['net_displacement_m']} m (XY={p['net_horizontal_xy_m']} m) | "
            f"trayectoria={p['total_path_length_m']} m | excursion_max={p['max_excursion_from_start_m']} m"
        )
        if "scale_ratio_net" in p:
            print(
                f"Escala     : esperada={p['expected_distance_m']} m | "
                f"ratio={p['scale_ratio_net']} ({p['scale_error_pct']:+.2f}%)"
            )
        print(
            f"Orientacion: delta_yaw={p['yaw_delta_deg']} deg | span(Y/P/R)="
            f"[{p['yaw_span_deg']}, {p['pitch_span_deg']}, {p['roll_span_deg']}] deg | "
            f"std(XYZ)={p['pos_std_m']} m"
        )
        if "yaw_error_deg" in p:
            print(f"Error Yaw  : esperado={p['expected_yaw_deg']} deg | error={p['yaw_error_deg']:+.3f} deg")
        if "imu" in report:
            im = report["imu"]
            print("=== Resumen IMU ===")
            print(
                f"Muestras   : {im['samples']} ({im['effective_hz']} Hz en {im['duration_s']} s)"
                if im["samples"] > 0
                else "Muestras   : 0"
            )
            if im["samples"] > 0:
                print(
                    f"Accel mean : {im['accel_mean']} | |a|={im['accel_norm_mean']} +/- {im['accel_norm_std']}"
                )
                print(f"Gyro mean  : {im['gyro_mean']} | std={im['gyro_std']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

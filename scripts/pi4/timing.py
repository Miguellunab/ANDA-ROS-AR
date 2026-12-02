#!/usr/bin/env python3
"""Resume cadencia y desfase de recepción; extrae transiciones ópticas observadas."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np

from calibrate import load_capture


def summary(values):
    if not len(values):
        return None
    p05, p50, p95 = np.percentile(values, [5, 50, 95])
    return {"p05_ms": float(p05), "p50_ms": float(p50), "p95_ms": float(p95)}


def transitions(rows, threshold):
    if any(not row["roi_mean"] for row in rows):
        raise ValueError("El archivo necesita una ROI registrada en captura")
    result = []
    for previous, current in zip(rows, rows[1:]):
        was_high = float(previous["roi_mean"]) >= threshold
        is_high = float(current["roi_mean"]) >= threshold
        if was_high == is_high:
            continue
        result.append({
            "direction": "rising" if is_high else "falling",
            "prior_seq": int(previous["seq"]), "detected_seq": int(current["seq"]),
            "prior_host_rx_ns": int(previous["host_rx_ns"]), "detected_host_rx_ns": int(current["host_rx_ns"]),
            "prior_csi_sensor_ns": int(previous["SensorTimestamp"]) if previous.get("SensorTimestamp") else None,
            "detected_csi_sensor_ns": int(current["SensorTimestamp"]) if current.get("SensorTimestamp") else None,
        })
    return result


def nearest_deltas(usb, csi):
    indexes = np.searchsorted(csi, usb)
    before = csi[np.maximum(0, indexes - 1)] - usb
    after = csi[np.minimum(len(csi) - 1, indexes)] - usb
    return np.where(abs(before) <= abs(after), before, after) * 1e-6


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument("--usb-threshold", type=float, help="Umbral del LED USB en la escala 0–255")
    parser.add_argument("--csi-threshold", type=float, help="Umbral del LED CSI en la escala 0–255")
    args = parser.parse_args()
    capture = load_capture(args.session)
    output = {
        "host_clock": capture["clock"], "exposure_sync_validated": False,
        "pair_rx_csi_minus_usb": summary([pair["csi_minus_usb_rx_ms"] for pair in capture["pairs"]]),
    }
    arrivals = {}
    for side in capture["cameras"]:
        with (args.session / f"{side}.csv").open() as stream:
            rows = list(csv.DictReader(stream))
        ts = np.array([int(row["host_rx_ns"]) for row in rows], dtype=np.int64)
        arrivals[side] = ts
        output[side] = {"frames": len(ts), "period_rx": summary(np.diff(ts) * 1e-6)}
        if side == "csi":
            sensor = np.array([int(row["SensorTimestamp"]) for row in rows if row.get("SensorTimestamp")],
                              dtype=np.int64)
            output[side]["sensor_timestamp_count"] = len(sensor)
            output[side]["sensor_period"] = summary(np.diff(sensor) * 1e-6)
        threshold = getattr(args, side + "_threshold")
        if threshold is not None:
            if not 0 < threshold < 255:
                parser.error("El umbral debe estar entre 0 y 255")
            output[side]["transitions"] = transitions(rows, threshold)
    if "usb" in arrivals and "csi" in arrivals:
        deltas = nearest_deltas(arrivals["usb"], arrivals["csi"])
        output["nearest_csi_rx_minus_every_usb_rx"] = summary(deltas)
        output["nearest_abs_rx_delta"] = summary(abs(deltas))
    print(json.dumps(output, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()

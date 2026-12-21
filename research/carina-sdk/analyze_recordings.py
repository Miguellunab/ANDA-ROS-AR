#!/usr/bin/env python3
"""Measure callback progress, recovery gaps, pose motion and thread CPU from ANDA logs."""

import argparse
import hashlib
import json
import math
import re
import statistics
from collections import defaultdict
from pathlib import Path

LOG = re.compile(r"^\[\+\s*([\d.]+)s\] (.*)")
SDK = re.compile(r"^\[SDK L(\d+) ([^\]]+)\] (.*)")
LIFECYCLE = re.compile(r"VIO Level(?:1 Reset|2 Restart) #\d+ .*")
THREADS = {"MsckfVio", "System", "CommandMonitor", "Client", "LocalMapping", "LoopClosing"}


def rows(path):
    return [json.loads(line) for line in path.read_text().splitlines()] if path.is_file() else []


def digest(path):
    sha = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            sha.update(chunk)
    return sha.hexdigest()


def elapsed(a, b):
    return (b["mono_ns"] - a["mono_ns"]) / 1e9


def bounds(a, b, origin):
    return {
        "t0": round(elapsed(origin, a), 3),
        "t1": round(elapsed(origin, b), 3),
        "duration_s": round(elapsed(a, b), 3),
        "imu": [a["imu_count"], b["imu_count"]],
        "stereo": [a["stereo_count"], b["stereo_count"]],
        "imu_ts": [a.get("imu_ts"), b.get("imu_ts")],
    }


def freeze_runs(poses):
    """Require continuous packets, unchanged nonzero IMU count and advancing stereo."""
    runs = []
    start = 0
    for end in range(1, len(poses) + 1):
        if end < len(poses):
            prev, curr = poses[end - 1], poses[end]
            if (curr["imu_count"] == prev["imu_count"]
                and 0 < elapsed(prev, curr) < 0.20
                and curr["stereo_count"] >= prev["stereo_count"]):
                continue
        a, b = poses[start], poses[end - 1]
        if a["imu_count"] > 0 and elapsed(a, b) >= 0.5 and b["stereo_count"] > a["stereo_count"]:
            run = bounds(a, b, poses[0])
            run["stable_rows"] = sum(row["status"] == 0 for row in poses[start:end])
            runs.append(run)
        start = end
    return runs


def pose_motion(poses):
    """Compare positions in fixed, nonoverlapping one-second bins of the same epoch."""
    groups = defaultdict(list)
    for row in poses:
        if row["status"] == 0 and "raw_pose" in row:
            groups[int(elapsed(poses[0], row)), row.get("gen")].append(row)
    windows = []
    for (sec, gen), group in groups.items():
        a, b = group[0], group[-1]
        duration = elapsed(a, b)
        if duration < 0.80 or any(elapsed(x, y) > 0.20 for x, y in zip(group, group[1:])):
            continue
        increments = [math.dist(x["raw_pose"][:3], y["raw_pose"][:3]) for x, y in zip(group, group[1:])]
        gyro = [row["imu_agg"][3] for row in group if row.get("imu_agg", [0] * 6)[5] > 0]
        windows.append({
            "t_second": sec,
            "gen": gen,
            "net_m": round(math.dist(a["raw_pose"][:3], b["raw_pose"][:3]), 4),
            "path_m": round(sum(increments), 4),
            "vertical_m": round(b["raw_pose"][1] - a["raw_pose"][1], 4),
            "gyro_rms_median": round(statistics.median(gyro), 4) if gyro else None,
            "gyro_rms_max": round(max(gyro), 4) if gyro else None,
            "imu_hz": round((b["imu_count"] - a["imu_count"]) / duration, 1),
            "stereo_hz": round((b["stereo_count"] - a["stereo_count"]) / duration, 1),
        })
    return sorted(windows, key=lambda row: row["net_m"], reverse=True)


def cpu(system, start, stop):
    samples = defaultdict(list)
    for row in system:
        if not start <= row["t"] <= stop:
            continue
        totals = defaultdict(float)
        found_native = False
        for proc in row["procs"].values():
            if "anda_ar_linux" not in proc["cmd"]:
                continue
            found_native = True
            for label, (pct, _) in proc["thr"].items():
                thread = label.partition(":")[2]
                totals[thread] += pct
        if found_native:
            totals["SDK_named_total"] = sum(pct for name, pct in totals.items() if name in THREADS)
        for name, pct in totals.items():
            samples[name].append(pct)
    return {
        name: {"n": len(vals), "mean_pct_core": round(statistics.mean(vals), 2), "max": max(vals)}
        for name, vals in sorted(samples.items())
    }


def sensor_metrics(poses):
    fresh = [
        (b["mono_ns"] / 1e9 - b["imu_ts"]) * 1000
        for a, b in zip(poses, poses[1:])
        if b["imu_count"] > a["imu_count"] and b.get("imu_ts", 0) > 0
    ]
    return {
        "status_0_rows": sum(row["status"] == 0 for row in poses),
        "imu_timestamp_regressions": sum(
            b["imu_ts"] < a["imu_ts"]
            for a, b in zip(poses, poses[1:])
            if a.get("imu_ts", 0) > 0 and b.get("imu_ts", 0) > 0
        ),
        "fresh_imu_pairs": len(fresh),
        "host_poll_minus_imu_ts_ms_median": round(statistics.median(fresh), 3) if fresh else None,
        "host_poll_minus_imu_ts_ms_p95": (
            round(statistics.quantiles(fresh, n=100, method="inclusive")[94], 3)
            if len(fresh) > 1 else None
        ),
    }


def log_metrics(path):
    events = []
    sdk_rate = defaultdict(int)
    sdk_errors = defaultdict(int)
    if path.is_file():
        for line in path.read_text(errors="replace").splitlines():
            match = LOG.match(line)
            if not match:
                continue
            t, message = float(match[1]), match[2]
            if LIFECYCLE.match(message):
                events.append({"log_t_s": t, "message": message})
            sdk = SDK.match(message)
            if sdk:
                sdk_rate[int(t)] += 1
                if "get GL pose failed" in sdk[3]:
                    sdk_errors[int(t)] += 1
    return {
        "lifecycle": events,
        "sdk_log_lines": sum(sdk_rate.values()),
        "sdk_log_peak_per_second": max(sdk_rate.values(), default=0),
        "sdk_get_pose_errors": sum(sdk_errors.values()),
        "sdk_get_pose_error_peak_per_second": max(sdk_errors.values(), default=0),
    }


def analyze(directory):
    poses = rows(directory / "poses.jsonl")
    log = "native.log" if (directory / "native.log").is_file() else "anda_ar_native.log"
    inputs = ["poses.jsonl", log, "system.jsonl"]
    result = {
        "session": directory.name,
        "rows": len(poses),
        "input_sha256": {name: digest(directory / name) for name in inputs if (directory / name).is_file()},
    }
    if not poses or not {"imu_count", "stereo_count", "status", "mono_ns"} <= poses[0].keys():
        return result
    if any(elapsed(a, b) <= 0 for a, b in zip(poses, poses[1:])):
        raise ValueError(f"Non-monotonic packets in {directory}")
    system = rows(directory / "system.jsonl")
    result.update(log_metrics(directory / log))
    result["sensors"] = sensor_metrics(poses)
    result["stereo_alive_imu_stalled"] = freeze_runs(poses)
    result["udp_gaps"] = [
        bounds(a, b, poses[0])
        for a, b in zip(poses, poses[1:]) if elapsed(a, b) >= 0.25
    ]
    result["largest_stable_pose_windows"] = pose_motion(poses)[:12]
    if system:
        result["cpu_at_40_to_56_s"] = cpu(system, 40, 56)
        result["cpu_by_second"] = {str(row["t"]): cpu([row], row["t"], row["t"]) for row in system}
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("roots", nargs="+", type=Path, help="Recording root or individual session")
    args = parser.parse_args()
    sessions = sorted({
        child for root in args.roots
        for child in ([root] if (root / "poses.jsonl").is_file() else root.glob("session_*"))
        if child.is_dir()
    })
    if not sessions:
        parser.error("no sessions found")
    print(json.dumps([analyze(session) for session in sessions], indent=2, allow_nan=False))


if __name__ == "__main__":
    main()

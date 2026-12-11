#!/usr/bin/env python3
"""Feed the lab's recorded getter and callback timing to the production health policy."""

import argparse
import json
from pathlib import Path
import subprocess
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools" / "carina_lab"))
from lab_trace import load_run


def advancing_times(samples, polls, start):
    samples = samples[(samples["mono_ns"] >= start) & np.isfinite(samples["sdk_ts"])]
    if not len(samples):
        return np.zeros(len(polls), dtype=np.uint64)
    samples = np.sort(samples, order="mono_ns", kind="stable")
    advancing = np.r_[True, samples["sdk_ts"][1:] > np.maximum.accumulate(samples["sdk_ts"][:-1])]
    times = samples["mono_ns"][advancing]
    indices = np.searchsorted(times, polls, side="right")
    return np.r_[np.uint64(0), times][indices]


def replay(binary, path, after_l2=False):
    run = load_run(str(path))
    poll = run["poll"]
    start = int(poll["t_req_ns"][0])
    if after_l2:
        start = next(e["mono_ns"] for e in run["events"] if "Level2 Restart #1 done" in e.get("detail", ""))
        end = next((e["mono_ns"] for e in run["events"]
                    if e["mono_ns"] > start and "Divergence Guard" in e.get("detail", "")), None)
        poll = poll[poll["t_req_ns"] >= start]
        if end:
            poll = poll[poll["t_done_ns"] < end]
    imu, stereo, vio = (advancing_times(run[k], poll["t_done_ns"], start) for k in ("imu", "stereo", "posecb"))
    entries = (
        " ".join(str(v) for v in (row["t_done_ns"], row["rc"], row["status"], a, b, c, *row["pose"]))
        for row, a, b, c in zip(poll, imu, stereo, vio)
    )
    output = subprocess.run([str(binary), "vio" if len(run["posecb"]) else "no-vio",
                             "recreated" if after_l2 else "cold"], input="\n".join(entries) + "\n",
                            text=True, capture_output=True, check=True).stdout.splitlines()
    # Report invalid raw samples separately from the moment the gate permits use.
    raw = poll[(poll["rc"] == 0) & (poll["status"] == 0)]
    t0 = int(poll["t_done_ns"][0])
    return {"run": path.name, "after_l2": after_l2,
            "first_sdk_stable_s": round((int(raw[0]["t_done_ns"]) - t0) * 1e-9, 3) if len(raw) else None,
            "first_usable_s": next((float(row.split()[1]) for row in output if row.startswith("lock ")), None),
            "first_action": next((row for row in output if row.startswith("action ")), None)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("binary", type=Path)
    parser.add_argument("runs", nargs="+", type=Path)
    parser.add_argument("--after-l2", action="store_true")
    args = parser.parse_args()
    print(json.dumps([replay(args.binary.resolve(), path, args.after_l2) for path in args.runs], indent=2))


if __name__ == "__main__":
    main()

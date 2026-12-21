#!/usr/bin/env python3
"""Sample CPU time and run-queue wait for an existing Linux process via /proc."""

import argparse
import json
import os
import time
from pathlib import Path


def read_thread(path):
    # The comm field may itself contain spaces and parentheses.
    stat = (path / "stat").read_text()
    end = stat.rindex(")")
    fields = stat[end + 2:].split()
    name = stat[stat.index("(") + 1:end]
    cpu_ticks = int(fields[11]) + int(fields[12])
    start_ticks = int(fields[19])
    last_cpu = int(fields[36])
    try:
        run_ns, wait_ns, slices = map(int, (path / "schedstat").read_text().split()[:3])
    except (FileNotFoundError, PermissionError):
        run_ns = wait_ns = slices = None
    return (int(path.name), start_ticks), (name, cpu_ticks, last_cpu, run_ns, wait_ns, slices)


def snapshot(pid):
    root = Path(f"/proc/{pid}/task")
    stamp = time.monotonic_ns()
    threads = {}
    for path in root.iterdir():
        try:
            key, sample = read_thread(path)
        except (FileNotFoundError, ProcessLookupError):
            continue
        threads[key] = sample
    return stamp, threads


def interval(previous, current, hz):
    elapsed_ns = current[0] - previous[0]
    deltas = []
    for key in sorted(current[1].keys() & previous[1].keys()):
        name, ticks, cpu, run, wait, slices = current[1][key]
        _, old_ticks, _, old_run, old_wait, old_slices = previous[1][key]
        row = {
            "tid": key[0], "start_ticks": key[1], "comm": name, "last_cpu": cpu,
            "cpu_pct_one_core": round((ticks - old_ticks) * 1e11 / (hz * elapsed_ns), 2),
        }
        if run is not None and old_run is not None:
            row.update(run_ns=run - old_run, runqueue_wait_ns=wait - old_wait, slices=slices - old_slices)
        deltas.append(row)
    return {"mono_ns": current[0], "interval_ns": elapsed_ns, "threads": deltas}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("pid", help="Existing process ID, or 'self' for a smoke test")
    parser.add_argument("--period", type=float, default=0.5)
    parser.add_argument("--count", type=int, default=20)
    args = parser.parse_args()
    pid = os.getpid() if args.pid == "self" else int(args.pid)
    if pid <= 0 or args.period <= 0 or args.count <= 0:
        parser.error("pid, period and count must be positive")
    hz = os.sysconf("SC_CLK_TCK")
    previous = snapshot(pid)
    leader = next((key for key in previous[1] if key[0] == pid), None)
    for _ in range(args.count):
        time.sleep(args.period)
        try:
            current = snapshot(pid)
        except (FileNotFoundError, ProcessLookupError):
            break
        if leader not in current[1]:
            break
        print(json.dumps(interval(previous, current, hz)), flush=True)
        previous = current


if __name__ == "__main__":
    main()

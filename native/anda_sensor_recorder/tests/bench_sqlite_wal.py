"""Synthetic A/B/C SQLite WAL benchmark (Fase 1) and robustness validation (Fase 4)."""

import argparse
from contextlib import closing
import json
import os
from pathlib import Path
import shutil
import signal
import sqlite3
import subprocess
import sys
import tempfile
import threading
import time

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
if str(REPO) not in sys.path:
    sys.path.insert(0, str(REPO))

from research.multisensor_benchmark.loader import MultisensorSession  # noqa: E402
from scripts import anda_recorder  # noqa: E402


def resolve_temp_base():
    explicit = os.environ.get("ANDA_TEST_TMPDIR")
    if explicit:
        base = Path(explicit)
        base.mkdir(parents=True, exist_ok=True)
        return base
    return None


def compile_runner(work_dir: Path) -> Path:
    binary = work_dir / "wal_benchmark_runner"
    cmd = [
        "clang++",
        "-std=c++17",
        "-Wall",
        "-Wextra",
        "-O2",
        str(HERE / "wal_benchmark_runner.cpp"),
        "-lsqlite3",
        "-o",
        str(binary),
    ]
    subprocess.run(cmd, check=True, text=True, capture_output=True)
    return binary


def run_with_concurrent_reader(binary: Path, session_dir: Path, mode: str, rate_mbps: float, duration_s: float,
                               extra_args=()):
    session_dir.mkdir(parents=True, exist_ok=True)
    db_path = session_dir / "session.sqlite3"
    stop = threading.Event()
    reader_stats = {
        "polls": 0,
        "frames_decoded": 0,
        "errors": [],
        "max_poll_ms": 0.0,
    }

    def reader_worker():
        reader = None
        after = {}
        try:
            while not stop.is_set():
                if reader is None:
                    if not db_path.is_file():
                        stop.wait(0.05)
                        continue
                    try:
                        cand = MultisensorSession(session_dir, live=True)
                        if cand.start_host_ns > 0:
                            reader = cand
                        else:
                            cand.close()
                            stop.wait(0.05)
                            continue
                    except (ValueError, OSError, sqlite3.OperationalError):
                        stop.wait(0.05)
                        continue
                t0 = time.monotonic()
                try:
                    frames = reader.latest_calibration_frames(after, cameras=("left0", "right0", "rgb"))
                    reader_stats["polls"] += 1
                    reader_stats["frames_decoded"] += len(frames)
                except (sqlite3.OperationalError, ValueError) as exc:
                    reader_stats["errors"].append(str(exc))
                dt_ms = (time.monotonic() - t0) * 1000.0
                reader_stats["max_poll_ms"] = max(reader_stats["max_poll_ms"], dt_ms)
                stop.wait(0.03)
        finally:
            if reader is not None:
                reader.close()

    thread = threading.Thread(target=reader_worker, daemon=True)
    thread.start()

    cmd = [
        str(binary),
        "--db", str(db_path),
        "--mode", mode,
        "--rate-mbps", str(rate_mbps),
        "--duration-s", str(duration_s),
        *extra_args,
    ]
    proc = subprocess.run(cmd, text=True, capture_output=True)
    stop.set()
    thread.join(timeout=5)
    if proc.returncode not in (0, 2):
        raise RuntimeError(f"Runner failed ({proc.returncode}): {proc.stderr}\n{proc.stdout}")

    result = json.loads(proc.stdout)
    result["reader"] = reader_stats
    inspect_report = anda_recorder.inspect(session_dir, deep=True)
    result["inspect_valid"] = inspect_report["valid"]
    result["inspect_errors"] = inspect_report["errors"]
    result["inspect_warnings"] = inspect_report["warnings"]
    streams = inspect_report.get("streams", {})
    result["rgb_dropped"] = (streams.get("rgb") or {}).get("queue_dropped")
    result["stereo_dropped"] = (streams.get("stereo") or {}).get("queue_dropped")
    result["rgb_written"] = (streams.get("rgb") or {}).get("written")
    result["stereo_written"] = (streams.get("stereo") or {}).get("written")
    result["inspect_rgb_gap_ms"] = (streams.get("rgb") or {}).get("max_host_gap_ms")
    result["inspect_stereo_gap_ms"] = (streams.get("stereo") or {}).get("max_host_gap_ms")
    return result


def run_benchmark_suite(binary: Path, root: Path, rate_low: float, rate_high: float, duration_s: float):
    results = []
    for rate in (rate_low, rate_high):
        for mode in ("A", "B8192", "B16384", "C"):
            sdir = root / f"bench_{mode}_{int(rate)}"
            res = run_with_concurrent_reader(binary, sdir, mode, rate, duration_s)
            results.append(res)
            shutil.rmtree(sdir, ignore_errors=True)
    return results


def format_benchmark_markdown(results) -> str:
    lines = [
        "| Rate (MB/s) | Mode | Achieved (MB/s) | Drops (RGB/St) | Max Gap (ms) | Commit p95/Max (ms) | WAL Peak (MiB) | Close (ms) | Valid |",
        "|---:|---|---:|---:|---:|---:|---:|---:|---|",
    ]
    for r in results:
        drops = f"{r['rgb_dropped']}/{r['stereo_dropped']}"
        max_gap = max(float(r.get("inspect_rgb_gap_ms") or 0), float(r.get("inspect_stereo_gap_ms") or 0))
        c_p95 = r["commit_p95_us"] / 1000.0
        c_max = r["commit_max_us"] / 1000.0
        wal_mb = r["wal_peak_bytes"] / (1024.0 * 1024.0)
        lines.append(
            f"| {r['target_rate_mbps']:.1f} | {r['mode']} | {r['achieved_rate_mbps']:.2f} | {drops} | "
            f"{max_gap:.1f} | {c_p95:.2f}/{c_max:.1f} | {wal_mb:.1f} | {r['close_ms']:.1f} | {r['inspect_valid']} |"
        )
    return "\n".join(lines)


def run_validation_suite(binary: Path, root: Path, rate_low: float, rate_high: float, extended_s: float):
    checks = []

    # 1 & 2: Concurrent reader @ 19 MB/s and 28 MB/s in Mode C
    for label, rate, dur in (("concurrent_low", rate_low, 12.0), ("concurrent_high", rate_high, 12.0)):
        sdir = root / label
        r = run_with_concurrent_reader(binary, sdir, "C", rate, dur)
        passed = (
            r["finished_ok"]
            and r["inspect_valid"]
            and r["rgb_dropped"] == 0
            and r["stereo_dropped"] == 0
            and max(r["inspect_rgb_gap_ms"], r["inspect_stereo_gap_ms"]) < 250.0
            and r["wal_peak_bytes"] < (512 << 20)
            and r["close_ms"] < 3000.0
            and r["wal_final_bytes"] == 0
        )
        checks.append({"name": label, "passed": passed, "details": r})
        shutil.rmtree(sdir, ignore_errors=True)

    # 3: Prolonged reader transaction -> checkpoint starvation detection & safe stop
    sdir = root / "starvation"
    sdir.mkdir(parents=True, exist_ok=True)
    db_path = sdir / "session.sqlite3"
    proc = subprocess.Popen(
        [
            str(binary),
            "--db", str(db_path),
            "--mode", "C",
            "--rate-mbps", "20.0",
            "--duration-s", "25.0",
            "--ckpt-interval-ms", "300",
            "--wal-trigger-mb", "8",
            "--wal-soft-mb", "16",
            "--starvation-threshold", "3",
            "--starvation-wal-mb", "32",
            "--wal-hard-mb", "64",
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    rogue_conn = None
    rogue_cur = None
    try:
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and proc.poll() is None:
            if db_path.is_file():
                try:
                    rogue_conn = sqlite3.connect(f"{db_path.as_uri()}?mode=ro", uri=True, isolation_level=None)
                    rogue_conn.execute("BEGIN")
                    rogue_cur = rogue_conn.execute("SELECT COUNT(*) FROM events")
                    if rogue_cur.fetchone()[0] > 0:
                        break
                except sqlite3.OperationalError:
                    if rogue_conn:
                        rogue_conn.close()
                        rogue_conn = None
            time.sleep(0.05)
        stdout, stderr = proc.communicate(timeout=30)
    finally:
        if rogue_cur is not None:
            rogue_cur.close()
        if rogue_conn is not None:
            rogue_conn.close()
    res_starv = json.loads(stdout)
    passed_starv = (
        res_starv["failed"]
        and res_starv["starvation_events"] >= 1
        and res_starv["stop_reason"] in ("wal_checkpoint_starvation", "wal_hard_limit_exceeded")
        and res_starv["wal_peak_bytes"] <= (80 << 20)
    )
    checks.append({"name": "prolonged_reader_starvation", "passed": passed_starv, "details": res_starv})
    shutil.rmtree(sdir, ignore_errors=True)

    # 4: Low free space safeguard
    sdir = root / "low_space"
    sdir.mkdir(parents=True, exist_ok=True)
    proc_low = subprocess.run(
        [
            str(binary),
            "--db", str(sdir / "session.sqlite3"),
            "--mode", "C",
            "--rate-mbps", "18.0",
            "--duration-s", "10.0",
            "--min-free-mb", "99999999",
        ],
        text=True,
        capture_output=True,
    )
    res_low = json.loads(proc_low.stdout)
    checks.append({
        "name": "low_disk_space",
        "passed": res_low["failed"] and res_low["stop_reason"] == "low_disk_space" and res_low["elapsed_s"] < 3.0,
        "details": res_low,
    })
    shutil.rmtree(sdir, ignore_errors=True)

    # 5: Real SQLITE_FULL via max_page_count
    sdir = root / "sqlite_full"
    sdir.mkdir(parents=True, exist_ok=True)
    proc_full = subprocess.run(
        [
            str(binary),
            "--db", str(sdir / "session.sqlite3"),
            "--mode", "C",
            "--rate-mbps", "18.0",
            "--duration-s", "10.0",
            "--max-page-count", "2000",
        ],
        text=True,
        capture_output=True,
    )
    res_full = json.loads(proc_full.stdout)
    checks.append({
        "name": "sqlite_full",
        "passed": res_full["failed"] and res_full["stop_reason"] == "sqlite_full",
        "details": res_full,
    })
    shutil.rmtree(sdir, ignore_errors=True)

    # 6: Abrupt SIGKILL & recovery
    sdir = root / "sigkill"
    sdir.mkdir(parents=True, exist_ok=True)
    db_kill = sdir / "session.sqlite3"
    proc_kill = subprocess.run(
        [
            str(binary),
            "--db", str(db_kill),
            "--mode", "C",
            "--rate-mbps", str(rate_low),
            "--duration-s", "10.0",
            "--ckpt-interval-ms", "10000",
            "--sigkill-after-s", "2.5",
        ],
        text=True,
        capture_output=True,
    )
    killed_by_sigkill = proc_kill.returncode in (-signal.SIGKILL, 128 + signal.SIGKILL)
    rec = anda_recorder.recover_wal(sdir)
    with closing(sqlite3.connect(db_kill)) as conn:
        event_count = conn.execute("SELECT COUNT(*) FROM events").fetchone()[0]
    checks.append({
        "name": "sigkill_recovery",
        "passed": killed_by_sigkill and rec["valid"] and rec["wal_bytes_remaining"] == 0 and event_count > 0,
        "details": {"returncode": proc_kill.returncode, "recover": rec, "recovered_events": event_count},
    })
    shutil.rmtree(sdir, ignore_errors=True)

    # 7: Extended session
    sdir = root / "extended"
    r_ext = run_with_concurrent_reader(binary, sdir, "C", 20.0, extended_s)
    passed_ext = (
        r_ext["finished_ok"]
        and r_ext["inspect_valid"]
        and r_ext["rgb_dropped"] == 0
        and r_ext["stereo_dropped"] == 0
        and max(r_ext["inspect_rgb_gap_ms"], r_ext["inspect_stereo_gap_ms"]) < 250.0
        and r_ext["wal_peak_bytes"] < (512 << 20)
        and r_ext["close_ms"] < 3000.0
    )
    checks.append({"name": "extended_session", "passed": passed_ext, "details": r_ext})
    shutil.rmtree(sdir, ignore_errors=True)

    # 8: Unchanged dataset mode (live_ = false / DELETE + FULL)
    sdir = root / "dataset_delete"
    sdir.mkdir(parents=True, exist_ok=True)
    proc_del = subprocess.run(
        [
            str(binary),
            "--db", str(sdir / "session.sqlite3"),
            "--mode", "delete",
            "--rate-mbps", str(rate_low),
            "--duration-s", "4.0",
        ],
        text=True,
        capture_output=True,
        check=True,
    )
    res_del = json.loads(proc_del.stdout)
    rep_del = anda_recorder.inspect(sdir, deep=True)
    passed_del = (
        res_del["finished_ok"]
        and res_del["final_journal_mode"] == "delete"
        and not (sdir / "session.sqlite3-wal").exists()
        and rep_del["valid"]
    )
    checks.append({"name": "dataset_mode_delete_preserved", "passed": passed_del, "details": res_del})
    shutil.rmtree(sdir, ignore_errors=True)

    return checks


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--suite", choices=("benchmark", "validation", "all"), default="all")
    parser.add_argument("--rate-low", type=float, default=19.0)
    parser.add_argument("--rate-high", type=float, default=28.0)
    parser.add_argument("--bench-duration", type=float, default=15.0)
    parser.add_argument("--extended-s", type=float, default=60.0)
    parser.add_argument("--json-out", type=Path)
    parser.add_argument("--md-out", type=Path)
    args = parser.parse_args(argv)

    with tempfile.TemporaryDirectory(dir=resolve_temp_base()) as tmp:
        work = Path(tmp)
        binary = compile_runner(work)
        payload = {}
        if args.suite in ("benchmark", "all"):
            bench = run_benchmark_suite(binary, work, args.rate_low, args.rate_high, args.bench_duration)
            payload["benchmark"] = bench
            md = format_benchmark_markdown(bench)
            print("=== FASE 1 BENCHMARK ===")
            print(md)
            if args.md_out:
                args.md_out.write_text(md + "\n", encoding="utf-8")
        if args.suite in ("validation", "all"):
            val = run_validation_suite(binary, work, args.rate_low, args.rate_high, args.extended_s)
            payload["validation"] = val
            print("=== FASE 4 VALIDATION ===")
            for c in val:
                print(f"[{'PASS' if c['passed'] else 'FAIL'}] {c['name']}")
            if not all(c["passed"] for c in val):
                if args.json_out:
                    args.json_out.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
                return 1
        if args.json_out:
            args.json_out.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    sys.exit(main())

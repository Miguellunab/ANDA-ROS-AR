#!/usr/bin/env python3
"""Run the production supervisor and owner with a linked, hardware-free SDK fixture."""

import argparse
import json
import os
from pathlib import Path
import re
import signal
import socket
import subprocess
import time


class Run:
    def __init__(self, binary, output, initial="healthy", observe=False):
        output.mkdir(parents=True, exist_ok=True)
        self.mode_path = output / "mode"
        self.mode(initial)
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx.bind(("127.0.0.1", 0))
        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as reserve:
            reserve.bind(("127.0.0.1", 0))
            self.command_port = reserve.getsockname()[1]
        self.log_path = output / "native.log"
        self.console = (output / "console.log").open("w")
        self.proc = subprocess.Popen(
            [str(binary), "--headless", "--pid", "0x1104", "--duration", "60",
             "--cache-dir", str(output / "cache"), "--log-file", str(self.log_path),
             "--trace", str(output / "trace"), "--udp-in-port", str(self.command_port),
             "--udp-out-port", str(self.rx.getsockname()[1]),
             "--recovery", "observe" if observe else "on"],
            env={**os.environ, "ANDA_TEST_CARINA_INPUT": str(self.mode_path)},
            stdout=self.console, stderr=subprocess.STDOUT,
        )
        self.packets = []

    def mode(self, value):
        tmp = self.mode_path.with_suffix(".tmp")
        tmp.write_text(value)
        tmp.replace(self.mode_path)

    def command(self, **message):
        self.tx.sendto(json.dumps(message).encode(), ("127.0.0.1", self.command_port))

    def until(self, predicate, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.rx.settimeout(max(0.001, min(0.2, deadline - time.monotonic())))
            try:
                packet = json.loads(self.rx.recv(8192))
            except socket.timeout:
                continue
            self.packets.append(packet)
            if predicate(packet):
                return packet
        raise AssertionError(f"deadline waiting for state; see {self.log_path}")

    def drain(self, seconds):
        end = time.monotonic() + seconds
        self.until(lambda _: time.monotonic() >= end, seconds + 0.5)

    def __enter__(self):
        return self

    def __exit__(self, exc_type, *_):
        if self.proc.poll() is None:
            self.command(cmd="quit")
            try:
                self.proc.wait(6)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait(2)
                raise
        self.rx.close()
        self.tx.close()
        self.console.close()
        if exc_type is None:
            assert self.proc.returncode == 0
        self.log = self.log_path.read_text()

    def check_heartbeat(self):
        stamps = [p["mono_ns"] for p in self.packets]
        gaps = [(b - a) * 1e-6 for a, b in zip(stamps, stamps[1:])]
        assert min(gaps) > 0
        assert max(gaps) < 250, max(gaps)
        assert all(p["pose"] == [0, 0, 0, 1, 0, 0, 0] for p in self.packets if p["status"] != 0)
        return round(max(gaps), 1)


def stable(p):
    return p["status"] == 0


def owner_changed(p, previous):
    return p["sdk_owner_pid"] > 0 and p["sdk_owner_pid"] != previous["sdk_owner_pid"]


def supervise(binary, out):
    with Run(binary, out / "recovery", initial="slow_acquire") as run:
        first = run.until(lambda p: p["sdk_health"] == "acquiring", 3)
        run.drain(4)
        assert all(p["status"] != 0 for p in run.packets)
        assert not any(owner_changed(p, first) for p in run.packets)
        run.mode("healthy")
        initial = run.until(stable, 3)
        assert initial["sdk_epoch"] == first["sdk_epoch"]
        assert initial["sdk_owner_pid"] == first["sdk_owner_pid"]
        line = [[0, -1, -2, 1, -1, -2]]

        # Bad quaternions and lost VIO callbacks hide a pose that the SDK claims is stable.
        for mode in ("zero_quaternion", "nan_pose", "vio_frozen"):
            run.mode(mode)
            lost = run.until(lambda p: not stable(p), 2)
            assert lost["sdk_epoch"] == initial["sdk_epoch"]
            run.mode("healthy")
            run.until(stable, 2)

        # Repeated IMU timestamps are stale even though the callback counter and stereo advance.
        run.mode("imu_duplicate")
        lost = run.until(lambda p: not stable(p), 2)
        assert lost["imu_count"] > initial["imu_count"]
        recreating = run.until(lambda p: p["sdk_epoch"] != initial["sdk_epoch"], 4)
        assert recreating["sdk_owner_pid"] == initial["sdk_owner_pid"] and not stable(recreating)
        run.mode("healthy")
        recovered = run.until(stable, 4)
        assert recovered["sdk_owner_pid"] == initial["sdk_owner_pid"]
        assert recovered["gen"] > initial["gen"]

        # Getter hangs require a fresh process. L2 hangs in stop require the same escalation.
        for mode, timeout in (("getter_hang", 4), ("freeze_then_hang_stop", 14)):
            run.mode(mode)
            run.until(lambda p: not stable(p), 2)
            lost = run.until(lambda p: p["sdk_health"] == "replacing_owner", timeout)
            assert lost["sdk_owner_pid"] == recovered["sdk_owner_pid"]
            if mode == "freeze_then_hang_stop":
                assert "SDK begin stop" in run.log_path.read_text()
            run.mode("healthy")
            run.until(lambda p: owner_changed(p, recovered), 5)
            new = run.until(stable, 3)
            assert new["gen"] > recovered["gen"]
            assert new["sdk_epoch"] > recovered["sdk_epoch"]
            recovered = new

        # Old scenes and generation-less scenes were rejected. Only the new scene is accepted.
        run.command(gen=initial["gen"], lines=line)
        run.command(lines=line)
        run.command(gen=recovered["gen"], lines=line)
        run.drain(0.3)

        run.mode("reset_hang")
        run.command(cmd="reset_vio")
        resetting = run.until(lambda p: p["sdk_health"] == "recovering", 2)
        assert resetting["sdk_owner_pid"] == recovered["sdk_owner_pid"] and not stable(resetting)
        run.until(lambda p: p["sdk_health"] == "replacing_owner", 4)
        run.mode("healthy")
        new = run.until(lambda p: stable(p) and owner_changed(p, recovered), 7)
        os.kill(new["sdk_owner_pid"], signal.SIGKILL)
        run.until(lambda p: not stable(p), 2)
        run.until(lambda p: stable(p) and owner_changed(p, new), 11)
        max_gap = run.check_heartbeat()

    assert re.search(r"Carina L2 requested \(imu_timeout\)", run.log)
    assert re.search(r"Carina L3 requested \(getter_timeout\)", run.log)
    assert re.search(r"Carina L1 requested \(manual_reset\)", run.log)
    assert re.search(r"udp_rx=1\b", run.log)
    print(f"Recuperación L1/L2/L3, timestamp IMU duplicado, VIO, poses inválidas y escenas: OK (hueco máximo {max_gap} ms)")


def persistent_imu_loss(binary, out):
    with Run(binary, out / "persistent_imu") as run:
        first = run.until(stable, 2)
        run.mode("imu_duplicate")
        l2 = run.until(lambda p: p["sdk_epoch"] != first["sdk_epoch"], 4)
        assert l2["sdk_owner_pid"] == first["sdk_owner_pid"] and not stable(l2)
        # start() returns success on the recreated provider, while IMU timestamps stay frozen.
        run.until(lambda p: p["sdk_health"] == "replacing_owner", 5)
        run.mode("healthy")
        new = run.until(lambda p: stable(p) and owner_changed(p, first), 5)
        assert new["gen"] > first["gen"]

        run.command(cmd="reset_vio")
        l1 = run.until(lambda p: p["sdk_epoch"] != new["sdk_epoch"], 2)
        assert l1["sdk_owner_pid"] == new["sdk_owner_pid"] and not stable(l1)
        reset = run.until(stable, 3)
        assert reset["sdk_owner_pid"] == new["sdk_owner_pid"] and reset["gen"] > new["gen"]
        gap = run.check_heartbeat()

    assert "Carina L3 requested (imu_timeout)" in run.log
    print(f"IMU congelada después de L2 y L1 correcto: OK (hueco máximo {gap} ms)")


def startup_and_stop(binary, out):
    with Run(binary, out / "startup", initial="init_hang") as run:
        first = run.until(lambda p: p["sdk_owner_pid"] > 0, 2)
        run.until(lambda p: p["sdk_health"] == "replacing_owner", 13)
        run.mode("healthy")
        healthy = run.until(stable, 4)
        assert owner_changed(healthy, first)
        max_gap = run.check_heartbeat()
        run.mode("shutdown_hang")
        shutdown = time.monotonic()
    elapsed = time.monotonic() - shutdown
    assert elapsed < 5, elapsed
    assert "shutdown deadline" in run.log
    print(f"Arranque y cierre bloqueados: OK (hueco máximo {max_gap} ms, cierre {elapsed:.2f} s)")


def observe_only(binary, out):
    with Run(binary, out / "observe", observe=True) as run:
        first = run.until(stable, 2)
        run.mode("stereo_frozen")
        run.until(lambda p: p["sdk_health"] == "stereo_timeout", 4)
        run.drain(0.3)
        assert not any(owner_changed(p, first) for p in run.packets)
        assert run.packets[-1]["status"] != 0
        run.mode("healthy")
        assert run.until(stable, 2)["sdk_epoch"] == first["sdk_epoch"]
        run.check_heartbeat()
    assert "Carina L2 requested" not in run.log
    print("Observación sin recuperación y pérdida de estéreo: OK")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("binary", type=Path)
    ap.add_argument("output", type=Path)
    args = ap.parse_args()
    supervise(args.binary.resolve(), args.output)
    persistent_imu_loss(args.binary.resolve(), args.output)
    startup_and_stop(args.binary.resolve(), args.output)
    observe_only(args.binary.resolve(), args.output)

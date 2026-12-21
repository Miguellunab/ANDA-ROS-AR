"""Compara el runtime UNO Q con poses grabadas, sin abrir gafas, cámara, display ni puertos fijos."""

from __future__ import annotations

import argparse
from collections import Counter
from contextlib import closing
import hashlib
import json
from pathlib import Path
import socket
import tempfile
import threading
import time
from typing import Any

import cv2
import numpy as np

from anda_ar_v03.direct_runtime import DEFAULT_PROFILE, DirectSpatialRuntime
from anda_ar_v03.session_io import SessionPlayer


CONTROL_EVENTS = {"FLOOR_CALIBRATED", "FLOOR_CALIBRATED_TOUCH", "HEIGHT_ADJUST"}


def timeline(session: SessionPlayer) -> list[tuple[int, int, dict[str, Any]]]:
    if not session.poses or not session.states:
        raise ValueError(f"Se requieren poses.jsonl y states.jsonl con muestras: {session.root}")
    poses = [int(p["mono_ns"]) for p in session.poses]
    ticks = [int(st["mono_ns"]) for st in session.states]
    clock_offset_ns = 0
    if max(min(poses), min(ticks)) > min(max(poses), max(ticks)):
        # Las sesiones macOS pueden guardar pose nativa y ticks Python en dominios distintos.
        # Cada tick que referencia una pose da una observación del desfase más su antigüedad.
        offsets = [tick - int(st["pose_mono_ns"]) for tick, st in zip(ticks, session.states)
                   if st.get("pose_mono_ns")]
        if not offsets:
            raise ValueError(f"No se pueden alinear los relojes de la sesión: {session.root}")
        clock_offset_ns = sorted(offsets)[len(offsets) // 2]

    items = [(stamp + clock_offset_ns, 0, p) for stamp, p in zip(poses, session.poses)]
    items.extend((int(e["mono_ns"]), 1, e) for e in session.events if e["type"] in CONTROL_EVENTS)
    items.extend((stamp, 2, st) for stamp, st in zip(ticks, session.states))
    return sorted(items, key=lambda item: item[:2])


def apply_control(runtime: DirectSpatialRuntime, packet: dict[str, Any], t: float) -> None:
    payload = packet["payload"]
    core = runtime.spatial_core
    if packet["type"] == "FLOOR_CALIBRATED":
        core.calibrate_standing(t, eye_height_m=payload.get("eye_height_m"))
    elif packet["type"] == "FLOOR_CALIBRATED_TOUCH":
        core.calibrate_floor_touch(t, touch_offset_m=payload.get("touch_offset_m"))
    elif packet["type"] == "HEIGHT_ADJUST":
        core.adjust_floor_height(float(payload["delta"]), t)


def digest_update(digest: Any, value: Any) -> None:
    digest.update((json.dumps(value, separators=(",", ":"), sort_keys=True) + "\n").encode())


def stats(ns: list[int]) -> dict[str, float]:
    if not ns:
        return {}
    return {"mean": round(float(np.mean(ns)) / 1e6, 4),
            "p50": round(float(np.percentile(ns, 50)) / 1e6, 4),
            "p95": round(float(np.percentile(ns, 95)) / 1e6, 4),
            "p99": round(float(np.percentile(ns, 99)) / 1e6, 4)}


def run(session: SessionPlayer, mode: str, work: Path, realtime: bool) -> dict[str, Any]:
    items = timeline(session)
    profile = DEFAULT_PROFILE
    calibration = session.meta.get("calibration")
    if calibration:
        profile = work / "perfil.yaml"
        profile.write_text(json.dumps(calibration), encoding="utf-8")

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sink:
        sink.bind(("127.0.0.1", 0))
        sink.settimeout(2.0)
        runtime = DirectSpatialRuntime(
            profile_path=profile, performance=mode, record_dir=str(work / "salida"),
            udp_rx_port=0, ctrl_udp_port=0, udp_tx_port=sink.getsockname()[1], status_udp_port=0,
        )
        with closing(runtime):
            if realtime and runtime._video_dir is not None:
                runtime._render_thread = threading.Thread(target=runtime._render_loop, daemon=True)
                runtime._render_thread.start()
            return replay(runtime, items, sink, realtime)


def replay(runtime: DirectSpatialRuntime, items: list, sink: socket.socket, realtime: bool) -> dict[str, Any]:
    reference_ns = items[0][0]
    start = time.perf_counter_ns()
    cpu_start = time.process_time_ns()
    state_counts: Counter = Counter()
    phases: dict[str, list[int]] = {"all": [], "visible": [], "transition": []}
    pose_cpu, tick_wall = [], []
    scene_hash = hashlib.sha256()
    first_tick = True
    for stamp, kind, packet in items:
        if realtime:
            wait_s = (start + stamp - reference_ns - time.perf_counter_ns()) * 1e-9
            if wait_s > 0.0:
                time.sleep(wait_s)
        replay_ns = 1_000_000_000 + stamp - reference_ns
        t = replay_ns * 1e-9
        cpu_before = time.thread_time_ns()
        if kind == 0:
            runtime.ingest_pose_packet({**packet, "mono_ns": replay_ns}, t)
            pose_cpu.append(time.thread_time_ns() - cpu_before)
            continue
        if kind == 1:
            apply_control(runtime, packet, t)
            continue

        before = time.perf_counter_ns()
        state = runtime.step_once(t)
        elapsed_cpu = time.thread_time_ns() - cpu_before
        tick_wall.append(time.perf_counter_ns() - before)
        phases["all"].append(elapsed_cpu)
        if state.glasses_visible_lines:
            phases["visible"].append(elapsed_cpu)
        if any(line.is_retiring for line in state.lines_snapshot):
            phases["transition"].append(elapsed_cpu)
        state_counts[state.state_code] += 1
        if first_tick:
            assert json.loads(sink.recv(65535))["cmd"] == "hud"
            first_tick = False
        scene = json.loads(sink.recv(65535))
        if state.state_code in ("TRACKING_LOST", "WAIT_FLOOR_CALIB", "ACTIVE_GAZE_HIDDEN"):
            if scene["quads"]:
                raise RuntimeError(f"Escena no vacía con {state.state_code} en t={t}")
        digest_update(scene_hash, (
            scene, state.state_code, state.visibility_reason, state.tracker_health,
            state.pose_status, state.floor_calib_state, state.z_floor_m, state.track_heading_deg,
            state.motion_state, state.glasses_visible_lines, state.world_lines,
            state.first_visible_dist_m, state.first_visible_oled_v_norm,
            [(line.line_id, line.opacity, line.retire_duration_s) for line in state.lines_snapshot],
        ))

    elapsed_s = (time.perf_counter_ns() - start) / 1e9
    cpu_s = (time.process_time_ns() - cpu_start) / 1e9
    return {
        "states": state_counts, "pose_packets": len(pose_cpu),
        "tick_cpu_ms": {phase: stats(ns) for phase, ns in phases.items()},
        "tick_count": {phase: len(ns) for phase, ns in phases.items()},
        "pose_cpu_ms": stats(pose_cpu), "tick_wall_ms": stats(tick_wall),
        "tick_wall_over_33ms": sum(ns > 33_000_000 for ns in tick_wall),
        "wall_s": round(elapsed_s, 3), "cpu_s": round(cpu_s, 3),
        "dashboard_frames": runtime._render_count, "wire_sha256": scene_hash.hexdigest(),
    }


def event_digest(events: Path) -> str:
    digest = hashlib.sha256()
    with events.open() as source:
        for line in source:
            event = json.loads(line)
            if event["type"].startswith("CORE_"):
                digest_update(digest, (event["type"], event["payload"]))
    return digest.hexdigest()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sessions", nargs="+", type=Path)
    parser.add_argument("--repeat", type=int, default=1)
    parser.add_argument("--realtime", action="store_true", help="Respeta el ritmo grabado y ejecuta el dashboard")
    parser.add_argument("--scratch", type=Path, help="Directorio para las grabaciones temporales del benchmark")
    args = parser.parse_args()
    if args.repeat < 1:
        parser.error("--repeat debe ser positivo")
    cv2.setNumThreads(1)
    results: dict[str, Any] = {"realtime": args.realtime, "sessions": []}
    all_equal = True
    for source in args.sessions:
        session = SessionPlayer(source)
        runs: list[dict[str, Any]] = []
        for trial in range(args.repeat):
            order = ("optimized", "original") if trial % 2 else ("original", "optimized")
            for mode in order:
                with tempfile.TemporaryDirectory(dir=args.scratch, prefix="anda-unoq-bench-") as temp:
                    work = Path(temp)
                    metrics = run(session, mode, work, args.realtime)
                    metrics["events_sha256"] = event_digest(work / "salida" / "events.jsonl")
                    runs.append({"mode": mode, **metrics})
        equivalent = len({(r["wire_sha256"], r["events_sha256"]) for r in runs}) == 1
        all_equal &= equivalent
        results["sessions"].append({"name": source.name, "equivalent": equivalent, "runs": runs})
    print(json.dumps(results, indent=2))
    return 0 if all_equal else 1


if __name__ == "__main__":
    raise SystemExit(main())

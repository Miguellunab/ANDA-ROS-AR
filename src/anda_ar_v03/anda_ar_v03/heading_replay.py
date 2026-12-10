"""Replay fiel de sesiones V0.3.4 para medir la estabilidad del rumbo (sin gafas, sin IA).

Reinyecta poses + IMU agregada grabadas en ``SpatialFloorCore`` en los mismos instantes de
``step()`` que registró ``states.jsonl`` y devuelve la serie de rumbo y las realineaciones.
Sirve para comparar el estimador de rumbo "antes" y "después" sobre datos físicos originales.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Tuple

import numpy as np

from anda_ar_v03.calibration import AndaCalibrationConfig, calibration_from_dict
from anda_ar_v03.pose_buffer import gl_pose_to_ros
from anda_ar_v03.spatial_core import SpatialFloorCore


@dataclass
class HeadingTrace:
    """Serie temporal por step() y eventos de realineación de un replay."""

    t: List[float] = field(default_factory=list)          # segundos desde el primer step (t_rel_s)
    pos: List[Tuple[float, float]] = field(default_factory=list)
    track_deg: List[float] = field(default_factory=list)
    move_deg: List[Optional[float]] = field(default_factory=list)
    head_deg: List[float] = field(default_factory=list)
    v_comp: List[float] = field(default_factory=list)
    motion: List[str] = field(default_factory=list)
    pose_ok: List[bool] = field(default_factory=list)
    health: List[str] = field(default_factory=list)
    state_code: List[str] = field(default_factory=list)
    events: List[Tuple[float, str, str]] = field(default_factory=list)
    realign_t: List[float] = field(default_factory=list)
    realign_deg: List[float] = field(default_factory=list)
    realign_kind: List[str] = field(default_factory=list)


def _read_jsonl(path: Path) -> List[Dict[str, Any]]:
    out: List[Dict[str, Any]] = []
    with path.open("r", encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if line:
                out.append(json.loads(line))
    return out


def load_calibration_from_session(session_dir: Path) -> AndaCalibrationConfig:
    meta = json.loads((session_dir / "meta.json").read_text(encoding="utf-8"))
    return calibration_from_dict(meta["calibration"])


def match_states_to_poses(states: List[Dict[str, Any]], poses: List[Dict[str, Any]]) -> List[int]:
    """Para cada step grabado, índice de la última pose usada (emparejando posición, monótono)."""
    pos = np.array([gl_pose_to_ros(p["pose"])[0][:2] for p in poses], dtype=np.float64)
    out: List[int] = []
    j = 0
    for s in states:
        target = np.asarray(s["pos_ros"][:2], dtype=np.float64)
        best_j, best_d = j, float("inf")
        for k in range(j, min(len(poses), j + 14)):
            d = float(np.linalg.norm(pos[k] - target))
            if d < best_d - 1e-9:
                best_d, best_j = d, k
        if best_d > 1e-3 and s.get("pose_status", 1) != 0:
            best_j = min(len(poses) - 1, j + 2)
        j = best_j
        out.append(j)
    return out


def replay_heading(
    session_dir: str | Path,
    cfg_overrides: Optional[Dict[str, Any]] = None,
    heading_mode: Optional[str] = None,
    t_max_s: Optional[float] = None,
    on_step: Optional[Callable[[float, Any, SpatialFloorCore], None]] = None,
) -> HeadingTrace:
    """Reproduce el pipeline espacial sobre una sesión grabada y devuelve el trazo de rumbo."""
    root = Path(session_dir)
    calib = load_calibration_from_session(root)
    for key, val in (cfg_overrides or {}).items():
        setattr(calib.spatial_dev, key, val)

    states = _read_jsonl(root / "states.jsonl")
    poses = _read_jsonl(root / "poses.jsonl")
    events = _read_jsonl(root / "events.jsonl") if (root / "events.jsonl").is_file() else []
    mode_events = [
        (int(e["mono_ns"]), str((e.get("payload") or {}).get("mode")))
        for e in events
        if e.get("type") == "HEADING_MODE"
    ]

    est_events = [
        (int(e["mono_ns"]), str((e.get("payload") or {}).get("estimator")))
        for e in events
        if e.get("type") == "HEADING_ESTIMATOR"
    ]
    core = SpatialFloorCore(calib, auto_calibrate_on_lock=True, heading_mode=heading_mode)
    idx_map = match_states_to_poses(states, poses)

    trace = HeadingTrace()
    next_pose = 0
    t0_state = float(states[0]["mono_ns"]) * 1e-9 - float(states[0]["t_rel_s"])
    mi = 0
    ei = 0
    for s, jmax in zip(states, idx_map):
        t_now = float(s["mono_ns"]) * 1e-9
        t_rel = float(s["t_rel_s"])
        if t_max_s is not None and t_rel > t_max_s:
            break
        while mi < len(mode_events) and mode_events[mi][0] <= int(s["mono_ns"]):
            if heading_mode is None and mode_events[mi][1] in ("move_aligned", "locked", "hybrid_preview"):
                core.cfg.heading_mode = mode_events[mi][1]
            mi += 1
        # Conmutaciones en vivo [E] grabadas en la sesion (solo si no se fuerza un estimador por override)
        while ei < len(est_events) and est_events[ei][0] <= int(s["mono_ns"]):
            if "heading_estimator" not in (cfg_overrides or {}) and est_events[ei][1] in ("legacy", "gait_cycle"):
                core.set_heading_estimator(est_events[ei][1], t_now)
            ei += 1
        while next_pose <= jmax:
            pkt = poses[next_pose]
            next_pose += 1
            core.ingest_gl_pose(pkt["pose"], int(pkt["mono_ns"]), int(pkt.get("gen", 1)), int(pkt.get("status", 1)), t_now, imu_6=pkt.get("imu"))
            agg = pkt.get("imu_agg")
            if agg and len(agg) == 6:
                core.ingest_imu_agg(agg[:3], float(agg[3]), float(agg[4]), int(agg[5]), t_now)
        st = core.step(t_now)
        if on_step is not None:
            on_step(t_rel, st, core)
        trace.t.append(t_rel)
        trace.pos.append((float(st.pos_ros[0]), float(st.pos_ros[1])))
        trace.track_deg.append(float(st.track_heading_deg))
        trace.move_deg.append(None if st.move_heading_deg is None else float(st.move_heading_deg))
        trace.head_deg.append(float(st.head_yaw_deg))
        trace.v_comp.append(float(st.v_comp_mps))
        trace.motion.append(str(st.motion_state))
        trace.pose_ok.append(int(st.pose_status) == 0)
        trace.health.append(str(st.tracker_health))
        trace.state_code.append(str(st.state_code))
        for ev in core.drain_logged_events():
            trace.events.append((t_rel, ev.kind, ev.detail))
            if ev.kind in ("TRACK_REALIGNED_TO_MOVE", "TRACK_ANTICIPATED_GAZE"):
                trace.realign_t.append(t_rel)
                try:
                    trace.realign_deg.append(float(ev.detail.split("hdg=")[1].split("deg")[0]))
                except Exception:
                    trace.realign_deg.append(float("nan"))
                trace.realign_kind.append(ev.kind)
    del t0_state
    return trace


def first_tracking_loss_s(session_dir: str | Path) -> Optional[float]:
    """Instante (t_rel_s) del primer paso a tracking perdido tras haber estado válido; None si no hay."""
    seen_ok = False
    for s in _read_jsonl(Path(session_dir) / "states.jsonl"):
        ok = int(s.get("pose_status", 1)) == 0
        if ok:
            seen_ok = True
        elif seen_ok:
            return float(s["t_rel_s"])
    return None


def replay_heading_poses_only(
    session_dir: str | Path,
    cfg_overrides: Optional[Dict[str, Any]] = None,
    heading_mode: Optional[str] = None,
    step_hz: float = 30.303,
    calib: Optional[AndaCalibrationConfig] = None,
    on_step: Optional[Callable[[float, Any, SpatialFloorCore], None]] = None,
    poses: Optional[List[Dict[str, Any]]] = None,
) -> HeadingTrace:
    """Replay para grabaciones sin ``states.jsonl`` (p. ej. benchmarks B01-B04 de V0.3.0).

    Ejecuta ``step()`` en una rejilla regular (~30.3 Hz, la cadencia de planificación en vivo) y usa la
    IMU agregada si existe o la muestra IMU cruda del paquete (igual que el nodo).
    """
    root = Path(session_dir)
    if calib is None:
        meta_p = root / "meta.json"
        meta = json.loads(meta_p.read_text(encoding="utf-8")) if meta_p.is_file() else {}
        calib = calibration_from_dict(meta["calibration"]) if "calibration" in meta else AndaCalibrationConfig()
    for key, val in (cfg_overrides or {}).items():
        setattr(calib.spatial_dev, key, val)
    if poses is None:
        poses = _read_jsonl(root / "poses.jsonl")
    core = SpatialFloorCore(calib, auto_calibrate_on_lock=True, heading_mode=heading_mode)
    trace = HeadingTrace()
    if not poses:
        return trace
    t0 = int(poses[0]["mono_ns"])
    period = 1.0 / float(step_hz)
    next_step = period
    for pkt in poses:
        now_s = (int(pkt["mono_ns"]) - t0) * 1e-9
        imu = pkt.get("imu")
        core.ingest_gl_pose(pkt["pose"], int(pkt["mono_ns"]), int(pkt.get("gen", 1)), int(pkt.get("status", 1)), now_s, imu_6=imu)
        agg = pkt.get("imu_agg")
        if agg and len(agg) == 6:
            core.ingest_imu_agg(agg[:3], float(agg[3]), float(agg[4]), int(agg[5]), now_s)
        elif imu and len(imu) == 6:
            core.ingest_imu_sample(imu, now_s)
        while now_s >= next_step:
            st = core.step(next_step)
            if on_step is not None:
                on_step(next_step, st, core)
            trace.t.append(next_step)
            trace.pos.append((float(st.pos_ros[0]), float(st.pos_ros[1])))
            trace.track_deg.append(float(st.track_heading_deg))
            trace.move_deg.append(None if st.move_heading_deg is None else float(st.move_heading_deg))
            trace.head_deg.append(float(st.head_yaw_deg))
            trace.v_comp.append(float(st.v_comp_mps))
            trace.motion.append(str(st.motion_state))
            trace.pose_ok.append(int(st.pose_status) == 0)
            trace.health.append(str(st.tracker_health))
            trace.state_code.append(str(st.state_code))
            for ev in core.drain_logged_events():
                trace.events.append((next_step, ev.kind, ev.detail))
                if ev.kind in ("TRACK_REALIGNED_TO_MOVE", "TRACK_ANTICIPATED_GAZE"):
                    trace.realign_t.append(next_step)
                    try:
                        trace.realign_deg.append(float(ev.detail.split("hdg=")[1].split("deg")[0]))
                    except Exception:
                        trace.realign_deg.append(float("nan"))
                    trace.realign_kind.append(ev.kind)
            next_step += period
    return trace


def logged_trace(session_dir: str | Path) -> HeadingTrace:
    """Trazo tal como se registró en vivo (states.jsonl + eventos de realineación)."""
    root = Path(session_dir)
    states = _read_jsonl(root / "states.jsonl")
    tr = HeadingTrace()
    prev: Optional[float] = None
    for s in states:
        tr.t.append(float(s["t_rel_s"]))
        tr.pos.append((float(s["pos_ros"][0]), float(s["pos_ros"][1])))
        tr.track_deg.append(float(s["track_heading_deg"]))
        mv = s.get("move_heading_deg")
        tr.move_deg.append(None if mv is None else float(mv))
        tr.head_deg.append(float(s["head_yaw_deg"]))
        tr.v_comp.append(float(s["v_comp_mps"]))
        tr.motion.append(str(s["motion_state"]))
        tr.pose_ok.append(int(s.get("pose_status", 1)) == 0)
        cur = float(s["track_heading_deg"])
        if prev is not None and abs(((cur - prev + 180.0) % 360.0) - 180.0) > 0.05 and tr.pose_ok[-1]:
            tr.realign_t.append(float(s["t_rel_s"]))
            tr.realign_deg.append(cur)
            tr.realign_kind.append("TRACK_REALIGNED_TO_MOVE")
        prev = cur
    return tr


def wrap_deg(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


def realign_count(tr: HeadingTrace, t0: float, t1: float) -> int:
    return sum(1 for t in tr.realign_t if t0 <= t <= t1)


def track_series(tr: HeadingTrace) -> Tuple[np.ndarray, np.ndarray]:
    return np.asarray(tr.t, dtype=np.float64), np.asarray(tr.track_deg, dtype=np.float64)


__all__ = [
    "HeadingTrace",
    "replay_heading",
    "replay_heading_poses_only",
    "logged_trace",
    "first_tracking_loss_s",
    "realign_count",
    "wrap_deg",
    "match_states_to_poses",
]
_ = math

"""Auditoría de sesiones reales VITURE y benchmark físico para ANDA V0.3.1 (sin IA)."""

from __future__ import annotations

import argparse
from collections import Counter, defaultdict
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np

from anda_ar_v03.calibration import AndaCalibrationConfig, load_calibration_config
from anda_ar_v03.pose_buffer import PoseBuffer, PoseSample, gl_pose_to_ros
from anda_ar_v03.session_io import SessionPlayer
from anda_ar_v03.spatial_core import SpatialFloorCore, SpatialStatus


@dataclass
class TrackingLossInterval:
    t_start_s: float
    t_end_s: float
    duration_s: float
    reason: str


@dataclass
class LineDropInterval:
    t_start_s: float
    t_end_s: float
    duration_s: float
    kind: str  # "WORLD_EMPTY" | "GLASSES_OUT_OF_FOV"
    cause: str


@dataclass
class SessionIntegrityReport:
    session_name: str
    duration_s: float
    poses_total: int
    poses_stable: int
    pose_stable_pct: float
    pose_rate_hz: float
    pose_dt_median_ms: float
    pose_gaps_gt_50ms: int
    non_monotonic_poses: int
    frames_total: int
    frame_rate_hz: float
    frame_dt_median_ms: float
    frame_gaps_gt_200ms: int
    non_monotonic_frames: int
    rgb_pose_matched: int
    rgb_pose_match_pct: float
    sync_median_ms: float
    sync_p95_ms: float
    sync_max_ms: float
    tracking_losses: List[TrackingLossInterval]


@dataclass
class SpatialBenchmarkReport:
    integrity: SessionIntegrityReport
    heading_mode: str
    auto_calibrate: bool
    calib_at_s: Optional[float]
    eval_frames: int
    states: Dict[str, int]
    total_distance_m: float
    pitch_min_deg: float
    pitch_max_deg: float
    height_min_m: Optional[float]
    height_max_m: Optional[float]
    max_abs_head_vs_move_deg: Optional[float]
    looking_down_frames: int
    looking_down_glasses_visible_pct: float
    looking_down_rgb_visible_pct: float
    unique_line_ids: int
    max_world_drift_mm: float
    max_angle_drift_deg: float
    mean_line_lifetime_s: float
    unexpected_drops: int
    drop_intervals: List[LineDropInterval]
    event_counts: Dict[str, int]


def audit_session_integrity(player: SessionPlayer) -> SessionIntegrityReport:
    """Audita integridad de pose, timestamps RGB, sincronización y pérdidas de seguimiento."""
    poses = player.poses
    frames = player.frames

    t0_ns: Optional[int] = None
    if poses:
        t0_ns = int(poses[0].get("mono_ns", 0))
    if frames:
        f0 = int(frames[0].get("capture_mono_ns", 0))
        t0_ns = f0 if t0_ns is None else min(t0_ns, f0)
    if t0_ns is None:
        t0_ns = 0

    pose_dts_ms: List[float] = []
    pose_gaps = 0
    non_mono_poses = 0
    poses_stable = 0
    prev_p_ns: Optional[int] = None
    buf = PoseBuffer(max_age_s=3600.0, max_samples=max(1000, len(poses) + 10))

    losses: List[TrackingLossInterval] = []
    loss_start_s: Optional[float] = None
    loss_reason = ""
    prev_gen: Optional[int] = None

    for p in poses:
        ns = int(p.get("mono_ns", 0))
        t_s = (ns - t0_ns) * 1e-9
        status = int(p.get("status", 1))
        gen = int(p.get("gen", 1))
        if status == 0:
            poses_stable += 1
        if prev_p_ns is not None:
            dt_ms = (ns - prev_p_ns) * 1e-6
            if dt_ms < 0.0:
                non_mono_poses += 1
            else:
                pose_dts_ms.append(dt_ms)
                if dt_ms > 50.0:
                    pose_gaps += 1
        prev_p_ns = ns

        pose_gl = p.get("pose")
        if pose_gl and len(pose_gl) == 7:
            pos_ros, quat_ros = gl_pose_to_ros(pose_gl)
            buf.push(PoseSample(mono_ns=ns, recenter_gen=gen, status=status, pos_ros=pos_ros, quat_ros_xyzw=quat_ros))

        is_lost = status != 0
        if is_lost:
            if loss_start_s is None:
                loss_start_s = t_s
                loss_reason = f"status={status}"
        else:
            if loss_start_s is not None:
                losses.append(
                    TrackingLossInterval(
                        t_start_s=round(loss_start_s, 3),
                        t_end_s=round(t_s, 3),
                        duration_s=round(max(0.0, t_s - loss_start_s), 3),
                        reason=loss_reason,
                    )
                )
                loss_start_s = None
            if prev_gen is not None and gen != prev_gen:
                losses.append(
                    TrackingLossInterval(
                        t_start_s=round(t_s, 3),
                        t_end_s=round(t_s, 3),
                        duration_s=0.0,
                        reason=f"recenter_gen {prev_gen}->{gen}",
                    )
                )
        prev_gen = gen

    if loss_start_s is not None and poses:
        t_end = (int(poses[-1].get("mono_ns", t0_ns)) - t0_ns) * 1e-9
        losses.append(
            TrackingLossInterval(
                t_start_s=round(loss_start_s, 3),
                t_end_s=round(t_end, 3),
                duration_s=round(max(0.0, t_end - loss_start_s), 3),
                reason=loss_reason,
            )
        )

    frame_dts_ms: List[float] = []
    frame_gaps = 0
    non_mono_frames = 0
    prev_f_ns: Optional[int] = None
    sync_errors_ms: List[float] = []
    matched_frames = 0

    for f in frames:
        fns = int(f.get("capture_mono_ns", 0))
        if prev_f_ns is not None:
            dt_ms = (fns - prev_f_ns) * 1e-6
            if dt_ms < 0.0:
                non_mono_frames += 1
            else:
                frame_dts_ms.append(dt_ms)
                if dt_ms > 200.0:
                    frame_gaps += 1
        prev_f_ns = fns

        hit = buf.lookup(fns, expected_gen=None)
        if hit is not None:
            matched_frames += 1
            sync_errors_ms.append(float(hit[2]))

    dur_s = 0.0
    if len(poses) >= 2:
        dur_s = max(dur_s, (int(poses[-1]["mono_ns"]) - int(poses[0]["mono_ns"])) * 1e-9)
    if len(frames) >= 2:
        dur_s = max(dur_s, (int(frames[-1]["capture_mono_ns"]) - int(frames[0]["capture_mono_ns"])) * 1e-9)

    pose_rate = (len(poses) / dur_s) if dur_s > 1e-6 else 0.0
    frame_rate = (len(frames) / dur_s) if dur_s > 1e-6 else 0.0
    stable_pct = (100.0 * poses_stable / len(poses)) if poses else 0.0
    match_pct = (100.0 * matched_frames / len(frames)) if frames else 0.0

    return SessionIntegrityReport(
        session_name=player.root.name,
        duration_s=round(dur_s, 2),
        poses_total=len(poses),
        poses_stable=poses_stable,
        pose_stable_pct=round(stable_pct, 1),
        pose_rate_hz=round(pose_rate, 1),
        pose_dt_median_ms=round(float(np.median(pose_dts_ms)), 2) if pose_dts_ms else 0.0,
        pose_gaps_gt_50ms=pose_gaps,
        non_monotonic_poses=non_mono_poses,
        frames_total=len(frames),
        frame_rate_hz=round(frame_rate, 1),
        frame_dt_median_ms=round(float(np.median(frame_dts_ms)), 2) if frame_dts_ms else 0.0,
        frame_gaps_gt_200ms=frame_gaps,
        non_monotonic_frames=non_mono_frames,
        rgb_pose_matched=matched_frames,
        rgb_pose_match_pct=round(match_pct, 1),
        sync_median_ms=round(float(np.median(sync_errors_ms)), 2) if sync_errors_ms else 0.0,
        sync_p95_ms=round(float(np.percentile(sync_errors_ms, 95)), 2) if sync_errors_ms else 0.0,
        sync_max_ms=round(float(np.max(sync_errors_ms)), 2) if sync_errors_ms else 0.0,
        tracking_losses=losses,
    )


def _classify_drop_cause(st: SpatialStatus) -> str:
    if st.state_code == "TRACKING_LOST":
        return "TRACKING_LOST"
    if st.state_code == "WAIT_FLOOR_CALIB":
        return "WAIT_FLOOR_CALIB"
    if st.world_lines == 0:
        return "UNEXPECTED_DROP"
    if st.ypr_deg[1] < 15.0:
        return "LOOKING_UP"
    if abs(st.head_vs_track_deg) > 22.0:
        return "LOOKING_AWAY"
    return "UNEXPECTED_DROP"


def evaluate_spatial_session(
    session_dir: str | Path,
    calib: AndaCalibrationConfig,
    calib_at_s: Optional[float] = None,
    auto_calibrate: bool = True,
    heading_mode: Optional[str] = None,
    show_grid: bool = False,
    save_video: Optional[Path] = None,
    save_snapshot: Optional[Path] = None,
    show: bool = False,
    max_frames: int = 0,
) -> SpatialBenchmarkReport:
    """Ejecuta SpatialFloorCore sobre una sesión real grabada y mide estabilidad física."""
    from anda_ar_v03.dev_dashboard import compose_spatial_dashboard

    player = SessionPlayer(session_dir)
    integrity = audit_session_integrity(player)

    core = SpatialFloorCore(
        calib,
        auto_calibrate_on_lock=auto_calibrate,
        heading_mode=heading_mode,
        show_tile_grid=show_grid,
    )

    state_counts: Counter[str] = Counter()
    line_centers: Dict[int, List[np.ndarray]] = defaultdict(list)
    line_angles: Dict[int, List[float]] = defaultdict(list)
    line_times: Dict[int, List[float]] = defaultdict(list)

    pitches: List[float] = []
    heights: List[float] = []
    head_move_diffs: List[float] = []
    looking_down_frames = 0
    looking_down_glasses_vis = 0
    looking_down_rgb_vis = 0
    eval_frames = 0
    unexpected_drops = 0

    drop_intervals: List[LineDropInterval] = []
    active_drop: Optional[Tuple[float, str, str]] = None  # (t_start, kind, cause)

    calib_done = calib_at_s is None
    t0_ns: Optional[int] = None
    last_status: Optional[SpatialStatus] = None
    writer: Optional[cv2.VideoWriter] = None
    best_snap = None
    best_score = -1.0
    last_dash = None

    def _record_step(st: SpatialStatus, now_s: float) -> None:
        nonlocal active_drop, unexpected_drops
        for ln in st.lines_snapshot:
            line_centers[ln.line_id].append(ln.center_xy.copy())
            line_angles[ln.line_id].append(math.atan2(float(ln.tangent_xy[1]), float(ln.tangent_xy[0])))
            line_times[ln.line_id].append(now_s)

        if st.pose_status == 0:
            pitches.append(float(st.ypr_deg[1]))
            if st.current_height_above_floor_m is not None:
                heights.append(float(st.current_height_above_floor_m))
            if st.head_vs_move_deg is not None:
                head_move_diffs.append(abs(float(st.head_vs_move_deg)))

        has_vis = st.glasses_visible_lines > 0
        if not has_vis:
            kind = "WORLD_EMPTY" if st.world_lines == 0 else "GLASSES_OUT_OF_FOV"
            cause = _classify_drop_cause(st)
            if cause == "UNEXPECTED_DROP" and st.ypr_deg[1] >= 15.0:
                unexpected_drops += 1
            if active_drop is None:
                active_drop = (now_s, kind, cause)
            elif active_drop[2] != cause:
                drop_intervals.append(
                    LineDropInterval(
                        t_start_s=round(active_drop[0], 3),
                        t_end_s=round(now_s, 3),
                        duration_s=round(max(0.0, now_s - active_drop[0]), 3),
                        kind=active_drop[1],
                        cause=active_drop[2],
                    )
                )
                active_drop = (now_s, kind, cause)
        elif active_drop is not None:
            drop_intervals.append(
                LineDropInterval(
                    t_start_s=round(active_drop[0], 3),
                    t_end_s=round(now_s, 3),
                    duration_s=round(max(0.0, now_s - active_drop[0]), 3),
                    kind=active_drop[1],
                    cause=active_drop[2],
                )
            )
            active_drop = None

    last_t_s = 0.0
    try:
        for kind, mono_ns, payload in player.iter_events():
            if t0_ns is None:
                t0_ns = mono_ns
            now_s = (mono_ns - t0_ns) * 1e-9
            last_t_s = now_s

            if not calib_done and calib_at_s is not None and now_s >= calib_at_s:
                if core.calibrate_standing(now_s):
                    calib_done = True

            if kind == "event":
                etype = str(payload.get("type", ""))
                ep = payload.get("payload") or {}
                if etype == "FLOOR_CALIBRATED":
                    core.calibrate_standing(now_s, eye_height_m=ep.get("eye_height_m"))
                elif etype == "FLOOR_CALIBRATED_TOUCH":
                    core.calibrate_floor_touch(now_s, touch_offset_m=ep.get("touch_offset_m"))
                elif etype == "HEIGHT_ADJUST":
                    if "delta" in ep:
                        core.adjust_floor_height(float(ep["delta"]), now_s)
                elif etype == "HEADING_MODE":
                    mode_val = ep.get("mode")
                    if mode_val in ("move_aligned", "locked"):
                        core.cfg.heading_mode = mode_val
                continue

            if kind == "pose":
                pose = payload.get("pose")
                if not pose or len(pose) != 7:
                    continue
                status = int(payload.get("status", 1))
                gen = int(payload.get("gen", 1))
                core.ingest_gl_pose(pose, mono_ns, gen, status, now_s)
                if not player.frames:
                    st = core.step(now_s)
                    last_status = st
                    state_counts[st.state_code] += 1
                    eval_frames += 1
                    _record_step(st, now_s)
                continue

            bgr = player.load_frame_bgr(payload)
            if bgr is None:
                continue
            pw, ph = int(calib.gait.process_width), int(calib.gait.process_height)
            proc = cv2.resize(bgr, (pw, ph), interpolation=cv2.INTER_AREA) if (bgr.shape[1] != pw or bgr.shape[0] != ph) else bgr
            core.ingest_rgb_frame(proc, mono_ns)
            st = core.step(now_s)
            last_status = st
            eval_frames += 1
            state_counts[st.state_code] += 1
            _record_step(st, now_s)

            if st.pose_status == 0 and st.ypr_deg[1] >= 15.0:
                looking_down_frames += 1
                if st.glasses_visible_lines > 0:
                    looking_down_glasses_vis += 1
                if st.rgb_visible_lines > 0:
                    looking_down_rgb_vis += 1

            need_dash = (save_video is not None) or (save_snapshot is not None) or show
            if need_dash:
                dash = compose_spatial_dashboard(core, st, recording=False)
                last_dash = dash
                score = (10.0 * st.glasses_visible_lines) + (2.0 * st.rgb_visible_lines) + (0.5 if st.pose_status == 0 else 0.0)
                if score >= best_score:
                    best_score = score
                    best_snap = dash.copy()

                if save_video is not None:
                    if writer is None:
                        save_video.parent.mkdir(parents=True, exist_ok=True)
                        h, w = dash.shape[:2]
                        writer = cv2.VideoWriter(str(save_video), cv2.VideoWriter_fourcc(*"mp4v"), 15.0, (w, h))
                    writer.write(dash)

                if show:
                    cv2.imshow("ANDA V0.3.1 Spatial Replay", dash)
                    k = cv2.waitKey(30) & 0xFF
                    if k in (27, ord("q"), ord("Q")):
                        break

            if max_frames > 0 and eval_frames >= max_frames:
                break
    finally:
        if writer is not None:
            writer.release()
        if show:
            cv2.destroyAllWindows()

    if active_drop is not None:
        drop_intervals.append(
            LineDropInterval(
                t_start_s=round(active_drop[0], 3),
                t_end_s=round(last_t_s, 3),
                duration_s=round(max(0.0, last_t_s - active_drop[0]), 3),
                kind=active_drop[1],
                cause=active_drop[2],
            )
        )

    if save_snapshot is not None:
        snap = best_snap if best_snap is not None else last_dash
        if snap is not None:
            save_snapshot.parent.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(save_snapshot), snap)

    max_drift_mm = 0.0
    max_ang_deg = 0.0
    lifetimes: List[float] = []
    for lid, pts in line_centers.items():
        ts = line_times[lid]
        if len(ts) >= 2:
            lifetimes.append(ts[-1] - ts[0])
        if len(pts) >= 2:
            arr = np.asarray(pts, dtype=np.float64)
            drift_m = float(np.max(np.linalg.norm(arr - arr[0], axis=1)))
            max_drift_mm = max(max_drift_mm, drift_m * 1000.0)
            a0 = line_angles[lid][0]
            for a in line_angles[lid][1:]:
                da = abs(math.degrees((a - a0 + math.pi) % (2.0 * math.pi) - math.pi))
                max_ang_deg = max(max_ang_deg, da)

    ev_counts = Counter(ev.kind for ev in core.events)
    ld_glasses_pct = (100.0 * looking_down_glasses_vis / looking_down_frames) if looking_down_frames > 0 else 0.0
    ld_rgb_pct = (100.0 * looking_down_rgb_vis / looking_down_frames) if looking_down_frames > 0 else 0.0

    return SpatialBenchmarkReport(
        integrity=integrity,
        heading_mode=core.cfg.heading_mode,
        auto_calibrate=auto_calibrate,
        calib_at_s=calib_at_s,
        eval_frames=eval_frames,
        states=dict(state_counts),
        total_distance_m=round(core.total_distance_m, 3),
        pitch_min_deg=round(min(pitches), 1) if pitches else 0.0,
        pitch_max_deg=round(max(pitches), 1) if pitches else 0.0,
        height_min_m=round(min(heights), 3) if heights else None,
        height_max_m=round(max(heights), 3) if heights else None,
        max_abs_head_vs_move_deg=round(max(head_move_diffs), 1) if head_move_diffs else None,
        looking_down_frames=looking_down_frames,
        looking_down_glasses_visible_pct=round(ld_glasses_pct, 1),
        looking_down_rgb_visible_pct=round(ld_rgb_pct, 1),
        unique_line_ids=len(line_centers),
        max_world_drift_mm=round(max_drift_mm, 3),
        max_angle_drift_deg=round(max_ang_deg, 3),
        mean_line_lifetime_s=round(float(np.mean(lifetimes)), 2) if lifetimes else 0.0,
        unexpected_drops=unexpected_drops,
        drop_intervals=drop_intervals,
        event_counts=dict(ev_counts),
    )


def discover_sessions(target: Path) -> List[Path]:
    """Devuelve lista de carpetas de sesión válidas (contienen poses.jsonl)."""
    if (target / "poses.jsonl").is_file():
        return [target]
    sessions: List[Path] = []
    if target.is_dir():
        for child in sorted(target.iterdir()):
            if child.is_dir() and (child / "poses.jsonl").is_file():
                sessions.append(child)
    return sessions


def format_report_text(rep: SpatialBenchmarkReport) -> str:
    ig = rep.integrity
    lines = [
        f"=== ANDA V0.3.1 Spatial Benchmark: {ig.session_name} ===",
        f"Grabacion   : {ig.duration_s:.2f}s | Poses={ig.poses_total} ({ig.pose_rate_hz:.1f}Hz, stable={ig.pose_stable_pct:.1f}%, gaps>50ms={ig.pose_gaps_gt_50ms}, non_mono={ig.non_monotonic_poses})",
        f"RGB & Sync  : Frames={ig.frames_total} ({ig.frame_rate_hz:.1f}Hz, gaps>200ms={ig.frame_gaps_gt_200ms}, non_mono={ig.non_monotonic_frames}) | matched={ig.rgb_pose_matched}/{ig.frames_total} ({ig.rgb_pose_match_pct:.1f}%) | sync med/p95/max={ig.sync_median_ms:.1f}/{ig.sync_p95_ms:.1f}/{ig.sync_max_ms:.1f} ms",
        f"Tracking    : {len(ig.tracking_losses)} perdida(s) -> {[(x.t_start_s, x.t_end_s, x.reason) for x in ig.tracking_losses]}",
        f"Nucleo V031 : mode={rep.heading_mode} | calib_at_s={rep.calib_at_s} | states={rep.states}",
        f"Geometria   : dist={rep.total_distance_m:.2f}m | pitch=[{rep.pitch_min_deg:+.1f}, {rep.pitch_max_deg:+.1f}] deg | H=[{rep.height_min_m}, {rep.height_max_m}] m | max|head-move|={rep.max_abs_head_vs_move_deg} deg",
        f"Anclaje     : unique_ids={rep.unique_line_ids} | max_drift={rep.max_world_drift_mm:.3f} mm | max_ang_drift={rep.max_angle_drift_deg:.3f} deg | mean_life={rep.mean_line_lifetime_s:.2f}s",
        f"Visibilidad : mirando_abajo(>=15deg)={rep.looking_down_frames}f -> gafas_vis={rep.looking_down_glasses_visible_pct:.1f}% | rgb_vis={rep.looking_down_rgb_visible_pct:.1f}% | unexpected_drops={rep.unexpected_drops}",
        f"Desaparic.  : {[(d.t_start_s, d.t_end_s, d.cause) for d in rep.drop_intervals]}",
    ]
    return "\n".join(lines)


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Benchmark y auditoría física sobre sesiones reales VITURE (ANDA V0.3.1)")
    parser.add_argument("path", type=Path, help="Sesión grabada o carpeta con múltiples sesiones")
    parser.add_argument(
        "--calibration",
        type=Path,
        default=Path("/Volumes/HumanDev/ANDA-ROS-AR/config/v030/viture_calibration.yaml"),
    )
    parser.add_argument("--calib-at-s", type=float, default=None, help="Segundo en que simular pulsado de calibración de suelo [C]")
    parser.add_argument("--wait-calib", action="store_true", help="No calibrar automáticamente al primer lock")
    parser.add_argument("--lock-heading", action="store_true", help="Bloquear orientación de la pista")
    parser.add_argument("--grid", action="store_true", help="Activar rejilla de suelo")
    parser.add_argument("--save-json", type=Path, default=None, help="Guardar reporte JSON completo")
    parser.add_argument("--save-md", type=Path, default=None, help="Guardar resumen Markdown")
    args = parser.parse_args(argv)

    sessions = discover_sessions(args.path)
    if not sessions:
        print(f"ERROR: No se encontraron sesiones con poses.jsonl en {args.path}")
        return 1

    calib = load_calibration_config(args.calibration)
    heading_mode = "locked" if args.lock_heading else None

    reports: List[SpatialBenchmarkReport] = []
    for sess in sessions:
        rep = evaluate_spatial_session(
            sess,
            calib=calib,
            calib_at_s=args.calib_at_s,
            auto_calibrate=not args.wait_calib,
            heading_mode=heading_mode,
            show_grid=args.grid,
        )
        reports.append(rep)
        print(format_report_text(rep))
        print()

    if args.save_json is not None:
        args.save_json.parent.mkdir(parents=True, exist_ok=True)
        args.save_json.write_text(
            json.dumps([asdict(r) for r in reports], indent=2, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
        print(f"JSON guardado en: {args.save_json}")

    if args.save_md is not None:
        args.save_md.parent.mkdir(parents=True, exist_ok=True)
        md_lines = [
            "# Benchmark Real VITURE — ANDA V0.3.1\n",
            "| Sesión | Dur (s) | Poses OK (%) | Sync med (ms) | Dist (m) | IDs | Deriva máx (mm) | Mirando abajo vis gafas (%) | Drops inesperados |",
            "| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
        ]
        for r in reports:
            ig = r.integrity
            md_lines.append(
                f"| `{ig.session_name}` | {ig.duration_s:.2f} | {ig.pose_stable_pct:.1f}% | {ig.sync_median_ms:.1f} | "
                f"{r.total_distance_m:.2f} | {r.unique_line_ids} | {r.max_world_drift_mm:.3f} | "
                f"{r.looking_down_glasses_visible_pct:.1f}% | {r.unexpected_drops} |"
            )
        args.save_md.write_text("\n".join(md_lines) + "\n", encoding="utf-8")
        print(f"Markdown guardado en: {args.save_md}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())

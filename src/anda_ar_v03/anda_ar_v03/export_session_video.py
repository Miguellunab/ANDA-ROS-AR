"""Exportador de sesiones grabadas ANDA V0.3.3 a vídeo MP4 sincronizado."""

from __future__ import annotations

import argparse
from collections import deque
from dataclasses import dataclass
import json
import math
from pathlib import Path
import re
from typing import Any, Deque, Dict, List, Optional, Tuple

import cv2
import numpy as np

from anda_ar_v03.calibration import AndaCalibrationConfig, calibration_from_dict
from anda_ar_v03.dev_dashboard import compose_preview_dashboard
from anda_ar_v03.live_video import mux_audio_into_mp4
from anda_ar_v03.pose_buffer import PoseBuffer, PoseSample, gl_pose_to_ros, ros_quat_to_ypr_deg
from anda_ar_v03.session_io import SessionPlayer
from anda_ar_v03.spatial_core import SpatialEvent, SpatialLine, SpatialStatus


DEFAULT_RECORDINGS_ROOT = Path("/Volumes/HumanDev/ANDA/ANDA-V033-Recordings")


def _fmt_mmss(sec: float) -> str:
    s = max(0.0, float(sec))
    mins = int(s // 60)
    rem = s - 60 * mins
    return f"{mins:02d}:{rem:04.1f}"


class _RecordedRenderContext:
    """Adaptador mínimo para reutilizar compose_preview_dashboard sobre datos grabados."""

    def __init__(self, calib: AndaCalibrationConfig) -> None:
        self.calib = calib
        self.pose_buffer = PoseBuffer(max_age_s=4.0, max_samples=480)
        self.latest_rgb_bgr: Optional[np.ndarray] = None
        self.latest_rgb_mono_ns: int = 0
        self.calib_origin_xy: Optional[np.ndarray] = None
        self.trail_xy: Deque[np.ndarray] = deque(maxlen=240)
        self._last_trail_xy: Optional[np.ndarray] = None

    def push_pose(self, pkt: Dict[str, Any]) -> Optional[PoseSample]:
        pose = pkt.get("pose")
        if not pose or len(pose) != 7:
            return None
        pos_ros, quat_ros = gl_pose_to_ros(pose)
        sample = PoseSample(
            mono_ns=int(pkt.get("mono_ns", 0)),
            recenter_gen=int(pkt.get("gen", 1)),
            status=int(pkt.get("status", 1)),
            pos_ros=pos_ros,
            quat_ros_xyzw=quat_ros,
        )
        self.pose_buffer.push(sample)
        if sample.status == 0:
            xy = pos_ros[:2].copy()
            if self.calib_origin_xy is None:
                self.calib_origin_xy = xy.copy()
            if self._last_trail_xy is None or float(np.linalg.norm(xy - self._last_trail_xy)) >= 0.04:
                self._last_trail_xy = xy
                self.trail_xy.append(xy)
        return sample


def _estimate_clock_offset_ns(
    poses: List[Dict[str, Any]],
    frames: List[Dict[str, Any]],
    states: List[Dict[str, Any]],
) -> int:
    """Estima (pose_mono_ns - state_mono_ns) cuando C++ steady_clock y Python monotonic_ns difieren."""
    if states and "pose_mono_ns" in states[0] and states[0]["pose_mono_ns"] is not None:
        diffs = [
            int(st["pose_mono_ns"]) - int(st["mono_ns"])
            for st in states
            if st.get("pose_mono_ns") is not None
        ]
        if diffs:
            return int(round(float(np.median(diffs))))

    stable_poses: List[Tuple[int, np.ndarray]] = []
    for pkt in poses:
        p = pkt.get("pose")
        if p and len(p) == 7 and int(pkt.get("status", 1)) == 0:
            pos_ros, _ = gl_pose_to_ros(p)
            stable_poses.append((int(pkt["mono_ns"]), pos_ros))

    candidate_states = [
        st for st in states if int(st.get("pose_status", 1)) == 0 and st.get("pos_ros")
    ]
    if stable_poses and candidate_states:
        pose_pts = np.array([p[1] for p in stable_poses], dtype=np.float64)
        pose_ns = np.array([p[0] for p in stable_poses], dtype=np.int64)
        sample_step = max(1, len(candidate_states) // 24)
        matched_diffs: List[int] = []
        for st in candidate_states[::sample_step]:
            sp = np.asarray(st["pos_ros"], dtype=np.float64).reshape(3)
            dists = np.linalg.norm(pose_pts - sp, axis=1)
            best_i = int(np.argmin(dists))
            if float(dists[best_i]) <= 0.02:
                matched_diffs.append(int(pose_ns[best_i]) - int(st["mono_ns"]))
        if matched_diffs:
            return int(round(float(np.median(matched_diffs))))

    frame_diffs = [
        int(fr["capture_mono_ns"]) - int(fr["sdk_ts_ns"])
        for fr in frames
        if int(fr.get("sdk_ts_ns", 0)) > 0 and int(fr.get("capture_mono_ns", 0)) > 0
    ]
    if frame_diffs:
        return int(round(float(np.median(frame_diffs))))
    return 0


def _build_track_headings(
    states: List[Dict[str, Any]],
    events: List[Dict[str, Any]],
) -> Dict[int, float]:
    """Recupera el rumbo mundial (deg) de cada track_id a partir de states.jsonl y events.jsonl."""
    headings: Dict[int, float] = {}
    for st in states:
        hdg = st.get("track_heading_deg")
        if hdg is None:
            continue
        for cue in st.get("cues") or []:
            if not cue.get("ret", False):
                headings.setdefault(int(cue["tr"]), float(hdg))

    for ev in events:
        payload = ev.get("payload")
        if not isinstance(payload, dict):
            continue
        det = str(payload.get("detail", ""))
        m = re.search(r"track=(\d+)\s+hdg=([+-]?\d+(?:\.\d+)?)deg", det)
        if m:
            headings.setdefault(int(m.group(1)), float(m.group(2)))
    return headings


def _build_param_snapshots(
    meta: Dict[str, Any],
    events: List[Dict[str, Any]],
) -> Dict[int, AndaCalibrationConfig]:
    snaps: Dict[int, AndaCalibrationConfig] = {}
    if isinstance(meta.get("calibration"), dict):
        snaps[0] = calibration_from_dict(meta["calibration"])
    for ev in events:
        if ev.get("type") == "PARAMS_SNAPSHOT" and isinstance(ev.get("payload"), dict):
            p = ev["payload"]
            rev = int(p.get("param_rev", 0))
            cal_dict = p.get("calibration")
            if isinstance(cal_dict, dict):
                snaps[rev] = calibration_from_dict(cal_dict)
    return snaps


def _reconstruct_lines(
    st_rec: Dict[str, Any],
    track_headings: Dict[int, float],
) -> List[SpatialLine]:
    cues = st_rec.get("cues") or []
    if not cues:
        return []
    fallback_hdg = float(st_rec.get("track_heading_deg") or 0.0)
    state_code = str(st_rec.get("state_code", "ACTIVE_VISIBLE"))
    gaze_op = float(st_rec.get("gaze_opacity", 1.0))
    gaze_hidden = (state_code == "ACTIVE_GAZE_HIDDEN") or (gaze_op <= 0.01)

    lines: List[SpatialLine] = []
    for cue in cues:
        tr_id = int(cue["tr"])
        hdg_deg = track_headings.get(tr_id, fallback_hdg)
        hr = math.radians(hdg_deg)
        normal_xy = np.array([math.cos(hr), math.sin(hr)], dtype=np.float64)
        tangent_xy = np.array([normal_xy[1], -normal_xy[0]], dtype=np.float64)
        op_raw = float(cue.get("op", 1.0))
        if gaze_hidden:
            loc_op = 1.0
            op_eff = 0.0
        else:
            loc_op = float(np.clip(op_raw / max(0.05, gaze_op), 0.0, 1.0))
            op_eff = op_raw
        lines.append(
            SpatialLine(
                line_id=int(cue["id"]),
                track_id=tr_id,
                row_index=int(cue.get("row", 0)),
                center_xy=np.array([float(cue["x"]), float(cue["y"])], dtype=np.float64),
                tangent_xy=tangent_xy,
                normal_xy=normal_xy,
                length_m=float(cue.get("len", 0.45)),
                thickness_m=float(cue.get("th_cm", 1.5)) / 100.0,
                z_floor_m=float(cue.get("z", -2.15)),
                created_s=0.0,
                opacity=op_eff,
                dist_along_track_m=float(cue.get("d", 0.0)),
                in_glasses_fov=bool(cue.get("vis", False)),
                in_rgb_fov=True,
                local_opacity=loc_op,
                is_retiring=bool(cue.get("ret", False)),
            )
        )
    return lines


def _build_spatial_status(
    st_rec: Dict[str, Any],
    calib: AndaCalibrationConfig,
    lines: List[SpatialLine],
    pose_sample: Optional[PoseSample],
    recent_events: List[SpatialEvent],
    total_distance_m: float,
) -> SpatialStatus:
    state_code = str(st_rec.get("state_code", "TRACKING_LOST"))
    pos_ros_raw = st_rec.get("pos_ros") or [0.0, 0.0, 0.0]
    pos_ros = (float(pos_ros_raw[0]), float(pos_ros_raw[1]), float(pos_ros_raw[2]))
    ypr_raw = st_rec.get("ypr_deg") or [0.0, 0.0, 0.0]
    ypr_deg = (float(ypr_raw[0]), float(ypr_raw[1]), float(ypr_raw[2]))
    if pose_sample is not None and int(st_rec.get("pose_status", 1)) == 0:
        ypr_deg = ros_quat_to_ypr_deg(pose_sample.quat_ros_xyzw)

    cues = st_rec.get("cues") or []
    z_floor_m: Optional[float] = None
    if cues:
        z_floor_m = float(cues[0]["z"])
    elif state_code != "TRACKING_LOST" and state_code != "WAIT_FLOOR_CALIB":
        z_floor_m = float(pos_ros[2]) - float(calib.gait.eye_height_m)
    elif int(st_rec.get("pose_status", 1)) == 0 and int(st_rec.get("gen", 0)) > 0:
        z_floor_m = float(pos_ros[2]) - float(calib.gait.eye_height_m)

    if state_code == "TRACKING_LOST":
        vis_reason = "TRACKING PERDIDO"
    elif state_code == "ACTIVE_GAZE_HIDDEN":
        vis_reason = f"OCULTO MIRADA AL FRENTE (pitch={ypr_deg[1]:+.1f} deg)"
    elif state_code == "ACTIVE_VISIBLE":
        vis_reason = "OK (en campo visual gafas)"
    elif state_code == "ACTIVE_OUT_OF_FOV":
        vis_reason = f"FUERA DE FOV GAFAS (pitch={ypr_deg[1]:+.1f} deg)"
    else:
        vis_reason = state_code

    first_vis = st_rec.get("first_visible_dist_m")
    oled_near = st_rec.get("oled_near_bound_m")
    near_min = float(st_rec.get("near_min_dist_m", calib.spatial_dev.near_min_dist_m))
    wasted_m = None
    if first_vis is not None and oled_near is not None:
        wasted_m = max(0.0, float(first_vis) - max(near_min, float(oled_near)))

    move_hdg = st_rec.get("move_heading_deg")
    head_yaw = float(st_rec.get("head_yaw_deg", ypr_deg[0]))
    head_vs_move = (
        ((head_yaw - float(move_hdg) + 180.0) % 360.0) - 180.0
        if move_hdg is not None
        else None
    )

    return SpatialStatus(
        state_code=state_code,
        visibility_reason=vis_reason,
        floor_calib_state="CALIBRATED" if z_floor_m is not None else "UNSET",
        heading_mode=str(st_rec.get("heading_mode", calib.spatial_dev.heading_mode)),
        recenter_gen=int(st_rec.get("gen", 1)),
        pose_status=int(st_rec.get("pose_status", 1)),
        pos_ros=pos_ros,
        ypr_deg=ypr_deg,
        head_yaw_deg=head_yaw,
        move_heading_deg=float(move_hdg) if move_hdg is not None else None,
        track_heading_deg=float(st_rec.get("track_heading_deg", 0.0)),
        head_vs_move_deg=head_vs_move,
        head_vs_track_deg=float(st_rec.get("head_vs_track_deg", 0.0)),
        is_moving=bool(st_rec.get("is_moving", False)),
        speed_mps=float(st_rec.get("speed_mps", 0.0)),
        eye_height_m=float(calib.gait.eye_height_m),
        z_floor_m=z_floor_m,
        current_height_above_floor_m=(float(pos_ros[2]) - z_floor_m) if z_floor_m is not None else None,
        total_distance_m=float(total_distance_m),
        world_lines=int(st_rec.get("world_lines", len(lines))),
        glasses_visible_lines=int(st_rec.get("glasses_visible_lines", 0)),
        rgb_visible_lines=sum(1 for ln in lines if ln.in_rgb_fov),
        show_tile_grid=False,
        quads_gl=[],
        grid_lines_gl=[],
        lines_snapshot=lines,
        recent_events=recent_events,
        motion_state=str(st_rec.get("motion_state", "PAUSE")),
        v_comp_mps=float(st_rec.get("v_comp_mps", 0.0)),
        az_rms=float(st_rec.get("az_rms", 0.0)),
        gaze_gate_enabled=bool(st_rec.get("gaze_gate_enabled", calib.spatial_dev.down_gaze_enabled)),
        gaze_down_active=bool(st_rec.get("gaze_down_active", True)),
        gaze_opacity=float(st_rec.get("gaze_opacity", 1.0)),
        down_gaze_enter_deg=float(st_rec.get("down_gaze_enter_deg", calib.spatial_dev.down_gaze_enter_deg)),
        anticipate_progress=float(st_rec.get("anticipate_progress", 0.0)),
        step_spacing_m=float(calib.spatial_dev.step_spacing_m),
        line_length_m=float(calib.spatial_dev.line_length_m),
        thickness_cm=float(calib.spatial_dev.thickness_cm),
        max_lines=int(calib.spatial_dev.max_lines),
        retiring_lines=int(st_rec.get("retiring_lines", 0)),
        progressive_transition=bool(calib.spatial_dev.progressive_transition),
        near_proximity_enabled=bool(st_rec.get("near_proximity_enabled", calib.spatial_dev.near_proximity_enabled)),
        first_visible_dist_m=float(first_vis) if first_vis is not None else None,
        first_visible_euclid_m=None,
        first_visible_oled_v_norm=None,
        oled_near_bound_m=float(oled_near) if oled_near is not None else None,
        wasted_near_m=wasted_m,
        wasted_near_oled_pct=float(st_rec["wasted_near_oled_pct"]) if st_rec.get("wasted_near_oled_pct") is not None else None,
        down_gaze_exit_deg=float(st_rec.get("down_gaze_exit_deg", calib.spatial_dev.down_gaze_exit_deg)),
        near_min_dist_m=near_min,
        start_dist_m=float(calib.spatial_dev.start_dist_m),
        effective_motion_hz=float(st_rec.get("effective_motion_hz", 0.0)),
        motion_biquad_fs_hz=float(st_rec.get("motion_biquad_fs_hz", 30.3)),
        motion_filter_rate_mode=str(st_rec.get("motion_filter_rate_mode", calib.spatial_dev.motion_filter_rate_mode)),
    )


def _open_mp4_writer(tmp_path: Path, fps: float, size: Tuple[int, int]) -> cv2.VideoWriter:
    for cc in ("avc1", "mp4v"):
        writer = cv2.VideoWriter(str(tmp_path), cv2.VideoWriter_fourcc(*cc), float(fps), size)
        if writer.isOpened():
            return writer
        writer.release()
    raise RuntimeError(f"No se pudo abrir VideoWriter MP4 para {tmp_path}")


@dataclass(frozen=True)
class ExportSummary:
    session_dir: Path
    output_mp4: Path
    duration_s: float
    frames_written: int
    fps: float
    incident_times_s: List[Tuple[int, float]]


def export_session_to_mp4(
    session_dir: str | Path,
    out_mp4: Optional[str | Path] = None,
    fps: float = 15.0,
    overwrite: bool = True,
) -> ExportSummary:
    """Reconstruye una sesión grabada ANDA V0.3.3 en MP4 respetando sus timestamps reales."""
    sdir = Path(session_dir)
    player = SessionPlayer(sdir)
    if not player.frames:
        raise ValueError(f"La sesión {sdir} no contiene fotogramas en frames.jsonl")
    if not player.states:
        raise ValueError(f"La sesión {sdir} no contiene estados en states.jsonl")

    fps_out = float(np.clip(fps, 5.0, 60.0))
    target_mp4 = Path(out_mp4) if out_mp4 else (sdir / f"{sdir.name}.mp4")
    target_mp4.parent.mkdir(parents=True, exist_ok=True)
    if target_mp4.exists() and not overwrite:
        raise FileExistsError(f"El archivo ya existe (use --force): {target_mp4}")

    clock_offset_ns = _estimate_clock_offset_ns(player.poses, player.frames, player.states)
    track_headings = _build_track_headings(player.states, player.events)
    param_snaps = _build_param_snapshots(player.meta, player.events)
    base_calib = param_snaps.get(0, AndaCalibrationConfig())

    t0_ns = int(player.frames[0]["capture_mono_ns"])
    t1_ns = max(t0_ns + 1_000_000, int(player.frames[-1]["capture_mono_ns"]))
    duration_s = (t1_ns - t0_ns) * 1e-9

    # Pre-indexar estados en reloj de captura
    indexed_states: List[Tuple[int, Dict[str, Any]]] = []
    for st in player.states:
        st_ns = (
            int(st["pose_mono_ns"])
            if st.get("pose_mono_ns") is not None
            else (int(st["mono_ns"]) + clock_offset_ns)
        )
        indexed_states.append((st_ns, st))
    indexed_states.sort(key=lambda item: item[0])

    # Eventos relevantes (incidencias y eventos no-LINE para barra inferior)
    incidents: List[Tuple[int, float, int]] = []  # (mark_id, video_t_s, pose_clock_ns)
    timeline_events: List[Tuple[int, SpatialEvent]] = []
    for ev in player.events:
        ev_pose_ns = int(ev["mono_ns"]) + clock_offset_ns
        ev_t_s = (ev_pose_ns - t0_ns) * 1e-9
        etype = str(ev.get("type", ""))
        payload = ev.get("payload") if isinstance(ev.get("payload"), dict) else {}
        if etype == "USER_INCIDENT_MARK":
            mid = int(payload.get("mark_id", len(incidents) + 1))
            incidents.append((mid, ev_t_s, ev_pose_ns))
            timeline_events.append((ev_pose_ns, SpatialEvent(t_s=max(0.0, ev_t_s), kind=f"INCIDENCIA#{mid}", detail="Espacio")))
        elif etype.startswith("CORE_") and not etype.startswith("CORE_LINE_"):
            timeline_events.append((ev_pose_ns, SpatialEvent(t_s=max(0.0, ev_t_s), kind=etype[5:], detail=str(payload.get("detail", "")))))

    ctx = _RecordedRenderContext(base_calib)
    pose_idx = 0
    n_poses = len(player.poses)
    frame_idx = 0
    n_frames = len(player.frames)
    state_idx = 0
    n_states = len(indexed_states)
    ev_idx = 0
    n_events = len(timeline_events)
    recent_evs: Deque[SpatialEvent] = deque(maxlen=6)

    cached_rgb_idx = -1
    cached_rgb_bgr: Optional[np.ndarray] = None
    total_dist_m = 0.0
    prev_walk_xy: Optional[np.ndarray] = None
    last_calib_origin: Optional[np.ndarray] = None

    panel_w, panel_h = 1280, 576
    tmp_mp4 = target_mp4.with_name(f".{target_mp4.stem}.tmp.mp4")
    if tmp_mp4.exists():
        tmp_mp4.unlink()
    writer = _open_mp4_writer(tmp_mp4, fps_out, (panel_w, panel_h))

    n_out = max(1, int(math.ceil(duration_s * fps_out)) + 1)
    frames_written = 0
    try:
        for k in range(n_out):
            t_vid_s = min(duration_s, float(k) / fps_out)
            t_out_ns = t0_ns + int(round(t_vid_s * 1e9))

            while (frame_idx + 1) < n_frames and int(player.frames[frame_idx + 1]["capture_mono_ns"]) <= t_out_ns:
                frame_idx += 1
            fr_rec = player.frames[frame_idx]
            fr_cap_ns = int(fr_rec["capture_mono_ns"])

            if frame_idx != cached_rgb_idx:
                loaded = player.load_frame_bgr(fr_rec)
                if loaded is not None:
                    cached_rgb_bgr = cv2.resize(loaded, (640, 360), interpolation=cv2.INTER_AREA)
                cached_rgb_idx = frame_idx
            ctx.latest_rgb_bgr = cached_rgb_bgr
            ctx.latest_rgb_mono_ns = fr_cap_ns

            pose_horizon_ns = max(t_out_ns, fr_cap_ns + 50_000_000)
            while pose_idx < n_poses and int(player.poses[pose_idx].get("mono_ns", 0)) <= pose_horizon_ns:
                ctx.push_pose(player.poses[pose_idx])
                pose_idx += 1

            while (state_idx + 1) < n_states and indexed_states[state_idx + 1][0] <= t_out_ns:
                state_idx += 1
                st_cur = indexed_states[state_idx][1]
                if int(st_cur.get("pose_status", 1)) == 0 and st_cur.get("pos_ros"):
                    cur_xy = np.asarray(st_cur["pos_ros"][:2], dtype=np.float64)
                    if prev_walk_xy is not None and bool(st_cur.get("is_moving", False)):
                        d_step = float(np.linalg.norm(cur_xy - prev_walk_xy))
                        if 0.01 <= d_step <= 0.50:
                            total_dist_m += d_step
                    prev_walk_xy = cur_xy

            while ev_idx < n_events and timeline_events[ev_idx][0] <= t_out_ns:
                recent_evs.append(timeline_events[ev_idx][1])
                ev_idx += 1

            st_rec = indexed_states[state_idx][1]
            rev = int(st_rec.get("param_rev", 0))
            if rev in param_snaps:
                ctx.calib = param_snaps[rev]
            if last_calib_origin is None and int(st_rec.get("pose_status", 1)) == 0 and st_rec.get("pos_ros"):
                last_calib_origin = np.asarray(st_rec["pos_ros"][:2], dtype=np.float64)
                ctx.calib_origin_xy = last_calib_origin

            lines = _reconstruct_lines(st_rec, track_headings)
            sp_status = _build_spatial_status(
                st_rec,
                ctx.calib,
                lines,
                ctx.pose_buffer.latest,
                list(recent_evs),
                total_dist_m,
            )

            # Detectar marca de incidencia activa en ventana [-0.10 s, +3.50 s]
            active_inc: Optional[Tuple[int, float]] = None
            for mid, m_t, _ in incidents:
                if (m_t - 0.10) <= t_vid_s <= (m_t + 3.50):
                    active_inc = (mid, m_t)

            base = compose_preview_dashboard(
                ctx,
                sp_status,
                recording=True,
                selected_param="spacing",
                save_toast="",
                highlight_projection_area=True,
            )

            canvas = np.zeros((panel_h, panel_w, 3), dtype=np.uint8)
            canvas[:] = (16, 18, 22)
            canvas[:498, :] = base[:498, :]

            # Cabecera de sesión exportada
            cv2.rectangle(canvas, (0, 0), (panel_w, 34), (24, 34, 46), -1)
            cv2.putText(
                canvas,
                f"ANDA V0.3.3 SESION | {sdir.name} | t={_fmt_mmss(t_vid_s)} / {_fmt_mmss(duration_s)}",
                (14, 22),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.46,
                (115, 225, 255),
                1,
                cv2.LINE_AA,
            )
            mode_map = {
                "move_aligned": ("MODO: ESTABLE", (45, 210, 95)),
                "hybrid_preview": ("MODO: HIBRIDO", (40, 195, 255)),
                "locked": ("MODO: BLOQUEADO", (70, 145, 255)),
            }
            mode_txt, mode_col = mode_map.get(sp_status.heading_mode, (sp_status.heading_mode, (200, 200, 200)))
            cv2.rectangle(canvas, (panel_w - 220, 5), (panel_w - 12, 29), (16, 20, 26), -1)
            cv2.rectangle(canvas, (panel_w - 220, 5), (panel_w - 12, 29), mode_col, 1)
            cv2.putText(canvas, mode_txt, (panel_w - 210, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.45, mode_col, 1, cv2.LINE_AA)

            if active_inc is not None:
                mid, m_t = active_inc
                cv2.rectangle(canvas, (panel_w - 530, 5), (panel_w - 230, 29), (32, 48, 175), -1)
                cv2.rectangle(canvas, (panel_w - 530, 5), (panel_w - 230, 29), (60, 195, 255), 1)
                cv2.putText(
                    canvas,
                    f"INCIDENCIA #{mid} @ {_fmt_mmss(m_t)} [Espacio]",
                    (panel_w - 520, 21),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.42,
                    (240, 250, 255),
                    1,
                    cv2.LINE_AA,
                )
                # Borde destacado sobre la vista RGB (x=12..780, y=42..474)
                cv2.rectangle(canvas, (12, 42), (780, 474), (45, 180, 255), 3)
                cv2.rectangle(canvas, (22, 434), (355, 466), (28, 38, 150), -1)
                cv2.rectangle(canvas, (22, 434), (355, 466), (70, 205, 255), 2)
                cv2.putText(
                    canvas,
                    f"[ESPACIO] MARCA INCIDENCIA #{mid}",
                    (30, 455),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.48,
                    (245, 252, 255),
                    1,
                    cv2.LINE_AA,
                )

            # Franja inferior: parámetros activos + barra temporal con marcas de incidencia
            cv2.rectangle(canvas, (14, 500), (panel_w - 14, 530), (20, 24, 30), -1)
            filt_tag = "ADAPT" if sp_status.motion_filter_rate_mode == "adaptive" else "LEG60"
            eff_hz = sp_status.effective_motion_hz if sp_status.effective_motion_hz > 1.0 else sp_status.motion_biquad_fs_hz
            inc_passed = sum(1 for _, mt, _ in incidents if mt <= t_vid_s + 0.05)
            p_line = (
                f"Sep={sp_status.step_spacing_m * 100:.0f}cm  Ancho={sp_status.line_length_m * 100:.0f}cm  "
                f"Grosor={sp_status.thickness_cm:.1f}cm  MaxLin={sp_status.max_lines}  "
                f"DistMin={sp_status.near_min_dist_m * 100:.0f}cm  Mirada={sp_status.down_gaze_enter_deg:.0f}/{sp_status.down_gaze_exit_deg:.0f}deg  "
                f"Filtro={eff_hz:.1f}Hz/{filt_tag}  Incidencias={inc_passed}/{len(incidents)}"
            )
            cv2.putText(canvas, p_line, (22, 520), cv2.FONT_HERSHEY_SIMPLEX, 0.39, (200, 218, 232), 1, cv2.LINE_AA)

            # Barra de progreso con ticks exactos de incidencias
            bx0, bx1, by0, by1 = 14, panel_w - 14, 536, 554
            cv2.rectangle(canvas, (bx0, by0), (bx1, by1), (32, 36, 44), -1)
            prog = float(np.clip(t_vid_s / max(1e-3, duration_s), 0.0, 1.0))
            px_cur = bx0 + int(round((bx1 - bx0) * prog))
            cv2.rectangle(canvas, (bx0, by0), (px_cur, by1), (45, 130, 80), -1)
            for mid, mt, _ in incidents:
                ix = bx0 + int(round((bx1 - bx0) * float(np.clip(mt / max(1e-3, duration_s), 0.0, 1.0))))
                cv2.line(canvas, (ix, by0 - 3), (ix, by1 + 3), (60, 195, 255), 2)
                cv2.putText(canvas, f"#{mid}", (max(bx0, ix - 8), by1 + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.34, (90, 215, 255), 1, cv2.LINE_AA)
            cv2.line(canvas, (px_cur, by0 - 2), (px_cur, by1 + 2), (240, 250, 245), 2)
            cv2.rectangle(canvas, (bx0, by0), (bx1, by1), (70, 82, 96), 1)

            writer.write(canvas)
            frames_written += 1
    finally:
        writer.release()

    if not tmp_mp4.is_file() or tmp_mp4.stat().st_size == 0:
        raise RuntimeError(f"Error generando MP4 para {sdir}")
    tmp_mp4.replace(target_mp4)

    wav_path = sdir / "metronome_audio.wav"
    audio_meta_path = sdir / "audio_meta.json"
    audio_start_ns = 0
    if audio_meta_path.is_file():
        try:
            am = json.loads(audio_meta_path.read_text(encoding="utf-8"))
            audio_start_ns = int(am.get("audio_start_mono_ns", 0))
        except Exception:
            audio_start_ns = 0
    if audio_start_ns <= 0:
        audio_start_ns = int((player.meta.get("audio_recording") or {}).get("audio_start_mono_ns", 0))
    if wav_path.is_file() and audio_start_ns > 0:
        mux_audio_into_mp4(
            target_mp4,
            wav_path,
            target_mp4,
            video_start_mono_ns=t0_ns,
            audio_start_mono_ns=audio_start_ns,
            video_duration_s=duration_s,
        )

    return ExportSummary(
        session_dir=sdir,
        output_mp4=target_mp4,
        duration_s=round(duration_s, 3),
        frames_written=frames_written,
        fps=fps_out,
        incident_times_s=[(mid, round(mt, 2)) for mid, mt, _ in incidents],
    )


def _find_latest_session(root: Path) -> Optional[Path]:
    if not root.is_dir():
        return None
    sessions = sorted(
        [p for p in root.iterdir() if p.is_dir() and (p / "frames.jsonl").is_file() and (p / "states.jsonl").is_file()],
        key=lambda p: p.name,
    )
    return sessions[-1] if sessions else None


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Exporta sesiones grabadas ANDA V0.3.3 a MP4 sincronizado")
    parser.add_argument("session", nargs="?", type=Path, help="Carpeta de sesión (por defecto: la más reciente)")
    parser.add_argument("--recordings-root", type=Path, default=DEFAULT_RECORDINGS_ROOT)
    parser.add_argument("--out", type=Path, default=None, help="Ruta MP4 de salida")
    parser.add_argument("--fps", type=float, default=15.0, help="FPS de salida (por defecto 15.0)")
    parser.add_argument("--all", action="store_true", help="Exportar todas las sesiones sin MP4 aún (o todas con --force)")
    parser.add_argument("--force", action="store_true", help="Sobreescribir MP4 existente")
    args = parser.parse_args(argv)

    targets: List[Path] = []
    if args.all:
        if args.recordings_root.is_dir():
            for p in sorted(args.recordings_root.iterdir()):
                if p.is_dir() and (p / "frames.jsonl").is_file() and (p / "states.jsonl").is_file():
                    mp4 = p / f"{p.name}.mp4"
                    if args.force or not mp4.is_file():
                        targets.append(p)
        if not targets:
            print("No hay sesiones pendientes de exportar.")
            return 0
    elif args.session is not None:
        targets = [args.session]
    else:
        latest = _find_latest_session(args.recordings_root)
        if latest is None:
            print(f"No se encontraron sesiones grabadas en {args.recordings_root}")
            return 1
        targets = [latest]

    for sdir in targets:
        out_path = args.out if (args.out is not None and len(targets) == 1) else None
        summary = export_session_to_mp4(sdir, out_mp4=out_path, fps=args.fps, overwrite=True if out_path is None else args.force or True)
        print(
            f"MP4 exportado: {summary.output_mp4} | duracion={summary.duration_s:.2f}s | "
            f"frames={summary.frames_written} @ {summary.fps:.1f}fps"
        )
        if summary.incident_times_s:
            marks = ", ".join(f"#{mid} @ {_fmt_mmss(mt)} ({mt:.2f}s)" for mid, mt in summary.incident_times_s)
            print(f"  Incidencias [Espacio]: {marks}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

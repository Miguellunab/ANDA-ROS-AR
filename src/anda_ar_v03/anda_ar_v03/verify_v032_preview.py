"""Verificación causal offline (solo lectura SQLite) de ANDA V0.3.2 Preview sobre sesiones VITURE reales."""

from __future__ import annotations

import argparse
from collections import Counter
import copy
import json
import math
from pathlib import Path
import sqlite3
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np

from anda_ar_v03.calibration import load_calibration_config
from anda_ar_v03.dev_dashboard import compose_preview_dashboard
from anda_ar_v03.spatial_core import SpatialFloorCore, SpatialStatus


REPO_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_PROFILE = REPO_ROOT / "config" / "v032" / "viture_preview_profile.yaml"
DEFAULT_DATASET_ROOT = Path("/Volumes/HumanDev/ANDA/ANDA-Dataset")
DEFAULT_RESULTS_ROOT = Path("/Volumes/HumanDev/ANDA/Results/V032-Preview")

SESSIONS = (
    "P01_B01_Cabeza_Estatica",
    "P01_B02_Caminata_Frente",
    "P01_B03_Caminata_Abajo",
    "P01_B04_Caminata_Natural",
)

STREAM_RGB = 1
STREAM_IMU = 3
STREAM_POSE_CURRENT = 5


def _load_session_streams(db_path: Path) -> Tuple[int, List[Tuple[int, np.ndarray]], List[Tuple[int, int, int, List[float]]], List[Tuple[int, int]]]:
    conn = sqlite3.connect(f"{db_path.as_uri()}?mode=ro", uri=True)
    try:
        conn.execute("PRAGMA query_only=ON")
        meta = {str(r[0]): str(r[1]) for r in conn.execute("SELECT key, value FROM metadata")}
        start_ns = int(meta["start_host_ns"])

        imu_rows = conn.execute(
            "SELECT host_ns, payload FROM events WHERE stream=? ORDER BY sequence",
            (STREAM_IMU,),
        ).fetchall()
        imu_list: List[Tuple[int, np.ndarray]] = []
        for hns, pl in imu_rows:
            if pl is not None and len(pl) == 24:
                arr = np.frombuffer(pl, dtype=np.float32).astype(np.float64)
                imu_list.append((int(hns), arr))

        pose_rows = conn.execute(
            "SELECT host_ns, result, status, payload FROM events WHERE stream=? ORDER BY sequence",
            (STREAM_POSE_CURRENT,),
        ).fetchall()
        pose_list: List[Tuple[int, int, int, List[float]]] = []
        for hns, res, st, pl in pose_rows:
            if pl is not None and len(pl) == 28:
                p7 = np.frombuffer(pl, dtype=np.float32).astype(np.float64).tolist()
                pose_list.append((int(hns), int(res if res is not None else -1), int(st if st is not None else 1), p7))

        rgb_rows = conn.execute(
            "SELECT host_ns, sequence FROM events WHERE stream=? ORDER BY sequence",
            (STREAM_RGB,),
        ).fetchall()
        rgb_list = [(int(r[0]), int(r[1])) for r in rgb_rows]
    finally:
        conn.close()
    return start_ns, imu_list, pose_list, rgb_list


def _decode_rgb(db_path: Path, seq: int) -> Optional[np.ndarray]:
    conn = sqlite3.connect(f"{db_path.as_uri()}?mode=ro", uri=True)
    try:
        row = conn.execute(
            "SELECT payload FROM events WHERE stream=? AND sequence=?",
            (STREAM_RGB, int(seq)),
        ).fetchone()
        if row is None or row[0] is None:
            return None
        arr = np.frombuffer(row[0], dtype=np.uint8)
        return cv2.imdecode(arr, cv2.IMREAD_COLOR)
    finally:
        conn.close()


def _signed_deg_diff(a_deg: float, b_deg: float) -> float:
    """Diferencia angular firmada (a - b) normalizada en [-180, 180]."""
    return ((float(a_deg) - float(b_deg) + 180.0) % 360.0) - 180.0


def _compose_side_by_side_frame(
    frame_stable: np.ndarray,
    frame_hybrid: np.ndarray,
    sp_stable: SpatialStatus,
    sp_hybrid: SpatialStatus,
    t_s: float,
    realign_stable: int,
    realign_hybrid_move: int,
    realign_hybrid_gaze: int,
) -> np.ndarray:
    """Compone frame comparativo 1920x566 (barra superior + paneles 958x510 lado a lado)."""
    hdr_h = 56
    panel_w, panel_h = 958, 510
    sep_w = 4
    total_w = panel_w * 2 + sep_w  # 1920
    total_h = hdr_h + panel_h      # 566

    canvas = np.zeros((total_h, total_w, 3), dtype=np.uint8)
    canvas[:hdr_h, :] = (18, 21, 26)

    diff_deg = _signed_deg_diff(sp_hybrid.track_heading_deg, sp_stable.track_heading_deg)
    diverging = abs(diff_deg) >= 2.0
    anticipating = sp_hybrid.anticipate_progress > 0.01

    # Barra izquierda: MODO ESTABLE
    cv2.rectangle(canvas, (10, 6), (595, 50), (20, 36, 26), -1)
    cv2.rectangle(canvas, (10, 6), (595, 50), (50, 215, 95), 2)
    cv2.putText(
        canvas,
        "IZQUIERDA: MODO ESTABLE (move_aligned)",
        (20, 25),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.54,
        (95, 240, 130),
        1,
        cv2.LINE_AA,
    )
    cv2.putText(
        canvas,
        f"Pista: {sp_stable.track_heading_deg:+6.1f} deg | Realin. Mov: {realign_stable} | {sp_stable.state_code}",
        (20, 44),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.42,
        (215, 235, 220),
        1,
        cv2.LINE_AA,
    )

    # Barra derecha: MODO HIBRIDO
    rh_bg = (42, 34, 16) if (anticipating or diverging) else (18, 34, 44)
    rh_bd = (55, 215, 255) if not diverging else (40, 185, 255)
    cv2.rectangle(canvas, (1325, 6), (1910, 50), rh_bg, -1)
    cv2.rectangle(canvas, (1325, 6), (1910, 50), rh_bd, 2)
    cv2.putText(
        canvas,
        "DERECHA: MODO HIBRIDO (hybrid_preview)",
        (1335, 25),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.54,
        (85, 225, 255),
        1,
        cv2.LINE_AA,
    )
    cv2.putText(
        canvas,
        f"Pista: {sp_hybrid.track_heading_deg:+6.1f} deg | Anticip: {int(round(sp_hybrid.anticipate_progress * 100)):3d}% | Mov/Mir: {realign_hybrid_move}/{realign_hybrid_gaze}",
        (1335, 44),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.42,
        (215, 235, 245),
        1,
        cv2.LINE_AA,
    )

    # Barra central: tiempo sincronizado, estado motor, pitch y divergencia
    ctr_bd = (45, 200, 255) if (diverging or anticipating) else (75, 88, 102)
    cv2.rectangle(canvas, (605, 6), (1315, 50), (24, 28, 35), -1)
    cv2.rectangle(canvas, (605, 6), (1315, 50), ctr_bd, 2 if (diverging or anticipating) else 1)
    mot = sp_hybrid.motion_state
    pitch_deg = sp_hybrid.ypr_deg[1]
    cv2.putText(
        canvas,
        f"t = {t_s:5.2f} s  |  Estado: {mot:<9s}  |  Pitch: {pitch_deg:+5.1f} deg  |  dPista (Hib-Est): {diff_deg:+6.1f} deg",
        (618, 25),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.47,
        (240, 245, 250),
        1,
        cv2.LINE_AA,
    )

    if diverging:
        note = f"DIVERGENCIA ACTIVA ({diff_deg:+.1f} deg): Hibrido anticipo direccion en pausa/giro"
        note_col = (70, 215, 255)
    elif anticipating:
        note = f"PAUSA + MIRADA SOSTENIDA: anticipando giro ({int(round(sp_hybrid.anticipate_progress * 100))}%)"
        note_col = (70, 235, 255)
    elif mot in ("PAUSE", "HEAD_SCAN"):
        note = f"VENTANA CLAVE ({mot}): observar cabeza vs pista mientras esta detenido"
        note_col = (140, 225, 255)
    else:
        note = "SINCRONIZADO 1:1 | Misma grabacion, pose 6DoF, IMU y calibracion"
        note_col = (180, 195, 210)
    cv2.putText(canvas, note, (618, 44), cv2.FONT_HERSHEY_SIMPLEX, 0.42, note_col, 1, cv2.LINE_AA)

    # Paneles izquierdo y derecho redimensionados manteniendo aspecto 1280x680 -> 958x510
    left_res = cv2.resize(frame_stable, (panel_w, panel_h), interpolation=cv2.INTER_AREA)
    right_res = cv2.resize(frame_hybrid, (panel_w, panel_h), interpolation=cv2.INTER_AREA)
    cv2.rectangle(left_res, (0, 0), (panel_w - 1, panel_h - 1), (50, 200, 90), 2)
    cv2.rectangle(right_res, (0, 0), (panel_w - 1, panel_h - 1), rh_bd, 3 if (diverging or anticipating) else 2)

    canvas[hdr_h : hdr_h + panel_h, 0:panel_w] = left_res
    sep_col = (55, 215, 255) if (diverging or anticipating) else (85, 95, 110)
    canvas[hdr_h : hdr_h + panel_h, panel_w : panel_w + sep_w] = sep_col
    canvas[hdr_h : hdr_h + panel_h, panel_w + sep_w : total_w] = right_res
    return canvas


def generate_paired_comparison_videos(
    session_dir: Path,
    profile_path: Path,
    hybrid_video_path: Optional[Path] = None,
    compare_video_path: Optional[Path] = None,
    stable_video_path: Optional[Path] = None,
) -> Dict[str, Any]:
    """Genera en un único bucle causal los vídeos completos y sincronizados para ambos modos."""
    db_path = session_dir / "session.sqlite3"
    start_ns, imu_list, pose_list, rgb_list = _load_session_streams(db_path)

    calib_stable = load_calibration_config(profile_path)
    calib_stable.spatial_dev.heading_mode = "move_aligned"
    core_stable = SpatialFloorCore(calib_stable, auto_calibrate_on_lock=True, heading_mode="move_aligned")

    calib_hybrid = load_calibration_config(profile_path)
    calib_hybrid.spatial_dev.heading_mode = "hybrid_preview"
    core_hybrid = SpatialFloorCore(calib_hybrid, auto_calibrate_on_lock=True, heading_mode="hybrid_preview")

    imu_idx = 0
    n_imu = len(imu_list)
    prev_acc: Optional[np.ndarray] = None
    prev_imu_ns: Optional[int] = None

    rgb_idx = 0
    n_rgb = len(rgb_list)
    next_video_t = 0.0
    video_dt = 1.0 / 25.0

    w_stable: Optional[cv2.VideoWriter] = None
    w_hybrid: Optional[cv2.VideoWriter] = None
    w_compare: Optional[cv2.VideoWriter] = None

    prev_tid_stable: Optional[int] = None
    prev_tid_hybrid: Optional[int] = None
    realign_stable = 0
    realign_hybrid_move = 0
    realign_hybrid_gaze = 0

    frames_written = 0
    div_intervals: List[Dict[str, Any]] = []
    div_start_s: Optional[float] = None
    div_max_abs = 0.0
    gaze_events_t: List[float] = []

    conn_rgb = sqlite3.connect(f"{db_path.as_uri()}?mode=ro", uri=True)
    conn_rgb.execute("PRAGMA query_only=ON")

    try:
        for hns, res, st_raw, p7 in pose_list:
            t_s = (hns - start_ns) * 1e-9
            status = st_raw if res == 0 else 1

            acc_sum = np.zeros(3, dtype=np.float64)
            gyr_sq_sum = 0.0
            jerk_max = 0.0
            n_agg = 0
            while imu_idx < n_imu and imu_list[imu_idx][0] <= hns:
                i_ns, i_arr = imu_list[imu_idx]
                acc = i_arr[:3]
                gyr = i_arr[3:6]
                acc_sum += acc
                gyr_sq_sum += float(np.dot(gyr, gyr))
                if prev_acc is not None and prev_imu_ns is not None:
                    dt_i = (i_ns - prev_imu_ns) * 1e-9
                    if 0.0002 <= dt_i <= 0.05:
                        jk = float(np.linalg.norm(acc - prev_acc)) / dt_i
                        if jk > jerk_max:
                            jerk_max = jk
                prev_acc = acc
                prev_imu_ns = i_ns
                n_agg += 1
                imu_idx += 1

            if n_agg > 0:
                acc_mean = (acc_sum / float(n_agg)).tolist()
                gyr_rms = math.sqrt(gyr_sq_sum / float(n_agg))
                core_stable.ingest_imu_agg(acc_mean, gyr_rms, jerk_max, n_agg, t_s)
                core_hybrid.ingest_imu_agg(acc_mean, gyr_rms, jerk_max, n_agg, t_s)

            while rgb_idx < n_rgb and rgb_list[rgb_idx][0] <= hns:
                r_ns, r_seq = rgb_list[rgb_idx]
                row = conn_rgb.execute(
                    "SELECT payload FROM events WHERE stream=? AND sequence=?",
                    (STREAM_RGB, r_seq),
                ).fetchone()
                if row is not None and row[0] is not None:
                    bgr = cv2.imdecode(np.frombuffer(row[0], dtype=np.uint8), cv2.IMREAD_COLOR)
                    if bgr is not None:
                        core_stable.ingest_rgb_frame(bgr, r_ns)
                        core_hybrid.ingest_rgb_frame(bgr, r_ns)
                rgb_idx += 1

            core_stable.ingest_gl_pose(p7, hns, 1, status, t_s)
            core_hybrid.ingest_gl_pose(p7, hns, 1, status, t_s)

            sp_stable = core_stable.step(t_s)
            sp_hybrid = core_hybrid.step(t_s)

            if core_stable.track is not None:
                tid_s = core_stable.track.track_id
                if prev_tid_stable is not None and tid_s != prev_tid_stable:
                    realign_stable += 1
                prev_tid_stable = tid_s

            if core_hybrid.track is not None:
                tid_h = core_hybrid.track.track_id
                if prev_tid_hybrid is not None and tid_h != prev_tid_hybrid:
                    if core_hybrid.heading_tracker.last_realign_reason == "GAZE":
                        realign_hybrid_gaze += 1
                        gaze_events_t.append(round(t_s, 2))
                    else:
                        realign_hybrid_move += 1
                prev_tid_hybrid = tid_h

            diff_abs = abs(_signed_deg_diff(sp_hybrid.track_heading_deg, sp_stable.track_heading_deg))
            if sp_stable.pose_status == 0 and diff_abs >= 2.0:
                if div_start_s is None:
                    div_start_s = t_s
                    div_max_abs = diff_abs
                else:
                    div_max_abs = max(div_max_abs, diff_abs)
            elif div_start_s is not None:
                div_intervals.append(
                    {"t_start_s": round(div_start_s, 2), "t_end_s": round(t_s, 2), "max_diff_deg": round(div_max_abs, 1)}
                )
                div_start_s = None
                div_max_abs = 0.0

            if t_s >= next_video_t:
                frame_s = compose_preview_dashboard(core_stable, sp_stable, recording=False, selected_param="spacing")
                frame_h = compose_preview_dashboard(core_hybrid, sp_hybrid, recording=False, selected_param="spacing")

                if stable_video_path is not None:
                    if w_stable is None:
                        stable_video_path.parent.mkdir(parents=True, exist_ok=True)
                        w_stable = cv2.VideoWriter(
                            str(stable_video_path),
                            cv2.VideoWriter_fourcc(*"mp4v"),
                            25.0,
                            (frame_s.shape[1], frame_s.shape[0]),
                        )
                    w_stable.write(frame_s)

                if hybrid_video_path is not None:
                    if w_hybrid is None:
                        hybrid_video_path.parent.mkdir(parents=True, exist_ok=True)
                        w_hybrid = cv2.VideoWriter(
                            str(hybrid_video_path),
                            cv2.VideoWriter_fourcc(*"mp4v"),
                            25.0,
                            (frame_h.shape[1], frame_h.shape[0]),
                        )
                    w_hybrid.write(frame_h)

                if compare_video_path is not None:
                    frame_c = _compose_side_by_side_frame(
                        frame_s,
                        frame_h,
                        sp_stable,
                        sp_hybrid,
                        t_s,
                        realign_stable,
                        realign_hybrid_move,
                        realign_hybrid_gaze,
                    )
                    if w_compare is None:
                        compare_video_path.parent.mkdir(parents=True, exist_ok=True)
                        w_compare = cv2.VideoWriter(
                            str(compare_video_path),
                            cv2.VideoWriter_fourcc(*"mp4v"),
                            25.0,
                            (frame_c.shape[1], frame_c.shape[0]),
                        )
                    w_compare.write(frame_c)

                frames_written += 1
                next_video_t += video_dt

        if div_start_s is not None and pose_list:
            t_end = (pose_list[-1][0] - start_ns) * 1e-9
            div_intervals.append(
                {"t_start_s": round(div_start_s, 2), "t_end_s": round(t_end, 2), "max_diff_deg": round(div_max_abs, 1)}
            )
    finally:
        if w_stable is not None:
            w_stable.release()
        if w_hybrid is not None:
            w_hybrid.release()
        if w_compare is not None:
            w_compare.release()
        conn_rgb.close()

    return {
        "session": session_dir.name,
        "frames_written": frames_written,
        "duration_s": round(frames_written / 25.0, 2),
        "realign_stable_move": realign_stable,
        "realign_hybrid_move": realign_hybrid_move,
        "realign_hybrid_gaze": realign_hybrid_gaze,
        "gaze_anticipation_times_s": gaze_events_t,
        "divergence_intervals": div_intervals,
    }


def evaluate_session_causal(
    session_dir: Path,
    profile_path: Path,
    heading_mode: str,
    save_video_path: Optional[Path] = None,
    video_t_range: Optional[Tuple[float, float]] = None,
) -> Dict[str, Any]:
    db_path = session_dir / "session.sqlite3"
    start_ns, imu_list, pose_list, rgb_list = _load_session_streams(db_path)

    calib = load_calibration_config(profile_path)
    calib.spatial_dev.heading_mode = heading_mode
    core = SpatialFloorCore(calib, auto_calibrate_on_lock=True, heading_mode=heading_mode)

    imu_idx = 0
    n_imu = len(imu_list)
    prev_acc: Optional[np.ndarray] = None
    prev_imu_ns: Optional[int] = None

    rgb_idx = 0
    n_rgb = len(rgb_list)
    writer: Optional[cv2.VideoWriter] = None
    next_video_t = video_t_range[0] if video_t_range is not None else 0.0
    video_dt = 1.0 / 25.0

    state_counts: Counter[str] = Counter()
    motion_counts: Counter[str] = Counter()
    line_centers: Dict[int, List[np.ndarray]] = {}
    stable_ticks = 0
    pitch_vals: List[float] = []
    prev_track_id: Optional[int] = None
    realign_move = 0
    realign_gaze = 0

    conn_rgb = sqlite3.connect(f"{db_path.as_uri()}?mode=ro", uri=True) if save_video_path else None
    if conn_rgb is not None:
        conn_rgb.execute("PRAGMA query_only=ON")

    try:
        for hns, res, st_raw, p7 in pose_list:
            t_s = (hns - start_ns) * 1e-9
            status = st_raw if res == 0 else 1

            # Agregar IMU estrictamente causal (host_ns <= hns) como hace AndaAR a 60 Hz
            acc_sum = np.zeros(3, dtype=np.float64)
            gyr_sq_sum = 0.0
            jerk_max = 0.0
            n_agg = 0
            while imu_idx < n_imu and imu_list[imu_idx][0] <= hns:
                i_ns, i_arr = imu_list[imu_idx]
                acc = i_arr[:3]
                gyr = i_arr[3:6]
                acc_sum += acc
                gyr_sq_sum += float(np.dot(gyr, gyr))
                if prev_acc is not None and prev_imu_ns is not None:
                    dt_i = (i_ns - prev_imu_ns) * 1e-9
                    if 0.0002 <= dt_i <= 0.05:
                        jk = float(np.linalg.norm(acc - prev_acc)) / dt_i
                        if jk > jerk_max:
                            jerk_max = jk
                prev_acc = acc
                prev_imu_ns = i_ns
                n_agg += 1
                imu_idx += 1

            if n_agg > 0:
                core.ingest_imu_agg(
                    (acc_sum / float(n_agg)).tolist(),
                    math.sqrt(gyr_sq_sum / float(n_agg)),
                    jerk_max,
                    n_agg,
                    t_s,
                )

            if conn_rgb is not None:
                while rgb_idx < n_rgb and rgb_list[rgb_idx][0] <= hns:
                    r_ns, r_seq = rgb_list[rgb_idx]
                    row = conn_rgb.execute(
                        "SELECT payload FROM events WHERE stream=? AND sequence=?",
                        (STREAM_RGB, r_seq),
                    ).fetchone()
                    if row is not None and row[0] is not None:
                        bgr = cv2.imdecode(np.frombuffer(row[0], dtype=np.uint8), cv2.IMREAD_COLOR)
                        if bgr is not None:
                            core.ingest_rgb_frame(bgr, r_ns)
                    rgb_idx += 1

            core.ingest_gl_pose(p7, hns, 1, status, t_s)
            sp = core.step(t_s)
            if core.track is not None:
                tid = core.track.track_id
                if prev_track_id is not None and tid != prev_track_id:
                    if core.heading_tracker.last_realign_reason == "GAZE":
                        realign_gaze += 1
                    else:
                        realign_move += 1
                prev_track_id = tid
            state_counts[sp.state_code] += 1
            if sp.pose_status == 0:
                stable_ticks += 1
                motion_counts[sp.motion_state] += 1
                pitch_vals.append(float(sp.ypr_deg[1]))
                for ln in sp.lines_snapshot:
                    line_centers.setdefault(ln.line_id, []).append(ln.center_xy.copy())

            if save_video_path is not None and t_s >= next_video_t:
                if video_t_range is None or (video_t_range[0] <= t_s <= video_t_range[1]):
                    frame = compose_preview_dashboard(core, sp, recording=False, selected_param="spacing")
                    if writer is None:
                        save_video_path.parent.mkdir(parents=True, exist_ok=True)
                        writer = cv2.VideoWriter(
                            str(save_video_path),
                            cv2.VideoWriter_fourcc(*"mp4v"),
                            25.0,
                            (frame.shape[1], frame.shape[0]),
                        )
                    writer.write(frame)
                    next_video_t += video_dt
    finally:
        if writer is not None:
            writer.release()
        if conn_rgb is not None:
            conn_rgb.close()

    max_drift_mm = 0.0
    for pts in line_centers.values():
        if len(pts) >= 2:
            arr = np.asarray(pts)
            d_mm = float(np.max(np.linalg.norm(arr - arr[0], axis=1))) * 1000.0
            if d_mm > max_drift_mm:
                max_drift_mm = d_mm

    total_ticks = max(1, len(pose_list))
    denom_st = max(1, stable_ticks)

    return {
        "session": session_dir.name,
        "heading_mode": heading_mode,
        "pose_ticks": len(pose_list),
        "stable_ticks": stable_ticks,
        "walking_pct": round(100.0 * motion_counts["WALKING"] / denom_st, 2),
        "handling_pct": round(100.0 * motion_counts["HANDLING"] / denom_st, 2),
        "head_scan_pct": round(100.0 * motion_counts["HEAD_SCAN"] / denom_st, 2),
        "pause_pct": round(100.0 * motion_counts["PAUSE"] / denom_st, 2),
        "visible_pct": round(100.0 * state_counts["ACTIVE_VISIBLE"] / denom_st, 2),
        "gaze_hidden_pct": round(100.0 * state_counts["ACTIVE_GAZE_HIDDEN"] / denom_st, 2),
        "out_of_fov_pct": round(100.0 * state_counts["ACTIVE_OUT_OF_FOV"] / denom_st, 2),
        "lost_pct": round(100.0 * state_counts["TRACKING_LOST"] / total_ticks, 2),
        "total_distance_m": round(core.total_distance_m, 3),
        "unique_line_ids": len(line_centers),
        "max_world_drift_mm": round(max_drift_mm, 6),
        "realign_move": realign_move,
        "realign_gaze": realign_gaze,
        "pitch_min_deg": round(min(pitch_vals), 1) if pitch_vals else None,
        "pitch_max_deg": round(max(pitch_vals), 1) if pitch_vals else None,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Verificación causal ANDA V0.3.2 Preview sobre datos reales VITURE")
    parser.add_argument("--dataset-root", type=Path, default=DEFAULT_DATASET_ROOT)
    parser.add_argument("--profile", type=Path, default=DEFAULT_PROFILE)
    parser.add_argument("--out-dir", type=Path, default=DEFAULT_RESULTS_ROOT)
    parser.add_argument("--no-video", action="store_true")
    parser.add_argument("--compare-only", action="store_true", help="Genera solo video hibrido completo y comparativa lado a lado")
    parser.add_argument("--session", type=str, default="P01_B04_Caminata_Natural")
    args = parser.parse_args()

    args.out_dir.mkdir(parents=True, exist_ok=True)
    if args.compare_only:
        sdir = args.dataset_root / args.session
        if not (sdir / "session.sqlite3").is_file():
            raise FileNotFoundError(f"Sesion no encontrada: {sdir}")
        stem = args.session.split("_", 2)[0] + "_" + args.session.split("_", 2)[1] if "_" in args.session else args.session
        vid_hybrid = args.out_dir / f"{stem}_v032_preview_hybrid.mp4"
        vid_compare = args.out_dir / f"{stem}_v032_preview_compare_stable_vs_hybrid.mp4"
        summary = generate_paired_comparison_videos(
            sdir,
            args.profile,
            hybrid_video_path=vid_hybrid,
            compare_video_path=vid_compare,
        )
        print(json.dumps(summary, indent=2, ensure_ascii=False))
        return 0

    results: Dict[str, Any] = {"profile": str(args.profile), "sessions": []}

    for sname in SESSIONS:
        sdir = args.dataset_root / sname
        if not (sdir / "session.sqlite3").is_file():
            continue
        res_stable = evaluate_session_causal(sdir, args.profile, "move_aligned")
        res_hybrid = evaluate_session_causal(sdir, args.profile, "hybrid_preview")
        if not args.no_video and sname == "P01_B04_Caminata_Natural":
            generate_paired_comparison_videos(
                sdir,
                args.profile,
                hybrid_video_path=args.out_dir / "P01_B04_v032_preview_hybrid.mp4",
                compare_video_path=args.out_dir / "P01_B04_v032_preview_compare_stable_vs_hybrid.mp4",
                stable_video_path=args.out_dir / "P01_B04_v032_preview_stable.mp4",
            )
        results["sessions"].append(res_stable)
        results["sessions"].append(res_hybrid)

    out_json = args.out_dir / "v032_preview_verification.json"
    out_json.write_text(json.dumps(results, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

    print("=== Verificacion Causal ANDA V0.3.2 Preview ===")
    print(f"{'Sesion':<26} | {'Modo':<14} | {'Walk%':>6} | {'Hand%':>6} | {'Vis%':>6} | {'Hid%':>6} | {'Dist(m)':>7} | {'Drift(mm)':>9} | {'Mov/Gaze':>8}")
    print("-" * 106)
    for r in results["sessions"]:
        print(
            f"{r['session']:<26} | {r['heading_mode']:<14} | "
            f"{r['walking_pct']:6.2f} | {r['handling_pct']:6.2f} | "
            f"{r['visible_pct']:6.2f} | {r['gaze_hidden_pct']:6.2f} | "
            f"{r['total_distance_m']:7.2f} | {r['max_world_drift_mm']:9.5f} | "
            f"{r['realign_move']:>3}/{r['realign_gaze']:<4}"
        )
    print(f"\nReporte JSON: {out_json}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

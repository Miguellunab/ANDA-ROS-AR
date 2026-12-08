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
from anda_ar_v03.spatial_core import SpatialFloorCore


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
    args = parser.parse_args()

    args.out_dir.mkdir(parents=True, exist_ok=True)
    results: Dict[str, Any] = {"profile": str(args.profile), "sessions": []}

    for sname in SESSIONS:
        sdir = args.dataset_root / sname
        if not (sdir / "session.sqlite3").is_file():
            continue
        vid_stable = (
            args.out_dir / "P01_B04_v032_preview_stable.mp4"
            if (not args.no_video and sname == "P01_B04_Caminata_Natural")
            else None
        )
        vid_hybrid = (
            args.out_dir / "P01_B04_v032_preview_hybrid_turn.mp4"
            if (not args.no_video and sname == "P01_B04_Caminata_Natural")
            else None
        )
        res_stable = evaluate_session_causal(sdir, args.profile, "move_aligned", save_video_path=vid_stable)
        res_hybrid = evaluate_session_causal(
            sdir,
            args.profile,
            "hybrid_preview",
            save_video_path=vid_hybrid,
            video_t_range=(42.0, 53.0) if vid_hybrid else None,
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

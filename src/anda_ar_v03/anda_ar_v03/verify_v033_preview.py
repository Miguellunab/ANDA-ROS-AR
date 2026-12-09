"""Verificación causal ligera para ANDA V0.3.3 Preview sobre P01_B01..B04 (sin vídeos ni barridos)."""

from __future__ import annotations

import argparse
from collections import Counter
import json
from pathlib import Path
from typing import Any, Dict, List, Optional

import numpy as np

from anda_ar_v03.calibration import load_calibration_config
from anda_ar_v03.lab_progressive_heading import _feed_imu_until
from anda_ar_v03.spatial_core import SpatialFloorCore
from anda_ar_v03.verify_v032_preview import DEFAULT_DATASET_ROOT, SESSIONS, _load_session_streams


REPO_ROOT = Path(__file__).resolve().parents[3]
V033_PROFILE = REPO_ROOT / "config" / "v033" / "viture_v033_profile.yaml"
DEFAULT_OUT_JSON = Path("/Volumes/HumanDev/ANDA/Cache/v033-runtime/logs/v033_verify_summary.json")


def _run_session_at_ros2_rate(
    session_dir: Path,
    heading_mode: str,
    motion_rate_mode: str,
    step_period_s: float = 0.033,
) -> Dict[str, Any]:
    db_path = session_dir / "session.sqlite3"
    start_ns, imu_list, pose_list, _ = _load_session_streams(db_path)

    calib = load_calibration_config(V033_PROFILE)
    calib.spatial_dev.heading_mode = heading_mode
    calib.spatial_dev.motion_filter_rate_mode = motion_rate_mode
    calib.spatial_dev.motion_filter_fs_hz = 1.0 / step_period_s
    core = SpatialFloorCore(calib, auto_calibrate_on_lock=True, heading_mode=heading_mode)

    imu_idx = 0
    prev_acc: Optional[np.ndarray] = None
    prev_imu_ns: Optional[int] = None
    next_tick_s = -1.0
    counts: Counter[str] = Counter()
    ev_kinds: Counter[str] = Counter()
    az_vals: List[float] = []
    first_dists: List[float] = []
    max_drift_mm = 0.0
    abrupt_wipes = 0
    prev_vis_ids: set[int] = set()
    ref_xy: Dict[int, np.ndarray] = {}
    last_st = None
    eff_hz_vals: List[float] = []

    for hns, res, st_raw, p7 in pose_list:
        t_s = (hns - start_ns) * 1e-9
        status = st_raw if res == 0 else 1
        imu_idx, prev_acc, prev_imu_ns, agg = _feed_imu_until(
            imu_list, imu_idx, hns, prev_acc, prev_imu_ns
        )
        if agg is not None:
            am, grms, jmax, n_agg = agg
            core.ingest_imu_agg(am, grms, jmax, n_agg, t_s)
        core.ingest_gl_pose(p7, hns, 1, status, t_s)

        if t_s < next_tick_s:
            continue
        if next_tick_s < 0.0:
            next_tick_s = t_s
        while next_tick_s <= t_s:
            next_tick_s += step_period_s

        st = core.step(t_s)
        last_st = st
        for ev in core.drain_logged_events():
            ev_kinds[ev.kind] += 1
        if st.pose_status != 0 or st.z_floor_m is None:
            continue
        counts[st.motion_state] += 1
        az_vals.append(float(st.az_rms))
        if st.effective_motion_hz > 1.0:
            eff_hz_vals.append(float(st.effective_motion_hz))
        if st.first_visible_dist_m is not None:
            first_dists.append(float(st.first_visible_dist_m))

        cur_vis_ids: set[int] = set()
        for ln in st.lines_snapshot:
            if ln.line_id not in ref_xy:
                ref_xy[ln.line_id] = ln.center_xy.copy()
            else:
                drift_mm = float(np.linalg.norm(ln.center_xy - ref_xy[ln.line_id])) * 1000.0
                if drift_mm > max_drift_mm:
                    max_drift_mm = drift_mm
            if ln.in_glasses_fov and ln.opacity > 0.05:
                cur_vis_ids.add(ln.line_id)
        if len(prev_vis_ids) >= 2 and len(cur_vis_ids) >= 2 and len(prev_vis_ids & cur_vis_ids) == 0:
            abrupt_wipes += 1
        prev_vis_ids = cur_vis_ids

    n_steps = max(1, sum(counts.values()))
    return {
        "session": session_dir.name,
        "heading_mode": heading_mode,
        "motion_rate_mode": motion_rate_mode,
        "steps": n_steps,
        "walking_pct": round(100.0 * counts["WALKING"] / n_steps, 2),
        "az_rms_median": round(float(np.median(az_vals)) if az_vals else 0.0, 4),
        "eff_hz_median": round(float(np.median(eff_hz_vals)) if eff_hz_vals else 0.0, 2),
        "biquad_fs_hz": round(float(last_st.motion_biquad_fs_hz) if last_st is not None else 0.0, 2),
        "total_distance_m": round(float(last_st.total_distance_m) if last_st is not None else 0.0, 3),
        "max_drift_mm": round(max_drift_mm, 6),
        "abrupt_wipes": abrupt_wipes,
        "first_vis_med_m": round(float(np.median(first_dists)) if first_dists else 0.0, 3),
        "realign_move": int(ev_kinds.get("TRACK_REALIGNED_TO_MOVE", 0)),
        "realign_gaze": int(ev_kinds.get("TRACK_ANTICIPATED_GAZE", 0)),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Verificación causal ligera ANDA V0.3.3 Preview")
    parser.add_argument("--dataset-root", type=Path, default=DEFAULT_DATASET_ROOT)
    parser.add_argument("--out-json", type=Path, default=DEFAULT_OUT_JSON)
    args = parser.parse_args()

    variants = [
        ("hybrid_preview", "adaptive"),
        ("move_aligned", "adaptive"),
        ("hybrid_preview", "legacy_60hz"),
    ]
    rows: List[Dict[str, Any]] = []
    for sname in SESSIONS:
        sdir = args.dataset_root / sname
        for hmode, rmode in variants:
            res = _run_session_at_ros2_rate(sdir, hmode, rmode)
            rows.append(res)
            assert res["max_drift_mm"] < 1e-4, f"Deriva inesperada en {sname}: {res['max_drift_mm']}"
            assert res["abrupt_wipes"] == 0, f"Wipes abruptos en {sname}: {res['abrupt_wipes']}"
            if sname == "P01_B01_Cabeza_Estatica":
                assert res["walking_pct"] == 0.0, f"Falsa marcha en B01: {res}"
                assert res["realign_gaze"] == 0, f"Falsa anticipacion en B01: {res}"

    print(
        f"{'Sesion':26s} {'Modo':15s} {'Filtro':11s} {'Walk%':>6s} {'AzMed':>7s} {'EffHz':>6s} "
        f"{'BqFs':>6s} {'Dist':>6s} {'1aRef':>6s} {'Mov/Mir':>7s}"
    )
    for r in rows:
        print(
            f"{r['session']:26s} {r['heading_mode']:15s} {r['motion_rate_mode']:11s} "
            f"{r['walking_pct']:6.2f} {r['az_rms_median']:7.4f} {r['eff_hz_median']:6.2f} "
            f"{r['biquad_fs_hz']:6.2f} {r['total_distance_m']:6.3f} {r['first_vis_med_m']:6.3f} "
            f"{r['realign_move']:>3d}/{r['realign_gaze']:<3d}"
        )

    args.out_json.parent.mkdir(parents=True, exist_ok=True)
    args.out_json.write_text(json.dumps({"rows": rows}, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"Verificacion V0.3.3 OK -> {args.out_json}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

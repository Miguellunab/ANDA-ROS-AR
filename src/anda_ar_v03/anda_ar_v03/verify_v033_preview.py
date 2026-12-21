"""Verificación causal ligera para ANDA V0.3.3 Preview sobre P01_B01..B04 (sin vídeos ni barridos)."""

from __future__ import annotations

import argparse
from collections import Counter
import json
import math
import os
from pathlib import Path
from typing import Any, Dict, List, Optional

import numpy as np

from anda_ar_v03.calibration import load_calibration_config
from anda_ar_v03.lab_progressive_heading import _feed_imu_until
from anda_ar_v03.spatial_core import SpatialFloorCore
from anda_ar_v03.verify_v032_preview import DEFAULT_DATASET_ROOT as _V032_DATASET_ROOT, SESSIONS, _load_session_streams


REPO_ROOT = Path(__file__).resolve().parents[3]
V033_PROFILE = REPO_ROOT / "config" / "v033" / "viture_v033_profile.yaml"
DEFAULT_DATASET_ROOT = Path(os.environ.get("ANDA_DATASET_ROOT", str(_V032_DATASET_ROOT)))
DEFAULT_OUT_JSON = Path(
    os.environ.get("ANDA_VERIFY_OUT", str(REPO_ROOT / ".runtime" / "logs" / "v033_verify_summary.json"))
)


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


def _ros_ypr_to_gl_pose(pos_ros: List[float], yaw_deg: float, pitch_deg: float, roll_deg: float = 0.0) -> List[float]:
    cy = math.cos(math.radians(yaw_deg) * 0.5)
    sy = math.sin(math.radians(yaw_deg) * 0.5)
    cp = math.cos(math.radians(pitch_deg) * 0.5)
    sp = math.sin(math.radians(pitch_deg) * 0.5)
    cr = math.cos(math.radians(roll_deg) * 0.5)
    sr = math.sin(math.radians(roll_deg) * 0.5)
    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return [float(-pos_ros[1]), float(pos_ros[2]), float(-pos_ros[0]), float(w), float(-y), float(z), float(-x)]


def _run_synthetic_verification() -> List[Dict[str, Any]]:
    """Verificación determinista autocontenida (pausa + caminata + giro + mirada abajo) sin SQLite."""
    rows: List[Dict[str, Any]] = []
    for heading_mode, motion_mode in (("hybrid_preview", "adaptive"), ("move_aligned", "adaptive")):
        calib = load_calibration_config(V033_PROFILE)
        calib.spatial_dev.heading_mode = heading_mode
        calib.spatial_dev.motion_filter_rate_mode = motion_mode
        calib.spatial_dev.motion_filter_fs_hz = 30.303
        core = SpatialFloorCore(calib, auto_calibrate_on_lock=True, heading_mode=heading_mode)

        dt = 0.033
        steps = 240  # ~7.9 s
        counts: Counter[str] = Counter()
        max_drift_mm = 0.0
        abrupt_wipes = 0
        prev_vis_ids: set[int] = set()
        ref_xy: Dict[int, np.ndarray] = {}
        ev_kinds: Counter[str] = Counter()
        pos_x, pos_y = 0.0, 0.0
        last_st = None

        for i in range(steps):
            t_s = i * dt
            # Fase 0..2s: pausa mirando abajo; 2..5s: caminata recto +X; 5..8s: giro +40 deg caminando
            if t_s < 2.0:
                yaw_deg = 0.0
                pitch_deg = 46.0
                az_extra = 0.0
            elif t_s < 5.0:
                yaw_deg = 0.0
                pitch_deg = 48.0
                pos_x += 0.85 * dt
                az_extra = 1.6 * math.sin(2.0 * math.pi * 1.85 * t_s)
            else:
                yaw_deg = 42.0
                pitch_deg = 48.0
                rad = math.radians(yaw_deg)
                pos_x += 0.80 * math.cos(rad) * dt
                pos_y += 0.80 * math.sin(rad) * dt
                az_extra = 1.6 * math.sin(2.0 * math.pi * 1.85 * t_s)

            p7 = _ros_ypr_to_gl_pose([pos_x, pos_y, 1.65], yaw_deg, pitch_deg)
            core.ingest_imu_agg([0.0, 0.0, 9.72 + az_extra], 0.1, 10.0, 16, t_s)
            core.ingest_gl_pose(p7, int(t_s * 1e9), 1, 0, t_s)
            st = core.step(t_s)
            last_st = st
            for ev in core.drain_logged_events():
                ev_kinds[ev.kind] += 1
            counts[st.motion_state] += 1
            cur_vis_ids: set[int] = set()
            for ln in st.lines_snapshot:
                if ln.line_id not in ref_xy:
                    ref_xy[ln.line_id] = ln.center_xy.copy()
                else:
                    drift_mm = float(np.linalg.norm(ln.center_xy - ref_xy[ln.line_id])) * 1000.0
                    max_drift_mm = max(max_drift_mm, drift_mm)
                if ln.in_glasses_fov and ln.opacity > 0.05:
                    cur_vis_ids.add(ln.line_id)
            if len(prev_vis_ids) >= 2 and len(cur_vis_ids) >= 2 and len(prev_vis_ids & cur_vis_ids) == 0:
                abrupt_wipes += 1
            prev_vis_ids = cur_vis_ids

        assert last_st is not None
        assert max_drift_mm < 1e-4, f"Deriva en test sintetico: {max_drift_mm}"
        assert abrupt_wipes == 0, f"Wipes en test sintetico: {abrupt_wipes}"
        assert counts["WALKING"] > 0, f"No detecto caminata en test sintetico ({heading_mode})"
        assert ev_kinds.get("TRACK_REALIGNED_TO_MOVE", 0) >= 1, f"No realineo rumbo en giro ({heading_mode})"
        rows.append({
            "session": "SYNTHETIC_WALK_TURN",
            "heading_mode": heading_mode,
            "motion_rate_mode": motion_mode,
            "steps": steps,
            "walking_pct": round(100.0 * counts["WALKING"] / steps, 2),
            "total_distance_m": round(float(last_st.total_distance_m), 3),
            "max_drift_mm": round(max_drift_mm, 6),
            "abrupt_wipes": abrupt_wipes,
            "realign_move": int(ev_kinds.get("TRACK_REALIGNED_TO_MOVE", 0)),
            "realign_gaze": int(ev_kinds.get("TRACK_ANTICIPATED_GAZE", 0)),
        })
    return rows


def _compare_with_baseline(rows: List[Dict[str, Any]], baseline_path: Path) -> bool:
    base_data = json.loads(baseline_path.read_text(encoding="utf-8"))
    base_rows = base_data.get("rows", [])
    base_map = {
        (r["session"], r["heading_mode"], r["motion_rate_mode"]): r
        for r in base_rows
    }
    all_ok = True
    print("\nComparacion MAC vs LOCAL:")
    print(f"{'Sesion':26s} {'Modo':15s} {'Filtro':11s} {'dWalk%':>7s} {'dAzMed':>8s} {'dDist':>7s} {'d1aRef':>7s} {'Mov/Mir':>11s} {'Estado':>6s}")
    for r in rows:
        key = (r["session"], r["heading_mode"], r["motion_rate_mode"])
        b = base_map.get(key)
        if b is None:
            print(f"{r['session']:26s} {r['heading_mode']:15s} {r['motion_rate_mode']:11s}   FALTA EN BASELINE -> FAIL")
            all_ok = False
            continue
        dw = abs(float(r["walking_pct"]) - float(b["walking_pct"]))
        da = abs(float(r["az_rms_median"]) - float(b["az_rms_median"]))
        dd = abs(float(r["total_distance_m"]) - float(b["total_distance_m"]))
        d1 = abs(float(r["first_vis_med_m"]) - float(b["first_vis_med_m"]))
        ok = (
            dw <= 0.05
            and da <= 0.005
            and dd <= 0.005
            and d1 <= 0.01
            and float(r["max_drift_mm"]) < 1e-4
            and int(r["abrupt_wipes"]) == 0
            and int(r["realign_move"]) == int(b["realign_move"])
            and int(r["realign_gaze"]) == int(b["realign_gaze"])
        )
        if not ok:
            all_ok = False
        mov_mir = f"{r['realign_move']}/{r['realign_gaze']}={b['realign_move']}/{b['realign_gaze']}"
        print(
            f"{r['session']:26s} {r['heading_mode']:15s} {r['motion_rate_mode']:11s} "
            f"{dw:7.3f} {da:8.5f} {dd:7.4f} {d1:7.4f} {mov_mir:>11s} {'PASS' if ok else 'FAIL':>6s}"
        )
    return all_ok


def main() -> int:
    parser = argparse.ArgumentParser(description="Verificación causal ligera ANDA V0.3.3 Preview")
    parser.add_argument("--dataset-root", type=Path, default=DEFAULT_DATASET_ROOT)
    parser.add_argument("--out-json", type=Path, default=DEFAULT_OUT_JSON)
    parser.add_argument("--compare-baseline", type=Path, default=None)
    parser.add_argument("--synthetic", action="store_true")
    args = parser.parse_args()

    if args.synthetic:
        syn_rows = _run_synthetic_verification()
        for r in syn_rows:
            print(
                f"{r['session']:22s} {r['heading_mode']:15s} {r['motion_rate_mode']:10s} "
                f"walk={r['walking_pct']:.1f}% dist={r['total_distance_m']:.2f}m "
                f"drift={r['max_drift_mm']:.6f}mm wipes={r['abrupt_wipes']} mov={r['realign_move']}"
            )
        args.out_json.parent.mkdir(parents=True, exist_ok=True)
        args.out_json.write_text(json.dumps({"rows": syn_rows}, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        print(f"Verificacion sintetica V0.3.3 OK -> {args.out_json}")
        return 0

    variants = [
        ("hybrid_preview", "adaptive"),
        ("move_aligned", "adaptive"),
        ("hybrid_preview", "legacy_60hz"),
    ]
    rows: List[Dict[str, Any]] = []
    for sname in SESSIONS:
        sdir = args.dataset_root / sname
        if not (sdir / "session.sqlite3").is_file():
            raise FileNotFoundError(
                f"No se encontro {sdir / 'session.sqlite3'}. Usa --dataset-root <ruta_P01> o --synthetic."
            )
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

    if args.compare_baseline is not None:
        if not _compare_with_baseline(rows, args.compare_baseline):
            print("ERROR: Divergencia respecto a la linea base del Mac.", flush=True)
            return 2
        print("Equivalencia MAC vs LOCAL: 100% PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

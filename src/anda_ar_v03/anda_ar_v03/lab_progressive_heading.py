"""Laboratorio causal offline para transición progresiva, modo híbrido y frecuencia del filtro causal (ANDA V0.3.2)."""

from __future__ import annotations

import argparse
from collections import Counter
import copy
import json
import math
from pathlib import Path
import sqlite3
from typing import Any, Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

from anda_ar_v03.calibration import AndaCalibrationConfig, load_calibration_config
from anda_ar_v03.dev_dashboard import compose_preview_dashboard
from anda_ar_v03.motion_filter import CausalBiquad
from anda_ar_v03.pose_buffer import gl_pose_to_ros
from anda_ar_v03.spatial_core import SpatialFloorCore, SpatialStatus, segment_2d_distance
from anda_ar_v03.verify_v032_preview import (
    DEFAULT_DATASET_ROOT,
    SESSIONS,
    STREAM_RGB,
    _load_session_streams,
    _signed_deg_diff,
)

REPO_ROOT = Path(__file__).resolve().parents[3]
ORIG_PROFILE = REPO_ROOT / "config" / "v032" / "viture_preview_profile.yaml"
EXP_PROFILE = REPO_ROOT / "config" / "v032" / "progressive_heading_exp_profile.yaml"
DEFAULT_LAB_RESULTS = Path("/Volumes/HumanDev/ANDA/Results/V032-Progressive-Heading-Lab")


def _biquad_gain(bq: CausalBiquad, fs_run: float, f_hz: float) -> float:
    w = 2.0 * math.pi * f_hz / fs_run
    z_inv = complex(math.cos(w), -math.sin(w))
    num = bq.b0 + bq.b1 * z_inv + bq.b2 * (z_inv ** 2)
    den = 1.0 + bq.a1 * z_inv + bq.a2 * (z_inv ** 2)
    return float(abs(num / den))


def _feed_imu_until(
    imu_list: List[Tuple[int, np.ndarray]],
    imu_idx: int,
    hns: int,
    prev_acc: Optional[np.ndarray],
    prev_imu_ns: Optional[int],
) -> Tuple[int, Optional[np.ndarray], Optional[int], Optional[Tuple[List[float], float, float, int]]]:
    n_imu = len(imu_list)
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
    if n_agg == 0:
        return imu_idx, prev_acc, prev_imu_ns, None
    return (
        imu_idx,
        prev_acc,
        prev_imu_ns,
        ((acc_sum / float(n_agg)).tolist(), math.sqrt(gyr_sq_sum / float(n_agg)), jerk_max, n_agg),
    )


def run_motion_filter_rate_study(dataset_root: Path, out_dir: Path) -> Dict[str, Any]:
    """Estudio A: frecuencia efectiva del filtro causal (60 Hz vs ~30.3 Hz ROS 2) sin modificar v03_node."""
    bq60 = CausalBiquad(fs=60.0, f_lo=0.85, f_hi=3.0)
    bq30 = CausalBiquad(fs=30.303, f_lo=0.85, f_hi=3.0)
    freqs = [0.4, 0.6, 0.85, 1.0, 1.5, 1.8, 2.0, 2.5, 3.0, 4.0]
    analytical_biquad = [
        {
            "freq_hz": f,
            "gain_bq60_at_60hz": round(_biquad_gain(bq60, 60.0, f), 4),
            "gain_bq60_at_30_3hz": round(_biquad_gain(bq60, 30.303, f), 4),
            "gain_bq30_at_30_3hz": round(_biquad_gain(bq30, 30.303, f), 4),
        }
        for f in freqs
    ]

    regimes = [
        ("60Hz_fs60", 0.0, 60.0, False),
        ("30_3Hz_fs60_ros2_current", 0.033, 60.0, False),
        ("30_3Hz_fs30_only", 0.033, 30.303, False),
        ("30_3Hz_fs30_accum_imu", 0.033, 30.303, True),
    ]

    stream_rates: List[Dict[str, Any]] = []
    measured_runs: List[Dict[str, Any]] = []

    for sname in SESSIONS:
        db_path = dataset_root / sname / "session.sqlite3"
        if not db_path.is_file():
            continue
        start_ns, imu_list, pose_list, rgb_list = _load_session_streams(db_path)
        t_pose = np.array([(x[0] - start_ns) * 1e-9 for x in pose_list])
        t_imu = np.array([(x[0] - start_ns) * 1e-9 for x in imu_list])
        t_rgb = np.array([(x[0] - start_ns) * 1e-9 for x in rgb_list])
        stream_rates.append(
            {
                "session": sname,
                "duration_s": round(float(t_pose[-1] - t_pose[0]), 2),
                "pose_hz_median": round(float(1.0 / np.median(np.diff(t_pose))), 2),
                "imu_hz_median": round(float(1.0 / np.median(np.diff(t_imu))), 2),
                "rgb_hz_median": round(float(1.0 / np.median(np.diff(t_rgb))), 2),
            }
        )

        for rname, step_period_s, bq_fs, accum_imu in regimes:
            for hmode in ("move_aligned", "hybrid_preview"):
                calib = load_calibration_config(ORIG_PROFILE)
                calib.spatial_dev.heading_mode = hmode
                core = SpatialFloorCore(calib, auto_calibrate_on_lock=True, heading_mode=hmode)
                core.motion_filter._biquad = CausalBiquad(fs=bq_fs, f_lo=0.85, f_hi=3.0)

                imu_idx = 0
                prev_acc: Optional[np.ndarray] = None
                prev_imu_ns: Optional[int] = None
                next_step = -1.0
                counts: Counter[str] = Counter()
                az_vals: List[float] = []
                n_steps = 0
                prev_tid: Optional[int] = None
                realign_move = 0
                realign_gaze = 0
                gaze_t: List[float] = []

                # Acumulador opcional entre ticks de 33ms
                acc_buf = np.zeros(3, dtype=np.float64)
                gyr_sq_buf = 0.0
                jmax_buf = 0.0
                n_buf = 0

                for hns, res, st_raw, p7 in pose_list:
                    t_s = (hns - start_ns) * 1e-9
                    status = st_raw if res == 0 else 1
                    imu_idx, prev_acc, prev_imu_ns, agg = _feed_imu_until(
                        imu_list, imu_idx, hns, prev_acc, prev_imu_ns
                    )
                    if agg is not None:
                        am, grms, jmax, n_agg = agg
                        if accum_imu:
                            acc_buf += np.asarray(am, dtype=np.float64) * float(n_agg)
                            gyr_sq_buf += (grms * grms) * float(n_agg)
                            jmax_buf = max(jmax_buf, jmax)
                            n_buf += n_agg
                        else:
                            core.ingest_imu_agg(am, grms, jmax, n_agg, t_s)
                    core.ingest_gl_pose(p7, hns, 1, status, t_s)

                    if step_period_s <= 0.0 or t_s >= next_step:
                        if next_step < 0.0:
                            next_step = t_s
                        while step_period_s > 0.0 and next_step <= t_s:
                            next_step += step_period_s
                        if accum_imu and n_buf > 0:
                            core.ingest_imu_agg(
                                (acc_buf / float(n_buf)).tolist(),
                                math.sqrt(gyr_sq_buf / float(n_buf)),
                                jmax_buf,
                                n_buf,
                                t_s,
                            )
                            acc_buf[:] = 0.0
                            gyr_sq_buf = 0.0
                            jmax_buf = 0.0
                            n_buf = 0

                        sp = core.step(t_s)
                        if core.track is not None:
                            tid = core.track.track_id
                            if prev_tid is not None and tid != prev_tid:
                                if core.heading_tracker.last_realign_reason == "GAZE":
                                    realign_gaze += 1
                                    gaze_t.append(round(t_s, 2))
                                else:
                                    realign_move += 1
                            prev_tid = tid
                        if sp.pose_status == 0:
                            n_steps += 1
                            counts[sp.motion_state] += 1
                            az_vals.append(float(sp.az_rms))

                d = max(1, n_steps)
                measured_runs.append(
                    {
                        "session": sname,
                        "heading_mode": hmode,
                        "regime": rname,
                        "step_period_s": step_period_s,
                        "biquad_fs_hz": bq_fs,
                        "accum_imu_between_ticks": accum_imu,
                        "stable_steps": n_steps,
                        "walking_pct": round(100.0 * counts["WALKING"] / d, 2),
                        "handling_pct": round(100.0 * counts["HANDLING"] / d, 2),
                        "head_scan_pct": round(100.0 * counts["HEAD_SCAN"] / d, 2),
                        "pause_pct": round(100.0 * counts["PAUSE"] / d, 2),
                        "total_distance_m": round(core.total_distance_m, 3),
                        "az_rms_median": round(float(np.median(az_vals)) if az_vals else 0.0, 4),
                        "az_rms_p90": round(float(np.percentile(az_vals, 90)) if az_vals else 0.0, 4),
                        "realign_move": realign_move,
                        "realign_gaze": realign_gaze,
                        "gaze_events_t_s": gaze_t,
                    }
                )

    report = {
        "note": "v03_node.py usa plan_period=0.033s (~30.303 Hz) mientras CausalBiquad esta disenado con fs=60.0 Hz. Estudio ejecutado sin alterar v03_node.py.",
        "measured_real": {
            "dataset_stream_rates": stream_rates,
            "causal_rate_comparison": measured_runs,
        },
        "analytical_estimates": {
            "biquad_frequency_response": analytical_biquad,
            "interpretation": "Al ejecutar CausalBiquad(fs=60) a 30.303 Hz, el eje de frecuencias normalizado se comprime ~1.98x: el paso de banda nominal [0.85..3.0 Hz] pasa a [0.43..1.52 Hz], atenuando frecuencias reales de pasos (1.6-2.2 Hz) ~35-45%.",
        },
    }
    out_path = out_dir / "motion_filter_rate_study.json"
    out_path.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    return report


def _build_pose_ground_truth(pose_list: List[Tuple[int, int, int, List[float]]], start_ns: int) -> List[Tuple[float, np.ndarray]]:
    gt: List[Tuple[float, np.ndarray]] = []
    for hns, res, st_raw, p7 in pose_list:
        if res == 0 and st_raw == 0:
            pos_ros, _ = gl_pose_to_ros(p7)
            gt.append(((hns - start_ns) * 1e-9, pos_ros[:2].copy()))
    return gt


def _classify_gaze_anticipation(
    sname: str,
    t_ev: float,
    anticipated_deg: float,
    prev_track_deg: float,
    pose_gt: List[Tuple[float, np.ndarray]],
) -> Dict[str, Any]:
    if sname == "P01_B01_Cabeza_Estatica":
        return {
            "t_s": round(t_ev, 2),
            "prev_track_deg": round(prev_track_deg, 1),
            "anticipated_deg": round(anticipated_deg, 1),
            "classification": "false_anticipation",
            "reason": "STATIC_SESSION_B01",
            "lead_time_s": None,
            "future_walk_deg": None,
            "heading_error_deg": None,
        }
    # Buscar posición en t_ev y primer desplazamiento real >= 0.45 m dentro de los siguientes 4.0 s
    idx0 = 0
    while idx0 < len(pose_gt) - 1 and pose_gt[idx0][0] < t_ev:
        idx0 += 1
    p0 = pose_gt[idx0][1]
    t_walk: Optional[float] = None
    walk_deg: Optional[float] = None
    for k in range(idx0 + 1, len(pose_gt)):
        tk, pk = pose_gt[k]
        if (tk - t_ev) > 4.0:
            break
        disp = pk - p0
        if float(np.linalg.norm(disp)) >= 0.45:
            t_walk = tk
            walk_deg = math.degrees(math.atan2(float(disp[1]), float(disp[0])))
            break
    if t_walk is None or walk_deg is None:
        return {
            "t_s": round(t_ev, 2),
            "prev_track_deg": round(prev_track_deg, 1),
            "anticipated_deg": round(anticipated_deg, 1),
            "classification": "false_anticipation",
            "reason": "NO_WALK_FOLLOWED_4S",
            "lead_time_s": None,
            "future_walk_deg": None,
            "heading_error_deg": None,
        }
    err = _signed_deg_diff(walk_deg, anticipated_deg)
    is_true = abs(err) <= 35.0
    return {
        "t_s": round(t_ev, 2),
        "prev_track_deg": round(prev_track_deg, 1),
        "anticipated_deg": round(anticipated_deg, 1),
        "classification": "true_anticipation" if is_true else "false_anticipation",
        "reason": "MATCHES_POST_PAUSE_WALK" if is_true else "MISMATCH_POST_PAUSE_WALK",
        "lead_time_s": round(t_walk - t_ev, 2),
        "future_walk_deg": round(walk_deg, 1),
        "heading_error_deg": round(err, 1),
    }


def _apply_sweep_params(calib: AndaCalibrationConfig, params: Dict[str, Any]) -> None:
    s = calib.spatial_dev
    s.heading_mode = "hybrid_preview"
    for k, v in params.items():
        setattr(s, k, v)


def run_hybrid_sweep(dataset_root: Path, out_dir: Path) -> Dict[str, Any]:
    """Estudio B: barrido de parámetros del modo híbrido sobre P01_B01..B04."""
    sweep_configs: List[Tuple[str, Dict[str, Any]]] = [
        (
            "ORIG_V032",
            {
                "gaze_anticipate_pause_min_s": 0.45,
                "gaze_anticipate_deg": 28.0,
                "gaze_anticipate_hold_s": 0.65,
                "gaze_anticipate_max_omega_rads": 0.35,
                "gaze_anticipate_max_gyr_rms": 0.45,
                "gaze_anticipate_cone_deg": 12.0,
                "gaze_anticipate_cooldown_s": 0.85,
                "gaze_anticipate_use_short_omega": False,
                "gaze_anticipate_require_down_gaze": False,
                "gaze_anticipate_soft_decay_rate": 0.0,
            },
        ),
        (
            "SWEEP_01_fast_loose_no_dg",
            {
                "gaze_anticipate_pause_min_s": 0.30,
                "gaze_anticipate_deg": 25.0,
                "gaze_anticipate_hold_s": 0.40,
                "gaze_anticipate_max_omega_rads": 0.50,
                "gaze_anticipate_max_gyr_rms": 0.95,
                "gaze_anticipate_cone_deg": 15.0,
                "gaze_anticipate_cooldown_s": 0.85,
                "gaze_anticipate_use_short_omega": True,
                "gaze_anticipate_require_down_gaze": False,
                "gaze_anticipate_soft_decay_rate": 0.0,
            },
        ),
        (
            "SWEEP_02_no_downgaze_045",
            {
                "gaze_anticipate_pause_min_s": 0.35,
                "gaze_anticipate_deg": 30.0,
                "gaze_anticipate_hold_s": 0.45,
                "gaze_anticipate_max_omega_rads": 0.45,
                "gaze_anticipate_max_gyr_rms": 0.85,
                "gaze_anticipate_cone_deg": 14.0,
                "gaze_anticipate_cooldown_s": 0.85,
                "gaze_anticipate_use_short_omega": True,
                "gaze_anticipate_require_down_gaze": False,
                "gaze_anticipate_soft_decay_rate": 1.5,
            },
        ),
        (
            "SWEEP_03_strict_gyr045_hard",
            {
                "gaze_anticipate_pause_min_s": 0.40,
                "gaze_anticipate_deg": 30.0,
                "gaze_anticipate_hold_s": 0.55,
                "gaze_anticipate_max_omega_rads": 0.35,
                "gaze_anticipate_max_gyr_rms": 0.45,
                "gaze_anticipate_cone_deg": 12.0,
                "gaze_anticipate_cooldown_s": 0.85,
                "gaze_anticipate_use_short_omega": True,
                "gaze_anticipate_require_down_gaze": True,
                "gaze_anticipate_soft_decay_rate": 0.0,
            },
        ),
        (
            "SWEEP_04_balanced_045",
            {
                "gaze_anticipate_pause_min_s": 0.35,
                "gaze_anticipate_deg": 30.0,
                "gaze_anticipate_hold_s": 0.45,
                "gaze_anticipate_max_omega_rads": 0.45,
                "gaze_anticipate_max_gyr_rms": 0.85,
                "gaze_anticipate_cone_deg": 14.0,
                "gaze_anticipate_cooldown_s": 0.85,
                "gaze_anticipate_use_short_omega": True,
                "gaze_anticipate_require_down_gaze": True,
                "gaze_anticipate_soft_decay_rate": 1.5,
            },
        ),
        (
            "SWEEP_05_exp_selected_055",
            {
                "gaze_anticipate_pause_min_s": 0.35,
                "gaze_anticipate_deg": 30.0,
                "gaze_anticipate_hold_s": 0.55,
                "gaze_anticipate_max_omega_rads": 0.45,
                "gaze_anticipate_max_gyr_rms": 0.85,
                "gaze_anticipate_cone_deg": 14.0,
                "gaze_anticipate_cooldown_s": 0.85,
                "gaze_anticipate_use_short_omega": True,
                "gaze_anticipate_require_down_gaze": True,
                "gaze_anticipate_soft_decay_rate": 1.5,
            },
        ),
        (
            "SWEEP_06_conservative_065",
            {
                "gaze_anticipate_pause_min_s": 0.40,
                "gaze_anticipate_deg": 32.0,
                "gaze_anticipate_hold_s": 0.65,
                "gaze_anticipate_max_omega_rads": 0.40,
                "gaze_anticipate_max_gyr_rms": 0.70,
                "gaze_anticipate_cone_deg": 12.0,
                "gaze_anticipate_cooldown_s": 0.85,
                "gaze_anticipate_use_short_omega": True,
                "gaze_anticipate_require_down_gaze": True,
                "gaze_anticipate_soft_decay_rate": 1.0,
            },
        ),
        (
            "SWEEP_07_wide_cone16",
            {
                "gaze_anticipate_pause_min_s": 0.35,
                "gaze_anticipate_deg": 28.0,
                "gaze_anticipate_hold_s": 0.50,
                "gaze_anticipate_max_omega_rads": 0.50,
                "gaze_anticipate_max_gyr_rms": 1.10,
                "gaze_anticipate_cone_deg": 16.0,
                "gaze_anticipate_cooldown_s": 0.85,
                "gaze_anticipate_use_short_omega": True,
                "gaze_anticipate_require_down_gaze": True,
                "gaze_anticipate_soft_decay_rate": 1.5,
            },
        ),
        (
            "SWEEP_08_strict_deg35",
            {
                "gaze_anticipate_pause_min_s": 0.40,
                "gaze_anticipate_deg": 35.0,
                "gaze_anticipate_hold_s": 0.55,
                "gaze_anticipate_max_omega_rads": 0.45,
                "gaze_anticipate_max_gyr_rms": 0.85,
                "gaze_anticipate_cone_deg": 14.0,
                "gaze_anticipate_cooldown_s": 0.85,
                "gaze_anticipate_use_short_omega": True,
                "gaze_anticipate_require_down_gaze": True,
                "gaze_anticipate_soft_decay_rate": 1.5,
            },
        ),
    ]

    streams: Dict[str, Any] = {}
    for sname in SESSIONS:
        db_path = dataset_root / sname / "session.sqlite3"
        if not db_path.is_file():
            continue
        start_ns, imu_list, pose_list, _ = _load_session_streams(db_path)
        streams[sname] = (start_ns, imu_list, pose_list, _build_pose_ground_truth(pose_list, start_ns))

    sweep_out: List[Dict[str, Any]] = []
    for cfg_name, params in sweep_configs:
        sess_rows: Dict[str, Any] = {}
        total_true = 0
        total_false = 0
        b01_max_prog = 0.0
        for sname, (start_ns, imu_list, pose_list, pose_gt) in streams.items():
            calib = load_calibration_config(ORIG_PROFILE)
            _apply_sweep_params(calib, params)
            core = SpatialFloorCore(calib, auto_calibrate_on_lock=True, heading_mode="hybrid_preview")
            imu_idx = 0
            prev_acc: Optional[np.ndarray] = None
            prev_imu_ns: Optional[int] = None
            prev_tid: Optional[int] = None
            prev_trk_deg: Optional[float] = None
            realign_move = 0
            gaze_details: List[Dict[str, Any]] = []
            max_prog = 0.0

            for hns, res, st_raw, p7 in pose_list:
                t_s = (hns - start_ns) * 1e-9
                status = st_raw if res == 0 else 1
                imu_idx, prev_acc, prev_imu_ns, agg = _feed_imu_until(
                    imu_list, imu_idx, hns, prev_acc, prev_imu_ns
                )
                if agg is not None:
                    core.ingest_imu_agg(*agg, t_s)
                core.ingest_gl_pose(p7, hns, 1, status, t_s)
                sp = core.step(t_s)
                if sp.anticipate_progress > max_prog:
                    max_prog = float(sp.anticipate_progress)
                if core.track is not None:
                    tid = core.track.track_id
                    if prev_tid is not None and tid != prev_tid:
                        if core.heading_tracker.last_realign_reason == "GAZE":
                            gaze_details.append(
                                _classify_gaze_anticipation(
                                    sname,
                                    t_s,
                                    sp.track_heading_deg,
                                    prev_trk_deg if prev_trk_deg is not None else sp.track_heading_deg,
                                    pose_gt,
                                )
                            )
                        else:
                            realign_move += 1
                    prev_tid = tid
                    prev_trk_deg = sp.track_heading_deg

            n_true = sum(1 for g in gaze_details if g["classification"] == "true_anticipation")
            n_false = sum(1 for g in gaze_details if g["classification"] == "false_anticipation")
            total_true += n_true
            total_false += n_false
            if sname == "P01_B01_Cabeza_Estatica":
                b01_max_prog = max_prog
            sess_rows[sname] = {
                "realign_move": realign_move,
                "realign_gaze": len(gaze_details),
                "true_anticipations": n_true,
                "false_anticipations": n_false,
                "max_anticipate_progress": round(max_prog, 3),
                "events": gaze_details,
            }
        sweep_out.append(
            {
                "config_name": cfg_name,
                "params": params,
                "summary": {
                    "total_true_anticipations": total_true,
                    "total_false_anticipations": total_false,
                    "b01_max_anticipate_progress": round(b01_max_prog, 3),
                },
                "sessions": sess_rows,
            }
        )

    out_obj = {"measured_real": {"sweep_configs": sweep_out}}
    out_path = out_dir / "hybrid_sweep_results.json"
    out_path.write_text(json.dumps(out_obj, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    return out_obj


def _build_4way_variants() -> List[Tuple[str, str, AndaCalibrationConfig]]:
    c1 = load_calibration_config(ORIG_PROFILE)
    c1.spatial_dev.heading_mode = "move_aligned"
    c1.spatial_dev.progressive_transition = False

    c2 = load_calibration_config(ORIG_PROFILE)
    c2.spatial_dev.heading_mode = "hybrid_preview"
    c2.spatial_dev.progressive_transition = False

    c3 = load_calibration_config(EXP_PROFILE)
    c3.spatial_dev.heading_mode = "move_aligned"
    c3.spatial_dev.progressive_transition = True

    c4 = load_calibration_config(EXP_PROFILE)
    c4.spatial_dev.heading_mode = "hybrid_preview"
    c4.spatial_dev.progressive_transition = True

    return [
        ("01_stable_original", "1. ESTABLE ORIGINAL", c1),
        ("02_hybrid_original", "2. HIBRIDO ORIGINAL", c2),
        ("03_stable_progressive", "3. ESTABLE PROGRESIVO", c3),
        ("04_hybrid_progressive_exp", "4. HIBRIDO PROGRESIVO EXP", c4),
    ]


class _VariantMetricsTracker:
    def __init__(self, variant_id: str, sname: str, pose_gt: List[Tuple[float, np.ndarray]]) -> None:
        self.variant_id = variant_id
        self.sname = sname
        self.pose_gt = pose_gt

        self.state_counts: Counter[str] = Counter()
        self.motion_counts: Counter[str] = Counter()
        self.total_ticks = 0
        self.stable_ticks = 0
        self.pitch_vals: List[float] = []

        self.line_centers: Dict[int, List[np.ndarray]] = {}
        self.line_tangents: Dict[int, List[np.ndarray]] = {}
        self.line_times: Dict[int, Tuple[float, float]] = {}

        self.prev_tid: Optional[int] = None
        self.prev_trk_deg: Optional[float] = None
        self.prev_vis_ids: set[int] = set()
        self.prev_strong_vis_ids: set[int] = set()
        self.prev_vis_op: Dict[int, float] = {}
        self.prev_gaze_hidden: bool = True

        self.realign_move = 0
        self.realign_gaze = 0
        self.gaze_events: List[Dict[str, Any]] = []
        self.surviving_after_realign: List[int] = []
        self.abrupt_wipe_events = 0
        self.visual_jumps: List[float] = []
        self.visual_jump_events = 0
        self.vis_line_counts: List[int] = []
        self.vis_ticks_with_lines = 0
        self.cross_overlap_ticks = 0

    def update(self, core: SpatialFloorCore, sp: SpatialStatus, t_s: float) -> None:
        self.total_ticks += 1
        self.state_counts[sp.state_code] += 1
        if sp.pose_status != 0:
            self.prev_vis_ids = set()
            self.prev_strong_vis_ids = set()
            self.prev_vis_op = {}
            return

        self.stable_ticks += 1
        self.motion_counts[sp.motion_state] += 1
        self.pitch_vals.append(float(sp.ypr_deg[1]))

        cur_all_ids = {ln.line_id for ln in sp.lines_snapshot if ln.local_opacity > 0.02}
        if core.track is not None:
            tid = core.track.track_id
            if self.prev_tid is not None and tid != self.prev_tid:
                surv = len(self.prev_vis_ids & cur_all_ids)
                self.surviving_after_realign.append(surv)
                if core.heading_tracker.last_realign_reason == "GAZE":
                    self.realign_gaze += 1
                    self.gaze_events.append(
                        _classify_gaze_anticipation(
                            self.sname,
                            t_s,
                            sp.track_heading_deg,
                            self.prev_trk_deg if self.prev_trk_deg is not None else sp.track_heading_deg,
                            self.pose_gt,
                        )
                    )
                else:
                    self.realign_move += 1
            self.prev_tid = tid
            self.prev_trk_deg = sp.track_heading_deg

        is_gaze_hidden = sp.state_code == "ACTIVE_GAZE_HIDDEN"
        cur_vis_op: Dict[int, float] = {}
        cur_vis_ids: set[int] = set()
        cur_strong_ids: set[int] = set()
        active_vis_segs = []
        retiring_vis_segs = []

        for ln in sp.lines_snapshot:
            self.line_centers.setdefault(ln.line_id, []).append(ln.center_xy.copy())
            self.line_tangents.setdefault(ln.line_id, []).append(ln.tangent_xy.copy())
            if ln.opacity > 0.02 or ln.local_opacity > 0.02:
                if ln.line_id not in self.line_times:
                    self.line_times[ln.line_id] = (t_s, t_s)
                else:
                    self.line_times[ln.line_id] = (self.line_times[ln.line_id][0], t_s)
            if ln.in_glasses_fov and not is_gaze_hidden and ln.opacity > 0.015:
                cur_vis_ids.add(ln.line_id)
                cur_vis_op[ln.line_id] = float(ln.opacity)
                if ln.opacity >= 0.50:
                    cur_strong_ids.add(ln.line_id)
                if ln.opacity >= 0.35:
                    if ln.is_retiring:
                        retiring_vis_segs.append(ln.endpoints_xy())
                    else:
                        active_vis_segs.append(ln.endpoints_xy())

        self.vis_line_counts.append(len(cur_vis_ids))
        if cur_vis_ids:
            self.vis_ticks_with_lines += 1
            if active_vis_segs and retiring_vis_segs:
                has_overlap = False
                for ra, rb in retiring_vis_segs:
                    for aa, ab in active_vis_segs:
                        if segment_2d_distance(ra, rb, aa, ab) <= 0.18:
                            has_overlap = True
                            break
                    if has_overlap:
                        break
                if has_overlap:
                    self.cross_overlap_ticks += 1

        if (not is_gaze_hidden) and (not self.prev_gaze_hidden):
            dropped_strong = [
                lid for lid in self.prev_strong_vis_ids if cur_vis_op.get(lid, 0.0) <= 0.02
            ]
            if len(dropped_strong) >= 3:
                self.abrupt_wipe_events += 1

            all_keys = set(self.prev_vis_op.keys()) | set(cur_vis_op.keys())
            jump = sum(abs(cur_vis_op.get(k, 0.0) - self.prev_vis_op.get(k, 0.0)) for k in all_keys)
            self.visual_jumps.append(jump)
            if jump >= 2.0:
                self.visual_jump_events += 1

        self.prev_vis_ids = cur_vis_ids
        self.prev_strong_vis_ids = cur_strong_ids
        self.prev_vis_op = cur_vis_op
        self.prev_gaze_hidden = is_gaze_hidden

    def summary(self, core: SpatialFloorCore) -> Dict[str, Any]:
        max_drift_mm = 0.0
        for pts in self.line_centers.values():
            if len(pts) >= 2:
                arr = np.asarray(pts)
                d_mm = float(np.max(np.linalg.norm(arr - arr[0], axis=1))) * 1000.0
                max_drift_mm = max(max_drift_mm, d_mm)

        max_ang_drift_deg = 0.0
        for tans in self.line_tangents.values():
            if len(tans) >= 2:
                t0 = tans[0]
                for tk in tans[1:]:
                    dot = float(np.clip(np.dot(t0, tk), -1.0, 1.0))
                    ang = math.degrees(math.acos(dot))
                    max_ang_drift_deg = max(max_ang_drift_deg, ang)

        lifetimes = [t1 - t0 for t0, t1 in self.line_times.values()]
        denom_st = max(1, self.stable_ticks)
        denom_tot = max(1, self.total_ticks)

        true_g = [g for g in self.gaze_events if g["classification"] == "true_anticipation"]
        false_g = [g for g in self.gaze_events if g["classification"] == "false_anticipation"]
        leads = [float(g["lead_time_s"]) for g in true_g if g["lead_time_s"] is not None]
        errs = [abs(float(g["heading_error_deg"])) for g in true_g if g["heading_error_deg"] is not None]

        return {
            "session": self.sname,
            "variant": self.variant_id,
            "heading_mode": core.cfg.heading_mode,
            "progressive_transition": bool(core.cfg.progressive_transition),
            "pose_ticks": self.total_ticks,
            "stable_ticks": self.stable_ticks,
            "walking_pct": round(100.0 * self.motion_counts["WALKING"] / denom_st, 2),
            "handling_pct": round(100.0 * self.motion_counts["HANDLING"] / denom_st, 2),
            "head_scan_pct": round(100.0 * self.motion_counts["HEAD_SCAN"] / denom_st, 2),
            "pause_pct": round(100.0 * self.motion_counts["PAUSE"] / denom_st, 2),
            "visible_pct": round(100.0 * self.state_counts["ACTIVE_VISIBLE"] / denom_st, 2),
            "gaze_hidden_pct": round(100.0 * self.state_counts["ACTIVE_GAZE_HIDDEN"] / denom_st, 2),
            "out_of_fov_pct": round(100.0 * self.state_counts["ACTIVE_OUT_OF_FOV"] / denom_st, 2),
            "lost_pct": round(100.0 * self.state_counts["TRACKING_LOST"] / denom_tot, 2),
            "total_distance_m": round(core.total_distance_m, 3),
            "unique_line_ids": len(self.line_centers),
            "max_world_drift_mm": round(max_drift_mm, 6),
            "max_world_angle_drift_deg": round(max_ang_drift_deg, 6),
            "line_lifetime_mean_s": round(float(np.mean(lifetimes)) if lifetimes else 0.0, 3),
            "line_lifetime_median_s": round(float(np.median(lifetimes)) if lifetimes else 0.0, 3),
            "surviving_lines_after_realign_mean": round(
                float(np.mean(self.surviving_after_realign)) if self.surviving_after_realign else 0.0, 2
            ),
            "abrupt_wipe_events": self.abrupt_wipe_events,
            "visual_jump_max": round(float(max(self.visual_jumps)) if self.visual_jumps else 0.0, 3),
            "visual_jump_p95": round(
                float(np.percentile(self.visual_jumps, 95)) if self.visual_jumps else 0.0, 3
            ),
            "visual_jump_events": self.visual_jump_events,
            "simultaneous_visible_lines_p95": round(
                float(np.percentile(self.vis_line_counts, 95)) if self.vis_line_counts else 0.0, 1
            ),
            "simultaneous_visible_lines_max": int(max(self.vis_line_counts)) if self.vis_line_counts else 0,
            "cross_overlap_ticks_pct": round(
                100.0 * self.cross_overlap_ticks / max(1, self.vis_ticks_with_lines), 2
            ),
            "realign_move": self.realign_move,
            "realign_gaze": self.realign_gaze,
            "true_anticipations": len(true_g),
            "false_anticipations": len(false_g),
            "anticipation_lead_time_mean_s": round(float(np.mean(leads)) if leads else 0.0, 2),
            "anticipation_heading_error_mean_deg": round(float(np.mean(errs)) if errs else 0.0, 1),
            "anticipation_events": self.gaze_events,
        }


def _compose_4way_frame(
    frames: List[np.ndarray],
    statuses: List[SpatialStatus],
    titles: List[str],
    trackers: List[_VariantMetricsTracker],
    t_s: float,
) -> np.ndarray:
    """Cuadrícula 2x2 sincronizada 1920x1080 (barra superior 60px + 4 paneles 958x508)."""
    total_w, total_h = 1920, 1080
    hdr_h = 60
    cell_w, cell_h = 958, 508
    sep = 4
    sub_h = 32
    img_w, img_h = 896, 476  # relación exacta 1280x680

    canvas = np.zeros((total_h, total_w, 3), dtype=np.uint8)
    canvas[:] = (14, 16, 20)
    canvas[:hdr_h, :] = (20, 24, 30)

    ref_st = statuses[3]
    any_ret = any(s.retiring_lines > 0 for s in statuses)
    any_ant = statuses[1].anticipate_progress > 0.01 or statuses[3].anticipate_progress > 0.01
    div_exp_vs_orig = abs(_signed_deg_diff(statuses[3].track_heading_deg, statuses[0].track_heading_deg)) >= 2.0

    cv2.putText(
        canvas,
        f"ANDA V0.3.2 LAB | COMPARACION 4 ALTERNATIVAS SINCRONIZADAS | t = {t_s:5.2f} s | Estado: {ref_st.motion_state:<9s} | Pitch: {ref_st.ypr_deg[1]:+5.1f} deg | v_comp: {ref_st.v_comp_mps:.2f} m/s",
        (16, 24),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.58,
        (240, 246, 252),
        1,
        cv2.LINE_AA,
    )
    if any_ret and any_ant:
        sub_note = "EVENTO ACTIVO: Transicion progresiva (cross-dissolve sin giros) + anticipacion hibrida en curso"
        sub_col = (70, 225, 255)
    elif any_ret:
        sub_note = "TRANSICION PROGRESIVA ACTIVA: lineas previas mantienen anclaje (0.0mm) y se desvanecen suavemente"
        sub_col = (85, 235, 145)
    elif any_ant or div_exp_vs_orig:
        sub_note = f"ANTICIPACION HIBRIDA ACTIVA | dRumbo (Hibrido Exp - Estable Orig) = {_signed_deg_diff(statuses[3].track_heading_deg, statuses[0].track_heading_deg):+.1f} deg"
        sub_col = (70, 215, 255)
    else:
        sub_note = "SINCRONIA 1:1 | Misma grabacion P01_B04, timestamps, calibracion (H=2.15m) y parametros graficos (42/45/1.5/14)"
        sub_col = (175, 190, 208)
    cv2.putText(canvas, sub_note, (16, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.45, sub_col, 1, cv2.LINE_AA)

    panel_colors = [
        (70, 210, 105),
        (75, 195, 255),
        (95, 245, 145),
        (80, 235, 255),
    ]
    positions = [
        (0, hdr_h),
        (cell_w + sep, hdr_h),
        (0, hdr_h + cell_h + sep),
        (cell_w + sep, hdr_h + cell_h + sep),
    ]

    for idx in range(4):
        x0, y0 = positions[idx]
        st = statuses[idx]
        tr = trackers[idx]
        col = panel_colors[idx]
        highlight = st.retiring_lines > 0 or st.anticipate_progress > 0.01

        bg_hdr = (26, 36, 42) if highlight else (20, 24, 30)
        cv2.rectangle(canvas, (x0, y0), (x0 + cell_w, y0 + sub_h), bg_hdr, -1)
        ret_str = f" | Ret:{st.retiring_lines}" if st.progressive_transition else ""
        ant_str = f" | Ant:{int(round(st.anticipate_progress * 100)):2d}%" if st.heading_mode == "hybrid_preview" else ""
        hdr_txt = (
            f"{titles[idx]}  |  Pista:{st.track_heading_deg:+6.1f}d  |  "
            f"Vis:{st.glasses_visible_lines}/{st.world_lines}{ret_str}{ant_str}  |  "
            f"Mov/Mir:{tr.realign_move}/{tr.realign_gaze}"
        )
        cv2.putText(canvas, hdr_txt, (x0 + 10, y0 + 21), cv2.FONT_HERSHEY_SIMPLEX, 0.43, col, 1, cv2.LINE_AA)

        res = cv2.resize(frames[idx], (img_w, img_h), interpolation=cv2.INTER_AREA)
        px = x0 + (cell_w - img_w) // 2
        py = y0 + sub_h
        canvas[py : py + img_h, px : px + img_w] = res
        cv2.rectangle(canvas, (x0 + 1, y0 + 1), (x0 + cell_w - 2, y0 + cell_h - 2), col, 2 if highlight else 1)

    canvas[hdr_h : total_h, cell_w : cell_w + sep] = (55, 65, 78)
    canvas[hdr_h + cell_h : hdr_h + cell_h + sep, 0:total_w] = (55, 65, 78)
    return canvas


def run_4way_evaluation_and_videos(
    dataset_root: Path,
    out_dir: Path,
    generate_videos: bool = True,
) -> Dict[str, Any]:
    """Estudio C: evaluación 4-way sobre B01..B04 y vídeos MP4 sincronizados sobre B04."""
    variants = _build_4way_variants()
    all_summaries: List[Dict[str, Any]] = []
    b04_video_info: Dict[str, Any] = {}

    for sname in SESSIONS:
        db_path = dataset_root / sname / "session.sqlite3"
        if not db_path.is_file():
            continue
        start_ns, imu_list, pose_list, rgb_list = _load_session_streams(db_path)
        pose_gt = _build_pose_ground_truth(pose_list, start_ns)

        cores = [
            SpatialFloorCore(copy.deepcopy(cfg), auto_calibrate_on_lock=True, heading_mode=cfg.spatial_dev.heading_mode)
            for _, _, cfg in variants
        ]
        trackers = [_VariantMetricsTracker(vid, sname, pose_gt) for vid, _, _ in variants]

        need_vid = generate_videos and (sname == "P01_B04_Caminata_Natural")
        writers: List[Optional[cv2.VideoWriter]] = [None, None, None, None]
        w_compare: Optional[cv2.VideoWriter] = None
        snap_dir = out_dir / "snapshots"
        snap_targets = [
            (9.00, "snap_01_t09s_pause_turn1.png"),
            (16.05, "snap_02_t16s_pause_turn2.png"),
            (29.10, "snap_03_t29s_moving_turn_dissolve.png"),
            (54.25, "snap_04_t54s_pause_turn4_155deg.png"),
        ]
        snap_done = [False] * len(snap_targets)

        conn_rgb = sqlite3.connect(f"{db_path.as_uri()}?mode=ro", uri=True) if need_vid else None
        if conn_rgb is not None:
            conn_rgb.execute("PRAGMA query_only=ON")

        imu_idx = 0
        prev_acc: Optional[np.ndarray] = None
        prev_imu_ns: Optional[int] = None
        rgb_idx = 0
        n_rgb = len(rgb_list)
        next_video_t = 0.0
        video_dt = 1.0 / 25.0
        frames_written = 0

        try:
            for hns, res, st_raw, p7 in pose_list:
                t_s = (hns - start_ns) * 1e-9
                status = st_raw if res == 0 else 1
                imu_idx, prev_acc, prev_imu_ns, agg = _feed_imu_until(
                    imu_list, imu_idx, hns, prev_acc, prev_imu_ns
                )
                if agg is not None:
                    for core in cores:
                        core.ingest_imu_agg(*agg, t_s)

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
                                for core in cores:
                                    core.ingest_rgb_frame(bgr, r_ns)
                        rgb_idx += 1

                statuses: List[SpatialStatus] = []
                for idx, core in enumerate(cores):
                    core.ingest_gl_pose(p7, hns, 1, status, t_s)
                    sp = core.step(t_s)
                    statuses.append(sp)
                    trackers[idx].update(core, sp, t_s)

                if need_vid and t_s >= next_video_t:
                    frames = [
                        compose_preview_dashboard(cores[i], statuses[i], recording=False, selected_param="spacing")
                        for i in range(4)
                    ]
                    for i, (vid, _, _) in enumerate(variants):
                        if writers[i] is None:
                            vpath = out_dir / f"P01_B04_{vid}.mp4"
                            vpath.parent.mkdir(parents=True, exist_ok=True)
                            writers[i] = cv2.VideoWriter(
                                str(vpath),
                                cv2.VideoWriter_fourcc(*"mp4v"),
                                25.0,
                                (frames[i].shape[1], frames[i].shape[0]),
                            )
                        writers[i].write(frames[i])

                    frame_4way = _compose_4way_frame(
                        frames,
                        statuses,
                        [t for _, t, _ in variants],
                        trackers,
                        t_s,
                    )
                    if w_compare is None:
                        cpath = out_dir / "P01_B04_compare_4way_sync.mp4"
                        w_compare = cv2.VideoWriter(
                            str(cpath),
                            cv2.VideoWriter_fourcc(*"mp4v"),
                            25.0,
                            (frame_4way.shape[1], frame_4way.shape[0]),
                        )
                    w_compare.write(frame_4way)

                    for s_i, (s_t, s_fname) in enumerate(snap_targets):
                        if not snap_done[s_i] and t_s >= s_t:
                            snap_dir.mkdir(parents=True, exist_ok=True)
                            cv2.imwrite(str(snap_dir / s_fname), frame_4way)
                            snap_done[s_i] = True

                    frames_written += 1
                    next_video_t += video_dt
        finally:
            for w in writers:
                if w is not None:
                    w.release()
            if w_compare is not None:
                w_compare.release()
            if conn_rgb is not None:
                conn_rgb.close()

        if need_vid:
            b04_video_info = {
                "session": sname,
                "fps": 25.0,
                "frames_written": frames_written,
                "duration_s": round(frames_written / 25.0, 2),
                "individual_videos": [f"P01_B04_{vid}.mp4" for vid, _, _ in variants],
                "comparison_4way_video": "P01_B04_compare_4way_sync.mp4",
                "snapshots": [f"snapshots/{fn}" for _, fn in snap_targets],
            }

        for idx in range(4):
            all_summaries.append(trackers[idx].summary(cores[idx]))

    out_obj = {
        "measured_real": {
            "sessions_4way": all_summaries,
            "b04_videos": b04_video_info,
        },
        "analytical_estimates": {
            "notes": [
                "Las metricas de drift, wipes abruptos, saltos visuales, solapamiento y anticipaciones son mediciones reales sobre P01_B01..B04.",
                "La clasificacion true/false_anticipation usa un criterio post-hoc determinista (desplazamiento futuro >= 0.45 m dentro de 4.0 s y error <= 35 deg).",
                "El confort visual en gafas OLED reales es una estimacion cualitativa hasta probarse fisicamente sobre el hardware.",
            ]
        },
    }
    out_path = out_dir / "lab_metrics_summary.json"
    out_path.write_text(json.dumps(out_obj, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    return out_obj


def main() -> int:
    parser = argparse.ArgumentParser(description="Laboratorio causal ANDA V0.3.2 Progressive Heading")
    parser.add_argument("--dataset-root", type=Path, default=DEFAULT_DATASET_ROOT)
    parser.add_argument("--out-dir", type=Path, default=DEFAULT_LAB_RESULTS)
    parser.add_argument("--no-video", action="store_true")
    parser.add_argument("--only", choices=("all", "rate", "sweep", "4way"), default="all")
    args = parser.parse_args()

    args.out_dir.mkdir(parents=True, exist_ok=True)

    if args.only in ("all", "rate"):
        print("[1/3] Ejecutando Estudio A: Frecuencia efectiva del filtro causal (60 Hz vs ~30.3 Hz)...")
        run_motion_filter_rate_study(args.dataset_root, args.out_dir)

    if args.only in ("all", "sweep"):
        print("[2/3] Ejecutando Estudio B: Barrido de parametros del modo hibrido...")
        run_hybrid_sweep(args.dataset_root, args.out_dir)

    if args.only in ("all", "4way"):
        print("[3/3] Ejecutando Estudio C: Evaluacion 4-Way y generacion de MP4 sincronizados...")
        summary = run_4way_evaluation_and_videos(
            args.dataset_root, args.out_dir, generate_videos=(not args.no_video)
        )
        print("\n=== Resumen 4-Way (P01_B01..B04) ===")
        print(
            f"{'Sesion':<25} | {'Variante':<26} | {'Walk%':>6} | {'Drift(mm)':>9} | {'Wipes':>5} | {'Jumps':>5} | {'JmpMax':>6} | {'Life(s)':>7} | {'Surv':>5} | {'Mov/Mir(T/F)':>12}"
        )
        print("-" * 134)
        for r in summary["measured_real"]["sessions_4way"]:
            print(
                f"{r['session']:<25} | {r['variant']:<26} | "
                f"{r['walking_pct']:6.2f} | {r['max_world_drift_mm']:9.5f} | "
                f"{r['abrupt_wipe_events']:5d} | {r['visual_jump_events']:5d} | "
                f"{r['visual_jump_max']:6.2f} | {r['line_lifetime_mean_s']:7.2f} | "
                f"{r['surviving_lines_after_realign_mean']:5.2f} | "
                f"{r['realign_move']:>2}/{r['realign_gaze']}({r['true_anticipations']}/{r['false_anticipations']})"
            )

    print(f"\nResultados guardados en: {args.out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

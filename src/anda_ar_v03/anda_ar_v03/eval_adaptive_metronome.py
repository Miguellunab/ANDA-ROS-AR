"""Offline empirical replay benchmark for 60Hz GaitCadenceTracker & AdaptiveMetronomeController."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import statistics
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

from anda_ar_v03.adaptive_metronome import (
    CUE_MODE_ADAPTIVE,
    CUE_MODE_AUTO_FIXED,
    AdaptiveCueConfig,
    AdaptiveMetronomeController,
)
from anda_ar_v03.calibration import load_calibration_config
from anda_ar_v03.gait_cadence import GaitCadenceTracker
from anda_ar_v03.lab_progressive_heading import _feed_imu_until
from anda_ar_v03.spatial_core import SpatialFloorCore, SpatialStatus
from anda_ar_v03.verify_v032_preview import _load_session_streams


REPO_ROOT = Path(__file__).resolve().parents[3]
V034_PROFILE = REPO_ROOT / "config" / "v034" / "viture_v034_profile.yaml"
DEFAULT_OUT_JSON = Path("/Volumes/HumanDev/ANDA/Cache/v034-runtime/logs/v034_adaptive_eval.json")
STATIC_CONTROL_NAMES = ("B01_Cabeza_Estatica", "live_hw_session_01", "P01_B01_Cabeza_Estatica")


def _replay_jsonl_session(
    poses_path: Path,
    cue_mode: str,
    nudge_pct: float = 5.0,
    max_gain_pct: float = 10.0,
) -> Dict[str, Any]:
    calib = load_calibration_config(V034_PROFILE)
    core = SpatialFloorCore(calib, auto_calibrate_on_lock=True)
    tracker = GaitCadenceTracker(fs_hz=60.0)
    ctrl = AdaptiveMetronomeController(
        config=AdaptiveCueConfig(
            cue_mode=cue_mode,
            nudge_pct=nudge_pct,
            max_gain_pct=max_gain_pct,
            min_bpm=calib.audio_cueing.min_bpm,
            max_bpm=calib.audio_cueing.max_bpm,
            max_step_bpm=calib.audio_cueing.max_step_bpm,
            adjust_interval_s=calib.audio_cueing.adjust_interval_s,
        ),
        initial_bpm=calib.audio_cueing.bpm,
    )

    last_gen = 0
    last_st: Optional[SpatialStatus] = None
    next_tick_s = -1.0
    t0_ns: Optional[int] = None

    cads_new: List[float] = []
    cads_old: List[float] = []
    confs: List[float] = []
    slens: List[float] = []
    bpms_locked: List[float] = []
    updates = 0
    nudge_jumps: List[float] = []
    cap_violations = 0
    peak_cap: Optional[float] = None
    total_poses = 0
    ok_poses = 0
    walk_ticks = 0

    with poses_path.open("r", encoding="utf-8") as fp:
        for line in fp:
            if not line.strip():
                continue
            pkt = json.loads(line)
            pose = pkt.get("pose")
            if not pose or len(pose) != 7:
                continue
            total_poses += 1
            mono_ns = int(pkt.get("mono_ns", 0))
            if t0_ns is None:
                t0_ns = mono_ns
            t_s = (mono_ns - t0_ns) * 1e-9
            gen = int(pkt.get("gen", 1))
            status = int(pkt.get("status", 1))
            if status == 0:
                ok_poses += 1

            ia = pkt.get("imu_agg")
            if ia and len(ia) == 6:
                core.ingest_imu_agg(ia[:3], float(ia[3]), float(ia[4]), int(ia[5]), t_s)
            elif pkt.get("imu") and len(pkt["imu"]) == 6:
                core.ingest_imu_sample(pkt["imu"], t_s)

            sample = core.ingest_gl_pose(pose, mono_ns, gen, status, t_s)
            if status == 0 and last_gen != 0 and gen != last_gen:
                tracker.reset(clear_total_steps=False)
            if status == 0:
                last_gen = gen

            is_walk = bool(last_st is not None and last_st.motion_state == "WALKING")
            v_comp = float(last_st.v_comp_mps) if last_st is not None else 0.0
            tracker.push_pose(t_s, mono_ns, float(sample.pos_ros[2]), is_walk, status == 0, v_comp)

            if next_tick_s < 0.0 or (t_s - next_tick_s) >= 0.032:
                next_tick_s = t_s
                last_st = core.step(t_s)
                if last_st.motion_state == "WALKING":
                    walk_ticks += 1
                if last_st.estimated_cadence_spm is not None and last_st.motion_state == "WALKING":
                    cads_old.append(float(last_st.estimated_cadence_spm))

                gsnap = tracker.snapshot()
                if gsnap.cadence_spm is not None and last_st.motion_state == "WALKING":
                    cads_new.append(float(gsnap.cadence_spm))
                    confs.append(float(gsnap.confidence))
                    if gsnap.step_length_m is not None:
                        slens.append(float(gsnap.step_length_m))

                prev_bpm = ctrl.current_bpm
                dec = ctrl.update(t_s, gsnap, audio_enabled=True)
                if dec.recommended_bpm is not None:
                    updates += 1
                    if not dec.is_initial_lock:
                        nudge_jumps.append(abs(dec.recommended_bpm - prev_bpm))
                if dec.baseline_cadence_spm is not None and dec.cap_bpm is not None:
                    peak_cap = dec.cap_bpm if peak_cap is None else max(peak_cap, dec.cap_bpm)
                    bpms_locked.append(dec.current_bpm)
                    if dec.current_bpm > peak_cap + 0.05:
                        cap_violations += 1
                    elif dec.recommended_bpm is not None and dec.recommended_bpm > dec.cap_bpm + 0.05 and dec.recommended_bpm > prev_bpm:
                        cap_violations += 1

    gsnap_end = tracker.snapshot()
    return _format_result(
        session=f"{poses_path.parent.parent.name}/{poses_path.parent.name}",
        source="jsonl",
        cue_mode=cue_mode,
        total_poses=total_poses,
        ok_poses=ok_poses,
        walk_s=round(walk_ticks * 0.033, 1),
        step_count=gsnap_end.step_count,
        cads_new=cads_new,
        cads_old=cads_old,
        confs=confs,
        slens=slens,
        baseline_spm=ctrl.baseline_spm,
        cap_bpm=ctrl.cap_bpm,
        bpms_locked=bpms_locked,
        updates=updates,
        nudge_jumps=nudge_jumps,
        cap_violations=cap_violations,
    )


def _replay_sqlite_session(
    db_path: Path,
    cue_mode: str,
    nudge_pct: float = 5.0,
    max_gain_pct: float = 10.0,
) -> Dict[str, Any]:
    start_ns, imu_list, pose_list, _ = _load_session_streams(db_path)
    calib = load_calibration_config(V034_PROFILE)
    core = SpatialFloorCore(calib, auto_calibrate_on_lock=True)
    tracker = GaitCadenceTracker(fs_hz=60.0)
    ctrl = AdaptiveMetronomeController(
        config=AdaptiveCueConfig(
            cue_mode=cue_mode,
            nudge_pct=nudge_pct,
            max_gain_pct=max_gain_pct,
            min_bpm=calib.audio_cueing.min_bpm,
            max_bpm=calib.audio_cueing.max_bpm,
            max_step_bpm=calib.audio_cueing.max_step_bpm,
            adjust_interval_s=calib.audio_cueing.adjust_interval_s,
        ),
        initial_bpm=calib.audio_cueing.bpm,
    )

    imu_idx = 0
    prev_acc: Optional[np.ndarray] = None
    prev_imu_ns: Optional[int] = None
    last_st: Optional[SpatialStatus] = None
    next_tick_s = -1.0

    cads_new: List[float] = []
    cads_old: List[float] = []
    confs: List[float] = []
    slens: List[float] = []
    bpms_locked: List[float] = []
    updates = 0
    nudge_jumps: List[float] = []
    cap_violations = 0
    peak_cap: Optional[float] = None
    ok_poses = 0
    walk_ticks = 0

    for hns, res, st_raw, p7 in pose_list:
        t_s = (hns - start_ns) * 1e-9
        status = st_raw if res == 0 else 1
        if status == 0:
            ok_poses += 1
        imu_idx, prev_acc, prev_imu_ns, agg = _feed_imu_until(
            imu_list, imu_idx, hns, prev_acc, prev_imu_ns
        )
        if agg is not None:
            core.ingest_imu_agg(*agg, t_s)
        sample = core.ingest_gl_pose(p7, hns, 1, status, t_s)
        is_walk = bool(last_st is not None and last_st.motion_state == "WALKING")
        v_comp = float(last_st.v_comp_mps) if last_st is not None else 0.0
        tracker.push_pose(t_s, hns, float(sample.pos_ros[2]), is_walk, status == 0, v_comp)

        if next_tick_s < 0.0 or (t_s - next_tick_s) >= 0.032:
            next_tick_s = t_s
            last_st = core.step(t_s)
            if last_st.motion_state == "WALKING":
                walk_ticks += 1
            if last_st.estimated_cadence_spm is not None and last_st.motion_state == "WALKING":
                cads_old.append(float(last_st.estimated_cadence_spm))
            gsnap = tracker.snapshot()
            if gsnap.cadence_spm is not None and last_st.motion_state == "WALKING":
                cads_new.append(float(gsnap.cadence_spm))
                confs.append(float(gsnap.confidence))
                if gsnap.step_length_m is not None:
                    slens.append(float(gsnap.step_length_m))
            prev_bpm = ctrl.current_bpm
            dec = ctrl.update(t_s, gsnap, audio_enabled=True)
            if dec.recommended_bpm is not None:
                updates += 1
                if not dec.is_initial_lock:
                    nudge_jumps.append(abs(dec.recommended_bpm - prev_bpm))
            if dec.baseline_cadence_spm is not None and dec.cap_bpm is not None:
                peak_cap = dec.cap_bpm if peak_cap is None else max(peak_cap, dec.cap_bpm)
                bpms_locked.append(dec.current_bpm)
                if dec.current_bpm > peak_cap + 0.05:
                    cap_violations += 1
                elif dec.recommended_bpm is not None and dec.recommended_bpm > dec.cap_bpm + 0.05 and dec.recommended_bpm > prev_bpm:
                    cap_violations += 1

    gsnap_end = tracker.snapshot()
    return _format_result(
        session=f"{db_path.parent.parent.name}/{db_path.parent.name}",
        source="sqlite",
        cue_mode=cue_mode,
        total_poses=len(pose_list),
        ok_poses=ok_poses,
        walk_s=round(walk_ticks * 0.033, 1),
        step_count=gsnap_end.step_count,
        cads_new=cads_new,
        cads_old=cads_old,
        confs=confs,
        slens=slens,
        baseline_spm=ctrl.baseline_spm,
        cap_bpm=ctrl.cap_bpm,
        bpms_locked=bpms_locked,
        updates=updates,
        nudge_jumps=nudge_jumps,
        cap_violations=cap_violations,
    )


def _format_result(
    *,
    session: str,
    source: str,
    cue_mode: str,
    total_poses: int,
    ok_poses: int,
    walk_s: float,
    step_count: int,
    cads_new: List[float],
    cads_old: List[float],
    confs: List[float],
    slens: List[float],
    baseline_spm: Optional[float],
    cap_bpm: Optional[float],
    bpms_locked: List[float],
    updates: int,
    nudge_jumps: List[float],
    cap_violations: int,
) -> Dict[str, Any]:
    return {
        "session": session,
        "source": source,
        "cue_mode": cue_mode,
        "total_poses": total_poses,
        "ok_poses": ok_poses,
        "walk_s": walk_s,
        "step_count": step_count,
        "median_cadence_spm": round(float(statistics.median(cads_new)), 1) if cads_new else None,
        "p10_cadence_spm": round(float(np.percentile(cads_new, 10)), 1) if cads_new else None,
        "p90_cadence_spm": round(float(np.percentile(cads_new, 90)), 1) if cads_new else None,
        "old_motion_filter_median_spm": round(float(statistics.median(cads_old)), 1) if cads_old else None,
        "mean_confidence": round(float(statistics.mean(confs)), 2) if confs else 0.0,
        "median_step_length_m": round(float(statistics.median(slens)), 2) if slens else None,
        "baseline_spm": baseline_spm,
        "cap_bpm": cap_bpm,
        "bpm_min": round(min(bpms_locked), 1) if bpms_locked else None,
        "bpm_max": round(max(bpms_locked), 1) if bpms_locked else None,
        "bpm_updates": updates,
        "max_nudge_jump_bpm": round(max(nudge_jumps), 2) if nudge_jumps else 0.0,
        "cap_violations": cap_violations,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Evaluate 60Hz GaitCadenceTracker + AdaptiveMetronome on real sessions")
    parser.add_argument("--anda-root", type=Path, default=Path("/Volumes/HumanDev/ANDA"))
    parser.add_argument("--out-json", type=Path, default=DEFAULT_OUT_JSON)
    args = parser.parse_args()

    jsonl_paths: List[Path] = []
    for folder in ("ANDA-V030-Recordings", "ANDA-V033-Recordings", "ANDA-V034-Recordings"):
        d = args.anda_root / folder
        if d.is_dir():
            jsonl_paths.extend(sorted(d.glob("*/poses.jsonl")))

    sqlite_paths: List[Path] = []
    ds_dir = args.anda_root / "ANDA-Dataset"
    if ds_dir.is_dir():
        sqlite_paths.extend(sorted(ds_dir.glob("*/session.sqlite3")))

    results: List[Dict[str, Any]] = []
    for mode in (CUE_MODE_AUTO_FIXED, CUE_MODE_ADAPTIVE):
        for jp in jsonl_paths:
            results.append(_replay_jsonl_session(jp, cue_mode=mode))
        for sp in sqlite_paths:
            results.append(_replay_sqlite_session(sp, cue_mode=mode))

    # Print readable table for adaptive mode (and summary for auto_fixed)
    for mode in (CUE_MODE_AUTO_FIXED, CUE_MODE_ADAPTIVE):
        print(f"\n=== Replay Summary ({mode}) ===")
        for r in [row for row in results if row["cue_mode"] == mode]:
            cad = f"{r['median_cadence_spm']:5.1f}" if r["median_cadence_spm"] is not None else " None"
            old_c = f"{r['old_motion_filter_median_spm']:5.1f}" if r["old_motion_filter_median_spm"] is not None else " None"
            base_s = f"{r['baseline_spm']:5.1f}" if r["baseline_spm"] is not None else " None"
            cap_s = f"{r['cap_bpm']:5.1f}" if r["cap_bpm"] is not None else " None"
            rng_s = f"[{r['bpm_min']:.1f}..{r['bpm_max']:.1f}]" if r["bpm_min"] is not None else "[--]"
            print(
                f"  {r['session']:44s} | st={r['step_count']:3d} | cad={cad} (old={old_c}) "
                f"conf={r['mean_confidence']:.2f} | base={base_s} cap={cap_s} bpm={rng_s:13s} "
                f"upd={r['bpm_updates']:2d} maxJ={r['max_nudge_jump_bpm']:.1f} viol={r['cap_violations']}"
            )

    # Assert strict safety invariants
    for r in results:
        assert r["cap_violations"] == 0, f"Cap violation in {r}"
        assert r["max_nudge_jump_bpm"] <= 0.8 + 1e-6, f"Excessive nudge jump in {r}"
        sname = r["session"].split("/")[-1]
        if sname in STATIC_CONTROL_NAMES:
            assert r["baseline_spm"] is None, f"False baseline lock on static session {r}"

    args.out_json.parent.mkdir(parents=True, exist_ok=True)
    args.out_json.write_text(json.dumps({"results": results}, indent=2) + "\n", encoding="utf-8")
    print(f"\nEvaluacion completada OK ({len(results)} replays) -> {args.out_json}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

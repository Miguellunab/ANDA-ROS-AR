"""Unit, real-recording regression, and live CoreAudio integration tests for adaptive metronome."""

from __future__ import annotations

import math
from pathlib import Path
import time

import numpy as np

from anda_ar_v03.adaptive_metronome import (
    CUE_MODE_ADAPTIVE,
    CUE_MODE_AUTO_FIXED,
    CUE_MODE_FIXED,
    AdaptiveCueConfig,
    AdaptiveMetronomeController,
)
from anda_ar_v03.audio_metronome import MetronomeController, find_audio_metronome_bin
from anda_ar_v03.calibration import AudioCueingConfig, load_calibration_config, save_calibration_config
from anda_ar_v03.eval_adaptive_metronome import _replay_jsonl_session
from anda_ar_v03.gait_cadence import GaitCadenceSnapshot, GaitCadenceTracker


REPO_ROOT = Path(__file__).resolve().parents[3]
V034_PROFILE = REPO_ROOT / "config" / "v034" / "viture_v034_profile.yaml"


def _feed_synthetic_walk(
    tracker: GaitCadenceTracker,
    cadence_spm: float,
    duration_s: float = 10.0,
    fs_hz: float = 60.0,
    t_start: float = 0.0,
    z_amp_m: float = 0.025,
    add_2nd_harmonic: bool = True,
    step_len_m: float = 0.45,
) -> int:
    dt = 1.0 / fs_hz
    f_step = cadence_spm / 60.0
    v_comp = f_step * step_len_m
    steps = 0
    n = int(round(duration_s * fs_hz))
    for i in range(n):
        t = t_start + i * dt
        mono_ns = int(1_000_000_000 + t * 1e9)
        # Vertical head oscillation: fundamental at step frequency + realistic 2nd harmonic
        z = 1.60 + z_amp_m * math.sin(2.0 * math.pi * f_step * t)
        if add_2nd_harmonic:
            z += 0.35 * z_amp_m * math.sin(4.0 * math.pi * f_step * t + 0.4)
        ev = tracker.push_pose(t, mono_ns, z, is_walking=True, status_ok=True, v_comp_mps=v_comp)
        if ev is not None:
            steps += 1
    return steps


def test_gait_cadence_tracker_accuracy_and_no_harmonic_doubling():
    for target_spm in (70.0, 90.0, 110.0, 130.0):
        tr = GaitCadenceTracker(fs_hz=60.0)
        steps = _feed_synthetic_walk(tr, cadence_spm=target_spm, duration_s=10.0, add_2nd_harmonic=True)
        snap = tr.snapshot()
        expected_steps = (target_spm / 60.0) * 10.0
        assert abs(steps - expected_steps) <= 2.5, f"target={target_spm} steps={steps} exp={expected_steps}"
        assert snap.cadence_spm is not None
        assert abs(snap.cadence_spm - target_spm) <= 3.5, f"target={target_spm} got={snap.cadence_spm}"
        assert snap.is_stable_walk is True
        assert snap.confidence >= 0.60
        assert snap.step_length_m is not None and 0.38 <= snap.step_length_m <= 0.52


def test_gait_cadence_tracker_rejects_static_crouch_and_resets_on_pause():
    tr = GaitCadenceTracker(fs_hz=60.0)
    # Static standing with a sudden 15cm crouch transient (not walking)
    for i in range(180):
        t = i / 60.0
        z = 1.60 - (0.15 if 60 <= i <= 90 else 0.0)
        ev = tr.push_pose(t, int(1e9 + t * 1e9), z, is_walking=False, status_ok=True, v_comp_mps=0.0)
        assert ev is None
    snap = tr.snapshot()
    assert snap.step_count == 0
    assert snap.cadence_spm is None
    assert snap.is_stable_walk is False

    # Walk for 8s, then pause for 2s -> cadence clears cleanly on pause
    _feed_synthetic_walk(tr, cadence_spm=84.0, duration_s=8.0, t_start=3.1)
    assert tr.snapshot().cadence_spm is not None
    for j in range(120):
        t = 11.1 + j / 60.0
        tr.push_pose(t, int(1e9 + t * 1e9), 1.60, is_walking=False, status_ok=True, v_comp_mps=0.0)
    snap_paused = tr.snapshot()
    assert snap_paused.cadence_spm is None
    assert snap_paused.is_stable_walk is False


def test_adaptive_controller_modes_and_hard_10_percent_cap():
    # Misconfigured max_gain_pct=25 must still be hard-clamped to 10.0%
    cfg = AdaptiveCueConfig(
        cue_mode=CUE_MODE_ADAPTIVE,
        nudge_pct=8.0,
        max_gain_pct=25.0,
        max_step_bpm=0.8,
        adjust_interval_s=2.5,
        deadband_bpm=0.8,
        baseline_lock_ticks=10,
    )
    assert cfg.max_gain_pct == 10.0
    assert cfg.nudge_pct == 8.0

    # 1. Fixed mode never changes BPM
    ctrl_fixed = AdaptiveMetronomeController(
        AdaptiveCueConfig(cue_mode=CUE_MODE_FIXED, baseline_lock_ticks=5),
        initial_bpm=80.0,
    )
    snap_80 = GaitCadenceSnapshot(10, 80.0, 0.85, True, 0.45, 3.0, 1_000_000, None, 3.0)
    for k in range(20):
        dec = ctrl_fixed.update(1.0 + k * 0.5, snap_80, audio_enabled=True)
        assert dec.recommended_bpm is None
        assert dec.state == "MANUAL"
        assert dec.current_bpm == 80.0

    # 2. Auto-fixed mode locks once at baseline*(1+nudge) <= baseline*1.10 and holds forever
    ctrl_af = AdaptiveMetronomeController(
        AdaptiveCueConfig(cue_mode=CUE_MODE_AUTO_FIXED, nudge_pct=5.0, max_gain_pct=10.0, baseline_lock_ticks=10),
        initial_bpm=100.0,
    )
    locked_bpm = None
    for k in range(15):
        dec = ctrl_af.update(k * 0.1, snap_80, audio_enabled=True)
        if dec.recommended_bpm is not None:
            locked_bpm = dec.recommended_bpm
            assert dec.is_initial_lock is True
    assert locked_bpm == 84.0
    # Even if patient speeds up to 110 spm, auto_fixed remains locked at 84.0
    snap_110 = GaitCadenceSnapshot(40, 110.0, 0.90, True, 0.55, 2.0, 2_000_000, None, 3.5)
    for k in range(10):
        dec = ctrl_af.update(5.0 + k * 1.0, snap_110, audio_enabled=True)
        assert dec.recommended_bpm is None
        assert dec.current_bpm == 84.0

    # 3. Adaptive mode nudges gently <= 0.8 BPM every >= 2.5s and NEVER exceeds baseline*1.10 (88.0)
    ctrl_ad = AdaptiveMetronomeController(
        AdaptiveCueConfig(
            cue_mode=CUE_MODE_ADAPTIVE,
            nudge_pct=5.0,
            max_gain_pct=10.0,
            max_step_bpm=0.8,
            adjust_interval_s=2.5,
            deadband_bpm=0.8,
            baseline_lock_ticks=10,
        ),
        initial_bpm=100.0,
    )
    for k in range(10):
        ctrl_ad.update(k * 0.1, snap_80, audio_enabled=True)
    assert ctrl_ad.baseline_spm == 80.0
    assert ctrl_ad.cap_bpm == 88.0
    assert ctrl_ad.current_bpm == 84.0

    # Pause -> HOLD, no change
    snap_pause = GaitCadenceSnapshot(10, None, 0.0, False, None, None, 1_000_000, None, 0.0)
    dec_hold = ctrl_ad.update(2.0, snap_pause, audio_enabled=True)
    assert dec_hold.state == "HOLD"
    assert dec_hold.recommended_bpm is None

    # Speed up sharply to 110 spm -> ramps smoothly by <= 0.8 BPM steps, capped at 88.0
    prev = ctrl_ad.current_bpm
    for sec in range(3, 35):
        dec = ctrl_ad.update(float(sec), snap_110, audio_enabled=True)
        assert dec.current_bpm <= 88.0
        assert abs(dec.current_bpm - prev) <= 0.8001
        prev = dec.current_bpm
    assert ctrl_ad.current_bpm == 88.0

    # Manual BPM override switches immediately to fixed; recalibrate resets baseline
    ctrl_ad.notify_manual_bpm(100.0)
    assert ctrl_ad.mode == CUE_MODE_FIXED
    assert ctrl_ad.state == "MANUAL"
    ctrl_ad.set_mode(CUE_MODE_ADAPTIVE)
    ctrl_ad.recalibrate_baseline(current_bpm=100.0)
    assert ctrl_ad.baseline_spm is None
    assert ctrl_ad.state == "CALIBRATING"


def test_calibration_roundtrip_preserves_adaptive_cue_config(tmp_path: Path):
    calib = load_calibration_config(V034_PROFILE)
    assert calib.audio_cueing.cue_mode == CUE_MODE_ADAPTIVE
    assert abs(calib.audio_cueing.nudge_pct - 5.0) < 1e-4
    assert abs(calib.audio_cueing.max_gain_pct - 10.0) < 1e-4

    out = tmp_path / "calib_ad.yaml"
    calib.audio_cueing.cue_mode = CUE_MODE_AUTO_FIXED
    calib.audio_cueing.nudge_pct = 4.0
    save_calibration_config(calib, path=out)
    reloaded = load_calibration_config(out)
    assert reloaded.audio_cueing.cue_mode == CUE_MODE_AUTO_FIXED
    assert abs(reloaded.audio_cueing.nudge_pct - 4.0) < 1e-4
    assert abs(reloaded.audio_cueing.max_gain_pct - 10.0) < 1e-4


def test_real_recording_regression_if_available():
    walk_poses = Path("/Volumes/HumanDev/ANDA/ANDA-V034-Recordings/session_20261210_081917/poses.jsonl")
    static_poses = Path("/Volumes/HumanDev/ANDA/ANDA-V030-Recordings/B01_Cabeza_Estatica/poses.jsonl")
    if walk_poses.is_file():
        res = _replay_jsonl_session(walk_poses, cue_mode=CUE_MODE_ADAPTIVE)
        assert res["cap_violations"] == 0
        assert res["step_count"] >= 35
        assert res["median_cadence_spm"] is not None
        # Real session walked to an 80 BPM metronome (~72-86 spm, never 120+ harmonic doubling)
        assert 68.0 <= res["median_cadence_spm"] <= 92.0
        assert res["baseline_spm"] is not None
        assert res["bpm_max"] <= res["cap_bpm"] + 0.05
    if static_poses.is_file():
        res_st = _replay_jsonl_session(static_poses, cue_mode=CUE_MODE_ADAPTIVE)
        assert res_st["baseline_spm"] is None
        assert res_st["cap_violations"] == 0

    elderly_poses = Path("/Volumes/HumanDev/ANDA/ANDA-V034-Recordings/session_20261210_090137/poses.jsonl")
    if elderly_poses.is_file():
        res_el = _replay_jsonl_session(elderly_poses, cue_mode=CUE_MODE_ADAPTIVE)
        assert res_el["cap_violations"] == 0
        assert res_el["step_count"] >= 22
        assert res_el["median_cadence_spm"] is not None
        assert 45.0 <= res_el["median_cadence_spm"] <= 68.0
        assert res_el["baseline_spm"] is not None


def test_duplicate_timestamp_burst_does_not_reset_and_slow_elderly_gait():
    # 1. Duplicate timestamp burst (same dt == 0.0) must NOT wipe tracker state
    tr = GaitCadenceTracker(fs_hz=60.0)
    dt = 1.0 / 60.0
    f_step = 48.0 / 60.0
    for i in range(600):
        t = i * dt
        mono_ns = int(1_000_000_000 + t * 1e9)
        # Low vertical amplitude (0.6 cm half-amp = 1.2 cm peak-to-peak), slow 48 spm
        z = 1.60 + 0.006 * math.sin(2.0 * math.pi * f_step * t)
        # Simulate brief velocity dip every ~3s (slow elderly gait)
        is_walk = not (170 <= i <= 185 or 360 <= i <= 375)
        tr.push_pose(t, mono_ns, z, is_walking=is_walk, status_ok=True, v_comp_mps=0.22)
        if i % 5 == 0:
            # Duplicate packet with identical timestamp
            tr.push_pose(t, mono_ns, z, is_walking=is_walk, status_ok=True, v_comp_mps=0.22)
    snap = tr.snapshot()
    assert snap.step_count >= 6
    assert snap.cadence_spm is not None
    assert 44.0 <= snap.cadence_spm <= 52.0
    assert snap.is_stable_walk is True


def test_downward_slowdown_adaptation_reanchors_baseline_below_80():
    ctrl = AdaptiveMetronomeController(
        AdaptiveCueConfig(
            cue_mode=CUE_MODE_ADAPTIVE,
            nudge_pct=5.0,
            max_gain_pct=10.0,
            min_bpm=40.0,
            max_step_bpm=0.8,
            adjust_interval_s=2.5,
            deadband_bpm=0.8,
            baseline_lock_ticks=10,
        ),
        initial_bpm=80.0,
    )
    snap_80 = GaitCadenceSnapshot(15, 80.0, 0.85, True, 0.45, 3.0, 1_000_000, None, 2.5)
    for k in range(10):
        ctrl.update(k * 0.1, snap_80, audio_enabled=True)
    assert ctrl.baseline_spm == 80.0
    assert ctrl.current_bpm == 84.0

    # Patient slows down significantly to 55 spm -> metronome must follow downward (below 80*0.90=72)
    snap_55 = GaitCadenceSnapshot(40, 55.0, 0.80, True, 0.30, 3.0, 2_000_000, None, 1.5)
    for sec in range(2, 120, 3):
        dec = ctrl.update(float(sec), snap_55, audio_enabled=True)
        if dec.recommended_bpm is not None:
            assert dec.recommended_bpm <= 84.0
    assert ctrl.baseline_spm == 55.0
    assert ctrl.cap_bpm == 60.5
    assert ctrl.current_bpm <= 60.5


def test_live_coreaudio_adaptive_nudge_integration():
    bin_path = find_audio_metronome_bin()
    assert bin_path is not None
    beats: list[dict] = []
    ctrl_audio = MetronomeController(
        config=AudioCueingConfig(enabled_on_start=True, bpm=80.0, volume=0.0, device_policy="null"),
        bin_path=bin_path,
        on_beat=beats.append,
    )
    assert ctrl_audio.start(timeout_s=4.0) is True
    try:
        ctrl_ad = AdaptiveMetronomeController(
            AdaptiveCueConfig(
                cue_mode=CUE_MODE_ADAPTIVE,
                nudge_pct=5.0,
                max_gain_pct=10.0,
                max_step_bpm=0.8,
                adjust_interval_s=0.5,
                deadband_bpm=0.5,
                baseline_lock_ticks=5,
            ),
            initial_bpm=80.0,
        )
        snap_fast = GaitCadenceSnapshot(20, 86.0, 0.85, True, 0.45, 2.0, 1_000_000, None, 3.0)
        t0 = time.monotonic()
        for k in range(10):
            dec = ctrl_ad.update(k * 0.6, snap_fast, audio_enabled=True)
            if dec.recommended_bpm is not None:
                ctrl_audio.set_bpm(dec.recommended_bpm)
            time.sleep(0.18)
        st = ctrl_audio.get_status(
            visual_enabled=True,
            estimated_cadence_spm=86.0,
            extra_fields={
                "cue_mode": ctrl_ad.mode,
                "adaptive_state": ctrl_ad.state,
                "baseline_cadence_spm": ctrl_ad.baseline_spm,
                "cap_bpm": ctrl_ad.cap_bpm,
                "step_count": 20,
                "cadence_confidence": 0.85,
            },
        )
        assert st.backend_ready is True
        assert st.cue_mode == CUE_MODE_ADAPTIVE
        assert st.cap_bpm is not None and st.bpm <= st.cap_bpm + 0.05
        assert len(beats) >= 2
        assert (time.monotonic() - t0) < 5.0
    finally:
        ctrl_audio.close()

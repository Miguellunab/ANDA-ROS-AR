"""Pruebas unitarias e integración A/V para ANDA V0.3.4 Preview (asistencia auditiva + visual)."""

from __future__ import annotations

import json
import math
from pathlib import Path
import subprocess
import threading
import time

import cv2
import numpy as np

from anda_ar_v03.audio_metronome import (
    MODALITY_AUDIO_ONLY,
    MODALITY_COMBINED,
    MODALITY_NONE,
    MODALITY_VISUAL_ONLY,
    MetronomeController,
    classify_bpm_level,
    compute_assistance_modality,
    find_audio_metronome_bin,
    list_coreaudio_devices,
    select_preferred_audio_device,
)
from anda_ar_v03.calibration import AudioCueingConfig, load_calibration_config, save_calibration_config
from anda_ar_v03.dev_dashboard import compose_v034_dashboard, get_v034_button_rects
from anda_ar_v03.dev_viewer_node import V034_KEYBINDINGS
from anda_ar_v03.live_video import AsyncVideoRecorder, RenderSnapshot, find_ffmpeg, find_ffprobe, mux_audio_into_mp4
from anda_ar_v03.motion_filter import R_IMU_TO_GLASSES_BODY, RealtimeMotionFilter
from anda_ar_v03.pose_buffer import gl_pose_to_ros, head_forward_xy_from_quat, quat_xyzw_to_rotmat
from anda_ar_v03.session_io import SessionPlayer, SessionRecorder
from anda_ar_v03.spatial_core import SpatialFloorCore


REPO_ROOT = Path(__file__).resolve().parents[3]
V034_PROFILE = REPO_ROOT / "config" / "v034" / "viture_v034_profile.yaml"


def _ros_ypr_to_gl_pose(pos_ros: np.ndarray, yaw_deg: float, pitch_deg: float, roll_deg: float = 0.0) -> list[float]:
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


def _imu_acc_for_world_az(quat_ros_xyzw: np.ndarray, az_world_extra: float) -> np.ndarray:
    r_wg = quat_xyzw_to_rotmat(quat_ros_xyzw)
    acc_world = np.array([0.0, 0.0, 9.72 + float(az_world_extra)], dtype=np.float64)
    acc_body = r_wg.T @ acc_world
    return R_IMU_TO_GLASSES_BODY.T @ acc_body


def test_v034_profile_preserves_v033_and_loads_audio_config(tmp_path: Path):
    calib = load_calibration_config(V034_PROFILE)
    assert abs(calib.gait.eye_height_m - 2.15) < 1e-4
    assert calib.spatial_dev.heading_mode == "hybrid_preview"
    assert calib.spatial_dev.progressive_transition is True
    assert calib.spatial_dev.near_proximity_enabled is True
    assert calib.spatial_dev.motion_filter_rate_mode == "adaptive"

    assert calib.audio_cueing.enabled_on_start is False
    assert calib.audio_cueing.visual_enabled_on_start is True
    assert tuple(calib.audio_cueing.bpm_presets) == (80.0, 100.0, 120.0)
    assert abs(calib.audio_cueing.bpm - 100.0) < 1e-4
    assert abs(calib.audio_cueing.volume - 0.70) < 1e-4
    assert calib.audio_cueing.device_policy == "auto"

    copy_yaml = tmp_path / "profile_copy.yaml"
    calib.audio_cueing.bpm = 120.0
    calib.audio_cueing.volume = 0.85
    save_calibration_config(calib, path=copy_yaml)
    reloaded = load_calibration_config(copy_yaml)
    assert abs(reloaded.audio_cueing.bpm - 120.0) < 1e-4
    assert abs(reloaded.audio_cueing.volume - 0.85) < 1e-4
    assert tuple(reloaded.audio_cueing.bpm_presets) == (80.0, 100.0, 120.0)


def test_coreaudio_device_selection_and_non_mutation_of_mac_default():
    fake_devs = [
        {
            "id": 74,
            "name": "Bocinas de MacBook Air",
            "manufacturer": "Apple Inc.",
            "uid": "BuiltInSpeakerDevice",
            "transport": "BuiltIn",
            "is_default_output": True,
            "matches_viture": False,
        },
        {
            "id": 91,
            "name": "VITURE Luma Ultra Audio",
            "manufacturer": "VITURE",
            "uid": "AppleUSBAudioEngine:VITURE:LumaUltra:1",
            "transport": "USB",
            "is_default_output": False,
            "matches_viture": True,
        },
    ]
    sel_auto = select_preferred_audio_device(fake_devs, policy="auto", keywords=("viture", "luma"))
    assert sel_auto is not None and sel_auto["id"] == 91
    sel_def = select_preferred_audio_device(fake_devs, policy="default")
    assert sel_def is not None and sel_def["id"] == 74
    sel_fallback = select_preferred_audio_device([fake_devs[0]], policy="auto")
    assert sel_fallback is not None and sel_fallback["id"] == 74

    bin_path = find_audio_metronome_bin()
    assert bin_path is not None
    before = list_coreaudio_devices(bin_path)
    assert "devices" in before and len(before["devices"]) >= 1
    default_before = before["default_output_device_id"]

    # Abrir dispositivo CoreAudio real en silencio (volume=0.0) sin alterar la salida global del Mac
    cfg = AudioCueingConfig(enabled_on_start=True, bpm=120.0, volume=0.0, device_policy="default")
    ctrl = MetronomeController(config=cfg, bin_path=bin_path)
    assert ctrl.start(timeout_s=4.0) is True
    time.sleep(0.35)
    st = ctrl.get_status(visual_enabled=True)
    assert st.backend_ready is True
    assert st.device_mode in ("coreaudio", "null")
    ctrl.close()

    after = list_coreaudio_devices(bin_path)
    assert after["default_output_device_id"] == default_before


def test_metronome_timing_precision_under_cpu_load_all_bpms():
    bin_path = find_audio_metronome_bin()
    assert bin_path is not None

    stop_load = threading.Event()

    def _cpu_stress() -> None:
        rng = np.random.default_rng(42)
        img = rng.integers(0, 255, (760, 1280, 3), dtype=np.uint8)
        while not stop_load.is_set():
            small = cv2.resize(img, (640, 360), interpolation=cv2.INTER_AREA)
            _ = cv2.GaussianBlur(small, (7, 7), 1.5)
            _ = np.fft.rfft(small[:, :, 0].ravel()[:8192])

    stress_threads = [threading.Thread(target=_cpu_stress, daemon=True) for _ in range(2)]
    for th in stress_threads:
        th.start()

    try:
        for dev_mode in ("default", "null"):
            beats: list[dict] = []
            ev_lock = threading.Lock()

            def _on_beat(ev: dict) -> None:
                with ev_lock:
                    beats.append(ev)

            cfg = AudioCueingConfig(enabled_on_start=False, bpm=80.0, volume=0.0, device_policy=dev_mode)
            ctrl = MetronomeController(config=cfg, bin_path=bin_path, on_beat=_on_beat)
            assert ctrl.start(timeout_s=4.0) is True
            ctrl.set_enabled(True)

            for bpm in (80.0, 100.0, 120.0):
                ctrl.set_bpm(bpm)
                # Dejar estabilizar tras cambio de BPM y capturar >= 4 intervalos por nivel
                time.sleep(0.05)
                with ev_lock:
                    start_idx = len(beats)
                expected_period_ms = 60000.0 / bpm
                wait_s = (60.0 / bpm) * 4.4
                time.sleep(wait_s)
                with ev_lock:
                    seg_beats = [b for b in beats[start_idx:] if abs(float(b["bpm"]) - bpm) < 0.2]

                assert len(seg_beats) >= 4, f"Pocos pulsos a {bpm} BPM ({dev_mode}): {len(seg_beats)}"
                sched_ns = [int(b["scheduled_mono_ns"]) for b in seg_beats]
                actual_ns = [int(b["actual_output_mono_ns"]) for b in seg_beats]
                render_ns = [int(b["render_callback_mono_ns"]) for b in seg_beats]
                # Verificar distincion entre instante programado, callback y salida real
                assert all(s > 0 and a > 0 and r > 0 for s, a, r in zip(sched_ns, actual_ns, render_ns))
                if dev_mode == "default":
                    assert all(a > r for a, r in zip(actual_ns, render_ns))
                else:
                    assert all(abs(a - r) < 5_000_000 for a, r in zip(actual_ns, render_ns))

                actual_intervals_ms = np.diff(actual_ns) * 1e-6
                interval_errors_ms = np.abs(actual_intervals_ms - expected_period_ms)
                assert float(np.mean(interval_errors_ms)) < 0.50
                assert float(np.percentile(interval_errors_ms, 95)) < 2.00

                timing_errs = [abs(float(b["timing_error_ms"])) for b in seg_beats]
                assert max(timing_errs) < 1.00

            ctrl.close()
    finally:
        stop_load.set()
        for th in stress_threads:
            th.join(timeout=1.5)


def test_four_modalities_and_head_up_independence():
    assert compute_assistance_modality(False, False) == MODALITY_NONE
    assert compute_assistance_modality(True, False) == MODALITY_VISUAL_ONLY
    assert compute_assistance_modality(False, True) == MODALITY_AUDIO_ONLY
    assert compute_assistance_modality(True, True) == MODALITY_COMBINED
    assert classify_bpm_level(80.0) == "slow"
    assert classify_bpm_level(100.0) == "medium"
    assert classify_bpm_level(120.0) == "fast"
    assert classify_bpm_level(92.0) == "custom"

    calib = load_calibration_config(V034_PROFILE)
    core = SpatialFloorCore(calib, auto_calibrate_on_lock=True)

    # Mirando abajo -> ACTIVE_VISIBLE con quads
    st_down = None
    for i in range(6):
        t = 1.0 + i * 0.033
        core.ingest_gl_pose(_ros_ypr_to_gl_pose(np.array([0.0, 0.0, 2.15]), 0.0, 56.0), int(t * 1e9), 1, 0, t)
        st_down = core.step(t)
    assert st_down is not None and st_down.state_code == "ACTIVE_VISIBLE"
    assert len(st_down.quads_gl) > 0

    # Levantar cabeza -> ACTIVE_GAZE_HIDDEN, quads desaparecen
    st_up = None
    for i in range(18):
        t = 1.25 + i * 0.033
        core.ingest_gl_pose(_ros_ypr_to_gl_pose(np.array([0.0, 0.0, 2.15]), 0.0, 2.0), int(t * 1e9), 1, 0, t)
        st_up = core.step(t)
    assert st_up is not None and st_up.state_code == "ACTIVE_GAZE_HIDDEN"
    assert len(st_up.quads_gl) == 0

    # Mientras tanto, el metronomo independiente sigue emitiendo pulsos sin alterarse
    bin_path = find_audio_metronome_bin()
    assert bin_path is not None
    beats: list[dict] = []
    ctrl = MetronomeController(
        config=AudioCueingConfig(enabled_on_start=True, bpm=120.0, volume=0.0, device_policy="null"),
        bin_path=bin_path,
        on_beat=beats.append,
    )
    assert ctrl.start() is True
    time.sleep(1.3)
    ctrl.close()
    assert len(beats) >= 2


def test_passive_cadence_estimation_and_session_audio_events(tmp_path: Path):
    # Cadencia pasiva durante marcha a 100 spm (1.667 Hz)
    flt = RealtimeMotionFilter(biquad_fs_hz=30.303, rate_mode="adaptive")
    dt = 0.033
    step_hz = 100.0 / 60.0
    last_est = None
    for i in range(120):
        t = 1.0 + i * dt
        pos = np.array([i * dt * 0.65, 0.0, 2.15])
        _, q_ros = gl_pose_to_ros(_ros_ypr_to_gl_pose(pos, 0.0, 50.0))
        hf = head_forward_xy_from_quat(q_ros)
        az_step = 1.5 * math.sin(2.0 * math.pi * step_hz * (i * dt))
        acc = _imu_acc_for_world_az(q_ros, az_step)
        flt.ingest_imu_agg(acc, gyr_rms=0.08, jerk_max=80.0, n_samples=33, now_s=t)
        last_est = flt.update(pos[:2], q_ros, hf, t)
    assert last_est is not None and last_est.is_walking is True
    assert last_est.estimated_cadence_spm is not None
    assert 92.0 <= last_est.estimated_cadence_spm <= 108.0

    # En pausa prolongada devuelve None
    for j in range(45):
        t = 5.5 + j * dt
        pos = np.array([4.0, 0.0, 2.15])
        _, q_ros = gl_pose_to_ros(_ros_ypr_to_gl_pose(pos, 0.0, 50.0))
        hf = head_forward_xy_from_quat(q_ros)
        acc = _imu_acc_for_world_az(q_ros, 0.0)
        flt.ingest_imu_agg(acc, gyr_rms=0.01, jerk_max=5.0, n_samples=33, now_s=t)
        last_est = flt.update(pos[:2], q_ros, hf, t)
    assert last_est is not None and last_est.estimated_cadence_spm is None

    # Registro y recarga en SessionRecorder / SessionPlayer
    sdir = tmp_path / "rec_test"
    rec = SessionRecorder(sdir, meta={"version": "0.3.4-preview"})
    rec.write_audio_event(
        {
            "type": "METRONOME_BEAT",
            "mono_ns": 1_000_000_000,
            "scheduled_mono_ns": 1_000_000_000,
            "actual_output_mono_ns": 1_000_010_000,
            "bpm": 100.0,
            "bpm_level": "medium",
            "volume": 0.7,
            "assistance_modality": "COMBINED",
            "estimated_cadence_spm": 99.5,
        }
    )
    summary = rec.close()
    assert summary["audio_events"] == 1
    assert summary["metronome_beats"] == 1
    player = SessionPlayer(sdir)
    assert len(player.audio_events) == 1
    assert player.audio_events[0]["estimated_cadence_spm"] == 99.5


def test_live_mp4_audio_mux_sync_and_bpm_change_performance(tmp_path: Path):
    ff = find_ffmpeg()
    fp = find_ffprobe()
    bin_path = find_audio_metronome_bin()
    assert ff is not None and fp is not None and bin_path is not None

    calib = load_calibration_config(V034_PROFILE)
    core = SpatialFloorCore(calib, auto_calibrate_on_lock=True)
    core.ingest_rgb_frame(np.full((360, 640, 3), 38, dtype=np.uint8), 1_000_000_000)
    core.ingest_gl_pose(_ros_ypr_to_gl_pose(np.array([0.0, 0.0, 2.15]), 0.0, 56.0), 1_000_000_000, 1, 0, 1.0)
    st = core.step(1.0)
    snap = RenderSnapshot(core, st.recenter_gen)

    raw_mp4 = tmp_path / "session_av.mp4"
    wav_path = tmp_path / "metronome_audio.wav"
    vid = AsyncVideoRecorder(raw_mp4, width=1280, height=820)
    assert vid.start() is True

    # Volumen 0.85 en modo null (silencioso para hardware, PCM completo en WAV para medir sincronia real)
    ctrl = MetronomeController(
        config=AudioCueingConfig(enabled_on_start=False, bpm=80.0, volume=0.85, device_policy="null"),
        bin_path=bin_path,
    )
    assert ctrl.start() is True
    rec_start = ctrl.start_audio_recording(wav_path)
    assert rec_start is not None and int(rec_start.get("audio_start_mono_ns", 0)) > 0
    ctrl.set_enabled(True)

    # Grabar ~4.5s a ~30 fps con cambio en vivo 80 BPM -> 120 BPM a mitad de sesion
    t0 = time.perf_counter()
    bpm_switched = False
    n_frames = 135
    for i in range(n_frames):
        elapsed = time.perf_counter() - t0
        if (not bpm_switched) and elapsed >= 2.25:
            ctrl.set_bpm(120.0)
            bpm_switched = True
        now_ns = time.monotonic_ns()
        ast = ctrl.get_status(visual_enabled=True, estimated_cadence_spm=100.0)
        dash = compose_v034_dashboard(
            snap,
            st,
            audio_status=ast,
            recording=True,
            highlight_projection_area=True,
            now_mono_ns=now_ns,
        )
        assert vid.submit(dash) is True
        target = t0 + (i + 1) / 30.0
        rem = target - time.perf_counter()
        if rem > 0:
            time.sleep(rem)

    audio_stop = ctrl.stop_audio_recording()
    ctrl.close()
    vstats = vid.close()

    assert vstats["failed"] is False
    assert vstats["frames_dropped"] == 0
    assert vstats["effective_fps"] >= 22.0
    assert audio_stop is not None and int(audio_stop["audio_start_mono_ns"]) > 0
    assert int(audio_stop["ring_dropped_frames"]) == 0

    mux = mux_audio_into_mp4(
        raw_mp4,
        wav_path,
        raw_mp4,
        video_start_mono_ns=int(vstats["first_write_mono_ns"]),
        audio_start_mono_ns=int(audio_stop["audio_start_mono_ns"]),
        video_duration_s=float(vstats["duration_s"]),
    )
    assert mux["mux_ok"] is True and mux["audio_included"] is True

    # Verificar streams con ffprobe
    pr = subprocess.run(
        [fp, "-v", "error", "-show_streams", "-of", "json", str(raw_mp4)],
        capture_output=True,
        text=True,
        check=True,
    )
    streams = json.loads(pr.stdout)["streams"]
    codecs = {s["codec_type"]: s["codec_name"] for s in streams}
    assert codecs.get("video") == "h264"
    assert codecs.get("audio") == "aac"

    # Extraer audio real decodificado desde el MP4 para detectar los clics
    dec = subprocess.run(
        [ff, "-hide_banner", "-loglevel", "error", "-i", str(raw_mp4), "-f", "s16le", "-ac", "1", "-ar", "48000", "pipe:1"],
        capture_output=True,
        check=True,
    )
    pcm = np.frombuffer(dec.stdout, dtype=np.int16).astype(np.float64) / 32768.0
    sr = 48000.0
    audio_onsets_s: list[float] = []
    idx = 0
    thresh = 0.08
    min_gap = int(0.32 * sr)
    while idx < len(pcm):
        if abs(pcm[idx]) >= thresh:
            audio_onsets_s.append(idx / sr)
            idx += min_gap
        else:
            idx += 1

    assert len(audio_onsets_s) >= 6, f"Pocos clics detectados en MP4: {audio_onsets_s}"
    audio_ivs = np.diff(audio_onsets_s)
    # Primeros intervalos ~80 BPM (0.75s), ultimos ~120 BPM (0.50s)
    assert abs(float(audio_ivs[0]) - 0.750) < 0.035
    assert abs(float(audio_ivs[-1]) - 0.500) < 0.035

    # Detectar flancos de subida del LED verde de pulso en el video MP4 (x=758, y=86)
    cap = cv2.VideoCapture(str(raw_mp4))
    assert cap.isOpened()
    led_onsets_s: list[float] = []
    prev_on = False
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        t_ms = float(cap.get(cv2.CAP_PROP_POS_MSEC))
        # BGR en (86, 758): verde brillante (60, 235, 120) vs apagado (32, 62, 42)
        g_val = int(frame[86, 758, 1])
        is_on = g_val >= 150
        if is_on and not prev_on:
            led_onsets_s.append(t_ms * 1e-3)
        prev_on = is_on
    cap.release()

    assert len(led_onsets_s) >= 5, f"Pocos destellos LED en video MP4: {led_onsets_s}"
    sync_diffs_ms = [min(abs(a_t - v_t) for v_t in led_onsets_s) * 1000.0 for a_t in audio_onsets_s[1:-1]]
    assert sync_diffs_ms and float(np.mean(sync_diffs_ms)) < 40.0
    assert max(sync_diffs_ms) < 55.0


def test_v034_dashboard_modalities_buttons_and_keybindings(tmp_path: Path):
    calib = load_calibration_config(V034_PROFILE)
    core = SpatialFloorCore(calib, auto_calibrate_on_lock=True)
    core.ingest_rgb_frame(np.full((360, 640, 3), 50, dtype=np.uint8), 1_000_000_000)
    core.ingest_gl_pose(_ros_ypr_to_gl_pose(np.array([0.0, 0.0, 2.15]), 0.0, 56.0), 1_000_000_000, 1, 0, 1.0)
    st = core.step(1.0)
    snap = RenderSnapshot(core, st.recenter_gen)

    bin_path = find_audio_metronome_bin()
    ctrl = MetronomeController(
        config=AudioCueingConfig(enabled_on_start=True, bpm=100.0, volume=0.7, device_policy="null"),
        bin_path=bin_path,
    )
    assert ctrl.start() is True
    try:
        for vis in (True, False):
            for aud in (True, False):
                ctrl.set_enabled(aud)
                ast = ctrl.get_status(visual_enabled=vis, estimated_cadence_spm=101.2)
                dash = compose_v034_dashboard(
                    snap, st, audio_status=ast, recording=True, save_toast="TEST OK", incident_count=1
                )
                assert dash.shape == (820, 1280, 3)
    finally:
        ctrl.close()

    rects = get_v034_button_rects()
    assert len(rects) >= 46
    for (x0, y0, x1, y1), payload, _ in rects:
        assert 0 <= x0 < x1 <= 1280
        assert 0 <= y0 < y1 <= 820
        assert "cmd" in payload

    # Sin colisiones en tabla de atajos
    for k in ("a", "i", "n", "z", "x"):
        assert k in V034_KEYBINDINGS
    assert len(V034_KEYBINDINGS) == len(set(V034_KEYBINDINGS.keys()))


def test_v034_launcher_guards_empty_audio_device_and_syntax():
    launcher = REPO_ROOT / "scripts" / "anda-v034"
    txt = launcher.read_text(encoding="utf-8")
    assert 'if [[ -n "$audio_device_arg" ]]; then' in txt
    assert "audio_device:='${audio_device_arg}'\"" in txt
    res = subprocess.run(["bash", "-n", str(launcher)], capture_output=True, text=True, check=False)
    assert res.returncode == 0, res.stderr

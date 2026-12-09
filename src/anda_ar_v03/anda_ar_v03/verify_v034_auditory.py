"""Verificación de precisión temporal, sincronización A/V, rendimiento y regresión espacial (ANDA V0.3.4)."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import subprocess
import tempfile
import threading
import time
from typing import Any, Dict, List

import cv2
import numpy as np

from anda_ar_v03.audio_metronome import (
    MetronomeController,
    find_audio_metronome_bin,
    list_coreaudio_devices,
)
from anda_ar_v03.calibration import AudioCueingConfig, load_calibration_config
from anda_ar_v03.dev_dashboard import compose_v034_dashboard
from anda_ar_v03.live_video import AsyncVideoRecorder, RenderSnapshot, find_ffmpeg, mux_audio_into_mp4
from anda_ar_v03.spatial_core import SpatialFloorCore
from anda_ar_v03.verify_v033_preview import DEFAULT_DATASET_ROOT, SESSIONS, _run_session_at_ros2_rate


REPO_ROOT = Path(__file__).resolve().parents[3]
V034_PROFILE = REPO_ROOT / "config" / "v034" / "viture_v034_profile.yaml"
DEFAULT_OUT_JSON = Path("/Volumes/HumanDev/ANDA/Cache/v034-runtime/logs/v034_verify_summary.json")


def _benchmark_metronome_precision(bin_path: str) -> List[Dict[str, Any]]:
    stop_load = threading.Event()

    def _stress() -> None:
        arr = np.full((760, 1280, 3), 90, dtype=np.uint8)
        while not stop_load.is_set():
            sm = cv2.resize(arr, (640, 360), interpolation=cv2.INTER_AREA)
            _ = np.fft.rfft(sm[:, :, 0].ravel()[:8192])

    workers = [threading.Thread(target=_stress, daemon=True) for _ in range(2)]
    for w in workers:
        w.start()

    rows: List[Dict[str, Any]] = []
    try:
        for mode in ("default", "null"):
            beats: List[Dict[str, Any]] = []
            lock = threading.Lock()
            ctrl = MetronomeController(
                config=AudioCueingConfig(enabled_on_start=False, bpm=80.0, volume=0.0, device_policy=mode),
                bin_path=bin_path,
                on_beat=lambda b: (lock.acquire(), beats.append(b), lock.release()),
            )
            if not ctrl.start(timeout_s=4.0):
                raise RuntimeError(f"No se pudo iniciar metrónomo en modo {mode}")
            ctrl.set_enabled(True)
            for bpm in (80.0, 100.0, 120.0):
                ctrl.set_bpm(bpm)
                time.sleep(0.05)
                with lock:
                    idx0 = len(beats)
                time.sleep((60.0 / bpm) * 5.2)
                with lock:
                    seg = [b for b in beats[idx0:] if abs(float(b["bpm"]) - bpm) < 0.2]
                act_ns = [int(b["actual_output_mono_ns"]) for b in seg]
                ivs_ms = np.diff(act_ns) * 1e-6
                exp_ms = 60000.0 / bpm
                iv_err = np.abs(ivs_ms - exp_ms)
                cb_errs = [abs(float(b["timing_error_ms"])) for b in seg]
                rows.append(
                    {
                        "mode": mode,
                        "bpm": bpm,
                        "beats": len(seg),
                        "expected_period_ms": round(exp_ms, 3),
                        "mean_interval_err_ms": round(float(np.mean(iv_err)), 4),
                        "p95_interval_err_ms": round(float(np.percentile(iv_err, 95)), 4),
                        "max_clock_err_ms": round(max(cb_errs), 4),
                    }
                )
            ctrl.close()
    finally:
        stop_load.set()
        for w in workers:
            w.join(timeout=1.5)
    return rows


def _benchmark_av_recording(bin_path: str) -> Dict[str, Any]:
    tmp_root = Path("/Volumes/HumanDev/ANDA/Cache/v034-runtime/tmp")
    tmp_root.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=str(tmp_root)) as td:
        tdir = Path(td)
        calib = load_calibration_config(V034_PROFILE)
        core = SpatialFloorCore(calib, auto_calibrate_on_lock=True)
        core.ingest_rgb_frame(np.full((360, 640, 3), 40, dtype=np.uint8), 1_000_000_000)
        core.ingest_gl_pose([0.0, 2.15, 0.0, 0.88, -0.47, 0.0, 0.0], 1_000_000_000, 1, 0, 1.0)
        st = core.step(1.0)
        snap = RenderSnapshot(core, st.recenter_gen)

        mp4_path = tdir / "verify_av.mp4"
        wav_path = tdir / "verify_audio.wav"
        vid = AsyncVideoRecorder(mp4_path, width=1280, height=820)
        assert vid.start()
        ctrl = MetronomeController(
            config=AudioCueingConfig(enabled_on_start=False, bpm=80.0, volume=0.85, device_policy="null"),
            bin_path=bin_path,
        )
        assert ctrl.start()
        ctrl.start_audio_recording(wav_path)
        ctrl.set_enabled(True)

        t0 = time.perf_counter()
        switched = False
        for i in range(120):
            if (not switched) and (time.perf_counter() - t0) >= 2.0:
                ctrl.set_bpm(120.0)
                switched = True
            ast = ctrl.get_status(visual_enabled=True)
            dash = compose_v034_dashboard(snap, st, audio_status=ast, recording=True, now_mono_ns=time.monotonic_ns())
            vid.submit(dash)
            rem = (t0 + (i + 1) / 30.0) - time.perf_counter()
            if rem > 0:
                time.sleep(rem)

        astop = ctrl.stop_audio_recording()
        ctrl.close()
        vstats = vid.close()
        mux = mux_audio_into_mp4(
            mp4_path,
            wav_path,
            mp4_path,
            video_start_mono_ns=int(vstats["first_write_mono_ns"]),
            audio_start_mono_ns=int(astop["audio_start_mono_ns"]),
            video_duration_s=float(vstats["duration_s"]),
        )

        ff = find_ffmpeg()
        assert ff is not None
        dec = subprocess.run(
            [ff, "-hide_banner", "-loglevel", "error", "-i", str(mp4_path), "-f", "s16le", "-ac", "1", "-ar", "48000", "pipe:1"],
            capture_output=True,
            check=True,
        )
        pcm = np.frombuffer(dec.stdout, dtype=np.int16).astype(np.float64) / 32768.0
        onsets_s: List[float] = []
        idx = 0
        while idx < len(pcm):
            if abs(pcm[idx]) >= 0.08:
                onsets_s.append(idx / 48000.0)
                idx += int(0.32 * 48000)
            else:
                idx += 1

        cap = cv2.VideoCapture(str(mp4_path))
        led_s: List[float] = []
        prev_on = False
        while True:
            ok, fr = cap.read()
            if not ok:
                break
            t_s = float(cap.get(cv2.CAP_PROP_POS_MSEC)) * 1e-3
            on = int(fr[86, 758, 1]) >= 150
            if on and not prev_on:
                led_s.append(t_s)
            prev_on = on
        cap.release()

        diffs_ms = [min(abs(a - v) for v in led_s) * 1000.0 for a in onsets_s[1:-1]] if (led_s and len(onsets_s) > 2) else []
        return {
            "encoder": vstats["encoder"],
            "effective_fps": vstats["effective_fps"],
            "frames_written": vstats["frames_written"],
            "frames_dropped": vstats["frames_dropped"],
            "mux_ok": mux.get("mux_ok"),
            "audio_offset_ms": mux.get("audio_offset_ms"),
            "audio_clicks_detected": len(onsets_s),
            "video_led_flashes": len(led_s),
            "av_sync_mean_err_ms": round(float(np.mean(diffs_ms)), 2) if diffs_ms else None,
            "av_sync_max_err_ms": round(float(max(diffs_ms)), 2) if diffs_ms else None,
        }


def main() -> int:
    parser = argparse.ArgumentParser(description="Verificación de software ANDA V0.3.4 Preview")
    parser.add_argument("--dataset-root", type=Path, default=DEFAULT_DATASET_ROOT)
    parser.add_argument("--out-json", type=Path, default=DEFAULT_OUT_JSON)
    args = parser.parse_args()

    bin_path = find_audio_metronome_bin()
    if not bin_path:
        raise RuntimeError("No se encontró anda_audio_metronome compilado")

    dev_info = list_coreaudio_devices(bin_path)
    precision_rows = _benchmark_metronome_precision(bin_path)
    av_summary = _benchmark_av_recording(bin_path)

    spatial_rows: List[Dict[str, Any]] = []
    for sname in SESSIONS:
        sdir = args.dataset_root / sname
        if not (sdir / "session.sqlite3").is_file():
            continue
        res = _run_session_at_ros2_rate(sdir, "hybrid_preview", "adaptive")
        spatial_rows.append(res)
        assert res["max_drift_mm"] < 1e-4
        assert res["abrupt_wipes"] == 0

    print("=== Precision Temporal Metronomo (bajo carga CPU) ===")
    for r in precision_rows:
        print(
            f"  mode={r['mode']:7s} bpm={r['bpm']:5.1f} beats={r['beats']:2d} "
            f"mean_iv_err={r['mean_interval_err_ms']:.4f}ms p95_iv_err={r['p95_interval_err_ms']:.4f}ms "
            f"max_clk_err={r['max_clock_err_ms']:.4f}ms"
        )
    print("=== Sincronizacion A/V y Rendimiento MP4 ===")
    print(" ", json.dumps(av_summary, ensure_ascii=False))
    print(f"=== Regresion Espacial V0.3.3 ({len(spatial_rows)} sesiones) === OK")

    summary = {
        "coreaudio_devices": dev_info,
        "precision": precision_rows,
        "av_recording": av_summary,
        "spatial_regression": spatial_rows,
    }
    args.out_json.parent.mkdir(parents=True, exist_ok=True)
    args.out_json.write_text(json.dumps(summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"Verificacion V0.3.4 OK -> {args.out_json}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

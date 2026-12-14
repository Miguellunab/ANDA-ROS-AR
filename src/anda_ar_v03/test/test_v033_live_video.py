"""Pruebas unitarias para la grabación asíncrona en vivo a MP4 (ANDA V0.3.3)."""

from __future__ import annotations

import math
from pathlib import Path
import time

import cv2
import numpy as np

from anda_ar_v03.calibration import load_calibration_config
from anda_ar_v03.dev_dashboard import compose_v033_dashboard
from anda_ar_v03.live_video import AsyncVideoRecorder, RenderSnapshot, find_ffmpeg
from anda_ar_v03.spatial_core import SpatialFloorCore


REPO_ROOT = Path(__file__).resolve().parents[3]
V033_PROFILE = REPO_ROOT / "config" / "v033" / "viture_v033_profile.yaml"


def _ros_ypr_to_gl_pose(pos_ros: np.ndarray, yaw_deg: float, pitch_deg: float) -> list[float]:
    cy = math.cos(math.radians(yaw_deg) * 0.5)
    sy = math.sin(math.radians(yaw_deg) * 0.5)
    cp = math.cos(math.radians(pitch_deg) * 0.5)
    sp = math.sin(math.radians(pitch_deg) * 0.5)
    return [float(-pos_ros[1]), float(pos_ros[2]), float(-pos_ros[0]), float(cp * cy), float(-(sp * cy)), float(cp * sy), float(sp * sy)]


def test_async_video_recorder_streams_vfr_mp4_at_30fps(tmp_path: Path):
    assert find_ffmpeg() is not None
    out_mp4 = tmp_path / "live_test.mp4"
    rec = AsyncVideoRecorder(out_mp4, width=1280, height=760)
    assert rec.start() is True
    assert rec.encoder in ("h264_videotoolbox", "libx264")

    base = np.full((760, 1280, 3), 24, dtype=np.uint8)
    n_frames = 40
    t0 = time.perf_counter()
    for i in range(n_frames):
        fr = base.copy()
        x0 = (i * 28) % 1160
        fr[200:460, x0 : x0 + 80] = (40, 220, 80)
        assert rec.submit(fr) is True
        target = t0 + (i + 1) / 30.0
        rem = target - time.perf_counter()
        if rem > 0:
            time.sleep(rem)

    stats = rec.close()
    assert stats["failed"] is False
    assert stats["frames_submitted"] == n_frames
    assert stats["frames_written"] == n_frames
    assert stats["frames_dropped"] == 0
    assert stats["effective_fps"] >= 22.0
    assert out_mp4.is_file() and out_mp4.stat().st_size > 1000

    cap = cv2.VideoCapture(str(out_mp4))
    assert cap.isOpened()
    assert int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)) == 1280
    assert int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)) == 760
    assert int(cap.get(cv2.CAP_PROP_FRAME_COUNT)) >= n_frames - 1
    ok, frame = cap.read()
    cap.release()
    assert ok and frame is not None and frame.shape == (760, 1280, 3)


def test_render_snapshot_composes_v033_dashboard():
    calib = load_calibration_config(V033_PROFILE)
    core = SpatialFloorCore(calib, auto_calibrate_on_lock=True)
    core.ingest_rgb_frame(np.full((360, 640, 3), 50, dtype=np.uint8), 1_000_000_000)
    core.ingest_gl_pose(_ros_ypr_to_gl_pose(np.array([0.0, 0.0, 2.15]), 0.0, 60.0), 1_000_000_000, 1, 0, 1.0)
    st = core.step(1.0)
    snap = RenderSnapshot(core, st.recenter_gen)
    dash = compose_v033_dashboard(snap, st, recording=True, highlight_projection_area=True, incident_count=2)
    assert dash.shape == (760, 1280, 3)

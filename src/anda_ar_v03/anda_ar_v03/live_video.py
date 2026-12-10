"""Grabación asíncrona del visor ANDA a MP4 (ffmpeg + VideoToolbox) sin bloquear el algoritmo espacial."""

from __future__ import annotations

import os
from pathlib import Path
import queue
import shutil
import subprocess
import sys
import threading
import time
from typing import Any, Dict, List, Optional

import numpy as np


def find_ffmpeg() -> Optional[str]:
    env = os.environ.get("ANDA_FFMPEG", "").strip()
    if env and Path(env).is_file():
        return env
    found = shutil.which("ffmpeg")
    if found:
        return found
    cand = Path(sys.executable).resolve().parent / "ffmpeg"
    return str(cand) if cand.is_file() else None


class RenderPoseStub:
    """Sustituto inmutable del PoseBuffer para componer el visor fuera del lock del algoritmo."""

    def __init__(self, synced: Any, latest: Any) -> None:
        self._synced = synced
        self.latest = latest

    def lookup(self, *_args: Any, **_kwargs: Any) -> Any:
        return self._synced


class RenderSnapshot:
    """Instantánea ligera del núcleo espacial con la interfaz que usa compose_*_dashboard."""

    def __init__(self, core: Any, recenter_gen: int) -> None:
        self.calib = core.calib
        self.latest_rgb_bgr = core.latest_rgb_bgr
        self.latest_rgb_mono_ns = int(core.latest_rgb_mono_ns)
        self.calib_origin_xy = core.calib_origin_xy
        self.trail_xy = list(core.trail_xy)
        synced = (
            core.pose_buffer.lookup(self.latest_rgb_mono_ns, expected_gen=recenter_gen)
            if self.latest_rgb_mono_ns > 0
            else None
        )
        self.pose_buffer = RenderPoseStub(synced, core.pose_buffer.latest)


class AsyncVideoRecorder:
    """Cola + hilo escritor que envía fotogramas BGR a ffmpeg (h264_videotoolbox, fallback libx264).

    Los fotogramas se sellan con el reloj real (VFR): no se duplican ni se inventan fotogramas.
    El MP4 es fragmentado, de modo que queda reproducible incluso ante un cierre abrupto.
    """

    ENCODERS = (
        ("h264_videotoolbox", ["-c:v", "h264_videotoolbox", "-b:v", "10M", "-allow_sw", "1"]),
        ("libx264", ["-c:v", "libx264", "-preset", "ultrafast", "-crf", "21"]),
    )

    def __init__(self, out_path: str | Path, width: int, height: int, queue_len: int = 90) -> None:
        self.out_path = Path(out_path)
        self.width = int(width)
        self.height = int(height)
        self._q: "queue.Queue[Optional[np.ndarray]]" = queue.Queue(maxsize=int(queue_len))
        self._proc: Optional[subprocess.Popen] = None
        self._thread: Optional[threading.Thread] = None
        self.encoder = ""
        self.failed = False
        self.submitted = 0
        self.written = 0
        self.dropped = 0
        self._t_first: Optional[float] = None
        self._t_last: Optional[float] = None
        self._lock = threading.Lock()

    def start(self) -> bool:
        ff = find_ffmpeg()
        if ff is None:
            self.failed = True
            return False
        self.out_path.parent.mkdir(parents=True, exist_ok=True)
        for name, enc_args in self.ENCODERS:
            if name == "h264_videotoolbox" and sys.platform != "darwin":
                continue
            cmd: List[str] = [
                ff, "-hide_banner", "-loglevel", "error", "-y",
                "-use_wallclock_as_timestamps", "1",
                "-f", "rawvideo", "-pix_fmt", "bgr24", "-framerate", "1000",
                "-video_size", f"{self.width}x{self.height}", "-i", "pipe:0",
                "-fps_mode", "vfr",
                *enc_args,
                "-pix_fmt", "yuv420p", "-g", "50",
                "-movflags", "+frag_keyframe+empty_moov+default_base_moof",
                str(self.out_path),
            ]
            try:
                proc = subprocess.Popen(
                    cmd, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL, start_new_session=True,
                )
            except OSError:
                continue
            time.sleep(0.25)
            if proc.poll() is None:
                self._proc = proc
                self.encoder = name
                self._thread = threading.Thread(target=self._writer_loop, name="anda-video-writer", daemon=True)
                self._thread.start()
                return True
        self.failed = True
        return False

    def submit(self, frame_bgr: np.ndarray) -> bool:
        """No bloqueante: si la cola está llena descarta el fotograma y lo contabiliza."""
        if self.failed or self._proc is None:
            return False
        if frame_bgr.shape[0] != self.height or frame_bgr.shape[1] != self.width:
            return False
        now = time.monotonic()
        try:
            self._q.put_nowait(np.ascontiguousarray(frame_bgr))
        except queue.Full:
            self.dropped += 1
            return False
        with self._lock:
            self.submitted += 1
            if self._t_first is None:
                self._t_first = now
            self._t_last = now
        return True

    def _writer_loop(self) -> None:
        assert self._proc is not None and self._proc.stdin is not None
        stdin = self._proc.stdin
        while True:
            item = self._q.get()
            if item is None:
                break
            try:
                stdin.write(memoryview(item))
                self.written += 1
            except (BrokenPipeError, OSError, ValueError):
                self.failed = True
                break

    def close(self, timeout_s: float = 30.0) -> Dict[str, Any]:
        if self._proc is not None:
            try:
                self._q.put(None, timeout=5.0)
            except queue.Full:
                pass
            if self._thread is not None:
                self._thread.join(timeout=timeout_s)
            try:
                if self._proc.stdin is not None:
                    self._proc.stdin.close()
            except OSError:
                pass
            try:
                self._proc.wait(timeout=timeout_s)
            except subprocess.TimeoutExpired:
                self._proc.terminate()
                try:
                    self._proc.wait(timeout=5.0)
                except subprocess.TimeoutExpired:
                    self._proc.kill()
        dur = (self._t_last - self._t_first) if (self._t_first is not None and self._t_last is not None) else 0.0
        fps = (self.written - 1) / dur if dur > 0.2 and self.written > 1 else 0.0
        return {
            "video": str(self.out_path),
            "encoder": self.encoder,
            "width": self.width,
            "height": self.height,
            "frames_submitted": self.submitted,
            "frames_written": self.written,
            "frames_dropped": self.dropped,
            "duration_s": round(dur, 3),
            "effective_fps": round(fps, 2),
            "failed": bool(self.failed),
        }

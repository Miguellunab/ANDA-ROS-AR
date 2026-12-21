"""Grabación asíncrona del visor ANDA a MP4 (ffmpeg + VideoToolbox) sin bloquear el algoritmo espacial."""

from __future__ import annotations

import json
import os
from pathlib import Path
import queue
import shutil
import subprocess
import sys
import threading
import time
from typing import Any, Dict, List, Optional
import wave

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


def find_ffprobe() -> Optional[str]:
    env = os.environ.get("ANDA_FFPROBE", "").strip()
    if env and Path(env).is_file():
        return env
    found = shutil.which("ffprobe")
    if found:
        return found
    cand = Path(sys.executable).resolve().parent / "ffprobe"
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
        self._first_write_mono_ns: int = 0
        self._last_write_mono_ns: int = 0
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
                t_w = time.monotonic_ns()
                stdin.write(memoryview(item))
                self.written += 1
                if self._first_write_mono_ns == 0:
                    self._first_write_mono_ns = t_w
                self._last_write_mono_ns = t_w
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
            "first_write_mono_ns": int(self._first_write_mono_ns),
            "last_write_mono_ns": int(self._last_write_mono_ns),
            "failed": bool(self.failed),
        }


def _probe_video_duration_s(video_mp4: Path) -> Optional[float]:
    fp = find_ffprobe()
    if fp is None or not video_mp4.is_file():
        return None
    try:
        res = subprocess.run(
            [
                fp,
                "-v",
                "error",
                "-show_entries",
                "format=duration",
                "-of",
                "json",
                str(video_mp4),
            ],
            capture_output=True,
            text=True,
            timeout=10.0,
            check=False,
        )
        if res.returncode == 0 and res.stdout.strip():
            data = json.loads(res.stdout)
            dur = float((data.get("format") or {}).get("duration", 0.0))
            if dur > 0.0:
                return dur
    except Exception:
        return None
    return None


def align_wav_to_video_clock(
    src_wav: str | Path,
    dst_wav: str | Path,
    video_start_mono_ns: int,
    audio_start_mono_ns: int,
    target_duration_s: Optional[float] = None,
) -> Dict[str, Any]:
    """Alinea una pista WAV PCM16 mono al reloj exacto del primer fotograma de vídeo."""
    src_p = Path(src_wav)
    dst_p = Path(dst_wav)
    with wave.open(str(src_p), "rb") as wf:
        nch = wf.getnchannels()
        sampwidth = wf.getsampwidth()
        sr = wf.getframerate()
        raw = wf.readframes(wf.getnframes())
    if sampwidth != 2:
        raise ValueError(f"Se esperaba WAV PCM 16-bit, recibido sampwidth={sampwidth}")

    samples = np.frombuffer(raw, dtype=np.int16)
    if nch > 1:
        samples = samples.reshape(-1, nch)[:, 0]

    offset_s = 0.0
    if int(video_start_mono_ns) > 0 and int(audio_start_mono_ns) > 0:
        offset_s = float(int(audio_start_mono_ns) - int(video_start_mono_ns)) * 1e-9

    offset_samples = int(round(offset_s * sr))
    if offset_samples < 0:
        trim = -offset_samples
        aligned = samples[trim:] if trim < len(samples) else np.zeros(0, dtype=np.int16)
    elif offset_samples > 0:
        pad = np.zeros(offset_samples, dtype=np.int16)
        aligned = np.concatenate([pad, samples])
    else:
        aligned = samples

    if target_duration_s is not None and target_duration_s > 0.0:
        target_n = max(1, int(round(float(target_duration_s) * sr)))
        if len(aligned) > target_n:
            aligned = aligned[:target_n]
        elif len(aligned) < target_n:
            aligned = np.concatenate([aligned, np.zeros(target_n - len(aligned), dtype=np.int16)])

    dst_p.parent.mkdir(parents=True, exist_ok=True)
    with wave.open(str(dst_p), "wb") as out_wf:
        out_wf.setnchannels(1)
        out_wf.setsampwidth(2)
        out_wf.setframerate(sr)
        out_wf.writeframes(np.ascontiguousarray(aligned, dtype=np.int16).tobytes())

    return {
        "sample_rate": int(sr),
        "audio_offset_ms": round(offset_s * 1000.0, 3),
        "aligned_samples": int(len(aligned)),
        "audio_duration_s": round(float(len(aligned)) / float(max(1, sr)), 3),
    }


def mux_audio_into_mp4(
    video_mp4: str | Path,
    audio_wav: str | Path,
    out_mp4: str | Path,
    video_start_mono_ns: int,
    audio_start_mono_ns: int,
    video_duration_s: Optional[float] = None,
) -> Dict[str, Any]:
    """Multiplexa el WAV del metrónomo alineado al MP4 existente sin recodificar el vídeo."""
    t_start = time.monotonic()
    v_path = Path(video_mp4)
    a_path = Path(audio_wav)
    o_path = Path(out_mp4)
    ff = find_ffmpeg()
    if ff is None or not v_path.is_file() or not a_path.is_file():
        return {
            "mux_ok": False,
            "audio_included": False,
            "reason": "missing_ffmpeg_or_inputs",
        }

    probed_dur = _probe_video_duration_s(v_path)
    eff_dur = probed_dur if (probed_dur is not None and probed_dur > 0.0) else video_duration_s

    aligned_wav = o_path.with_name(f".{o_path.stem}.aligned.wav")
    tmp_mp4 = o_path.with_name(f".{o_path.stem}.mux.mp4")
    try:
        align_info = align_wav_to_video_clock(
            a_path,
            aligned_wav,
            video_start_mono_ns=video_start_mono_ns,
            audio_start_mono_ns=audio_start_mono_ns,
            target_duration_s=eff_dur,
        )
        cmd = [
            ff,
            "-hide_banner",
            "-loglevel",
            "error",
            "-y",
            "-i",
            str(v_path),
            "-i",
            str(aligned_wav),
            "-map",
            "0:v:0",
            "-map",
            "1:a:0",
            "-c:v",
            "copy",
            "-c:a",
            "aac",
            "-b:a",
            "128k",
            "-movflags",
            "+faststart",
            str(tmp_mp4),
        ]
        res = subprocess.run(cmd, capture_output=True, text=True, timeout=60.0, check=False)
        if res.returncode != 0 or not tmp_mp4.is_file() or tmp_mp4.stat().st_size == 0:
            return {
                "mux_ok": False,
                "audio_included": False,
                "reason": res.stderr.strip() or f"ffmpeg_exit_{res.returncode}",
                **align_info,
            }
        tmp_mp4.replace(o_path)
        return {
            "mux_ok": True,
            "audio_included": True,
            "video_duration_s": round(float(eff_dur), 3) if eff_dur is not None else None,
            "mux_elapsed_ms": round((time.monotonic() - t_start) * 1000.0, 1),
            **align_info,
        }
    finally:
        for p in (aligned_wav, tmp_mp4):
            try:
                if p.exists():
                    p.unlink()
            except OSError:
                pass

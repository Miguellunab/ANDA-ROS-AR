"""Controlador Python del metrónomo nativo CoreAudio (ANDA V0.3.4)."""

from __future__ import annotations

from dataclasses import dataclass
import json
import os
from pathlib import Path
import shutil
import subprocess
import threading
import time
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

from anda_ar_v03.calibration import AudioCueingConfig


MODALITY_NONE = "NONE"
MODALITY_VISUAL_ONLY = "VISUAL_ONLY"
MODALITY_AUDIO_ONLY = "AUDIO_ONLY"
MODALITY_COMBINED = "COMBINED"

_MODALITY_LABELS_ES = {
    MODALITY_NONE: "SIN ASISTENCIA",
    MODALITY_VISUAL_ONLY: "SOLO VISUAL",
    MODALITY_AUDIO_ONLY: "SOLO AUDITIVA",
    MODALITY_COMBINED: "COMBINADA",
}


def compute_assistance_modality(visual_enabled: bool, audio_enabled: bool) -> str:
    """Devuelve la modalidad experimental activa de asistencia."""
    v = bool(visual_enabled)
    a = bool(audio_enabled)
    if v and a:
        return MODALITY_COMBINED
    if v and not a:
        return MODALITY_VISUAL_ONLY
    if (not v) and a:
        return MODALITY_AUDIO_ONLY
    return MODALITY_NONE


def modality_label_es(modality: str) -> str:
    """Etiqueta corta en español para la modalidad de asistencia."""
    return _MODALITY_LABELS_ES.get(str(modality), str(modality))


def classify_bpm_level(
    bpm: float,
    presets: Sequence[float] = (80.0, 100.0, 120.0),
) -> str:
    """Clasifica un valor de BPM respecto a los tres niveles configurados."""
    val = float(bpm)
    labels = ("slow", "medium", "fast")
    for idx, p in enumerate(presets):
        if abs(val - float(p)) <= 0.5:
            return labels[idx] if idx < len(labels) else f"preset_{idx}"
    return "custom"


def select_preferred_audio_device(
    devices: Sequence[Dict[str, Any]],
    policy: str = "auto",
    keywords: Sequence[str] = ("viture", "luma"),
) -> Optional[Dict[str, Any]]:
    """Selecciona dispositivo de salida sin mutar la configuración global del sistema."""
    if not devices:
        return None
    pol = str(policy or "auto").strip()
    pol_low = pol.lower()
    kws = [str(k).strip().lower() for k in keywords if str(k).strip()] or ["viture", "luma"]

    def _matches(dev: Dict[str, Any]) -> bool:
        if dev.get("matches_viture") is True and kws == ["viture", "luma"]:
            return True
        hay = f"{dev.get('name', '')} {dev.get('manufacturer', '')} {dev.get('uid', '')}".lower()
        return any(kw in hay for kw in kws)

    def _default_dev() -> Dict[str, Any]:
        for d in devices:
            if d.get("is_default_output"):
                return d
        return devices[0]

    if pol_low in ("", "auto"):
        for d in devices:
            if _matches(d):
                return d
        return _default_dev()
    if pol_low == "default":
        return _default_dev()
    if pol_low == "null":
        return None
    for d in devices:
        if str(d.get("uid", "")) == pol:
            return d
    for d in devices:
        hay = f"{d.get('name', '')} {d.get('manufacturer', '')} {d.get('uid', '')}".lower()
        if pol_low in hay:
            return d
    return _default_dev()


def find_audio_metronome_bin() -> Optional[str]:
    """Localiza el binario nativo anda_audio_metronome dentro del árbol de ANDA."""
    candidates: List[Path] = []
    env_bin = os.environ.get("ANDA_AUDIO_METRONOME_BIN", "").strip()
    if env_bin:
        candidates.append(Path(env_bin))
    native_dir = os.environ.get("ANDA_V030_NATIVE_DIR", "").strip()
    if native_dir:
        candidates.append(Path(native_dir) / "anda_audio_metronome")
    v034_native = os.environ.get("ANDA_V034_NATIVE_DIR", "").strip()
    if v034_native:
        candidates.append(Path(v034_native) / "anda_audio_metronome")
    anda_root = Path(os.environ.get("ANDA_ROOT", "/Volumes/HumanDev/ANDA"))
    candidates.append(anda_root / "Cache" / "v034-runtime" / "native" / "anda_audio_metronome")
    for cand in candidates:
        if cand.is_file() and os.access(cand, os.X_OK):
            return str(cand)
    found = shutil.which("anda_audio_metronome")
    return found


def list_coreaudio_devices(bin_path: Optional[str] = None) -> Dict[str, Any]:
    """Consulta dispositivos CoreAudio de salida sin modificar el predeterminado del Mac."""
    exe = bin_path or find_audio_metronome_bin()
    if not exe:
        return {"error": "anda_audio_metronome_not_found", "devices": []}
    try:
        res = subprocess.run(
            [exe, "--list-devices"],
            capture_output=True,
            text=True,
            timeout=5.0,
            check=False,
        )
        if res.returncode == 0 and res.stdout.strip():
            return json.loads(res.stdout.strip())
        return {
            "error": res.stderr.strip() or f"exit_{res.returncode}",
            "devices": [],
        }
    except Exception as exc:
        return {"error": str(exc), "devices": []}


@dataclass(frozen=True)
class AudioCueStatus:
    """Instantánea inmutable del estado de asistencia auditiva y modalidad."""

    visual_enabled: bool
    audio_enabled: bool
    modality: str
    bpm: float
    bpm_level: str
    bpm_presets: Tuple[float, ...]
    volume: float
    device_name: str
    device_uid: str
    device_transport: str
    device_matched_viture: bool
    device_mode: str
    sample_rate: float
    output_latency_ms: float
    beat_count: int
    last_beat_mono_ns: int
    last_beat_error_ms: float
    backend_ready: bool
    backend_error: str = ""
    estimated_cadence_spm: Optional[float] = None
    cue_mode: str = "fixed"
    adaptive_state: str = "MANUAL"
    baseline_cadence_spm: Optional[float] = None
    cap_bpm: Optional[float] = None
    target_bpm: Optional[float] = None
    nudge_pct: float = 5.0
    max_gain_pct: float = 10.0
    step_count: int = 0
    cadence_confidence: float = 0.0
    step_length_m: Optional[float] = None
    step_cv_pct: Optional[float] = None
    last_step_beat_async_ms: Optional[float] = None
    calibration_progress: float = 0.0


class MetronomeController:
    """Gestiona el subproceso CoreAudio `anda_audio_metronome` de forma asíncrona y no bloqueante."""

    def __init__(
        self,
        config: Optional[AudioCueingConfig] = None,
        bin_path: Optional[str] = None,
        device_override: Optional[str] = None,
        on_beat: Optional[Callable[[Dict[str, Any]], None]] = None,
        on_state_change: Optional[Callable[[Dict[str, Any]], None]] = None,
    ) -> None:
        self.cfg = config or AudioCueingConfig()
        self.bin_path = bin_path
        self.device_policy = (
            str(device_override).strip() if device_override else str(self.cfg.device_policy or "auto")
        )
        self.on_beat = on_beat
        self.on_state_change = on_state_change

        presets = tuple(float(v) for v in (self.cfg.bpm_presets or (80.0, 100.0, 120.0)))
        self._presets: Tuple[float, ...] = presets if presets else (80.0, 100.0, 120.0)
        self._bpm: float = float(self.cfg.bpm)
        self._preset_idx: int = self._find_preset_idx(self._bpm)
        self._enabled: bool = bool(self.cfg.enabled_on_start)
        self._volume: float = float(max(0.0, min(1.0, self.cfg.volume)))
        self._volume_step: float = float(max(0.01, min(0.5, self.cfg.volume_step)))

        self._lock = threading.Lock()
        self._proc: Optional[subprocess.Popen[str]] = None
        self._reader_thread: Optional[threading.Thread] = None
        self._ready_evt = threading.Event()
        self._rec_start_evt = threading.Event()
        self._rec_stop_evt = threading.Event()
        self._stop_evt = threading.Event()

        self._backend_ready: bool = False
        self._backend_error: str = ""
        self._device_name: str = ""
        self._device_uid: str = ""
        self._device_transport: str = ""
        self._device_matched_viture: bool = False
        self._device_mode: str = ""
        self._sample_rate: float = 48000.0
        self._output_latency_ms: float = 0.0
        self._beat_count: int = 0
        self._last_beat_mono_ns: int = 0
        self._last_beat_error_ms: float = 0.0
        self._last_rec_started: Optional[Dict[str, Any]] = None
        self._last_rec_stopped: Optional[Dict[str, Any]] = None

    def _find_preset_idx(self, bpm: float) -> int:
        for idx, p in enumerate(self._presets):
            if abs(float(p) - float(bpm)) <= 0.5:
                return idx
        return -1

    def start(self, timeout_s: float = 13.0) -> bool:
        with self._lock:
            if self._proc is not None and self._proc.poll() is None:
                return self._backend_ready
            exe = self.bin_path or find_audio_metronome_bin()
            if not exe or not Path(exe).is_file():
                self._backend_ready = False
                self._backend_error = "anda_audio_metronome_not_found"
                return False

            kw_csv = ",".join(self.cfg.prefer_device_keywords or ("viture", "luma"))
            cmd = [
                exe,
                "--device",
                self.device_policy,
                "--prefer-match",
                kw_csv,
                "--bpm",
                f"{self._bpm:.3f}",
                "--volume",
                f"{self._volume:.4f}",
                "--click-freq",
                f"{float(self.cfg.click_freq_hz):.2f}",
                "--click-ms",
                f"{float(self.cfg.click_duration_ms):.2f}",
                "--enabled",
                "1" if self._enabled else "0",
            ]
            self._ready_evt.clear()
            self._stop_evt.clear()
            self._backend_error = ""
            try:
                self._proc = subprocess.Popen(
                    cmd,
                    stdin=subprocess.PIPE,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    text=True,
                    bufsize=1,
                    start_new_session=True,
                )
            except OSError as exc:
                self._proc = None
                self._backend_ready = False
                self._backend_error = str(exc)
                return False

            self._reader_thread = threading.Thread(
                target=self._read_loop,
                name="anda-audio-reader",
                daemon=True,
            )
            self._reader_thread.start()

        ok = self._ready_evt.wait(timeout=timeout_s)
        with self._lock:
            if not ok and not self._backend_ready and not self._backend_error:
                self._backend_error = "audio_backend_ready_timeout"
            return bool(self._backend_ready)

    def _send_cmd(self, payload: Dict[str, Any]) -> bool:
        with self._lock:
            proc = self._proc
            if proc is None or proc.poll() is not None or proc.stdin is None:
                return False
            try:
                proc.stdin.write(json.dumps(payload, separators=(",", ":")) + "\n")
                proc.stdin.flush()
                return True
            except OSError:
                return False

    def _read_loop(self) -> None:
        proc = self._proc
        if proc is None or proc.stdout is None:
            return
        while not self._stop_evt.is_set():
            line = proc.stdout.readline()
            if not line:
                break
            line_s = line.strip()
            if not line_s:
                continue
            try:
                ev = json.loads(line_s)
            except Exception:
                continue
            kind = str(ev.get("event", ""))
            if kind == "ready":
                with self._lock:
                    self._backend_ready = True
                    self._device_name = str(ev.get("device_name", ""))
                    self._device_uid = str(ev.get("device_uid", ""))
                    self._device_transport = str(ev.get("device_transport", ""))
                    self._device_matched_viture = bool(ev.get("matched_viture", False))
                    self._device_mode = str(ev.get("mode", ""))
                    self._sample_rate = float(ev.get("sample_rate", 48000.0))
                    self._output_latency_ms = float(ev.get("output_latency_ms", 0.0))
                self._ready_evt.set()
            elif kind == "beat":
                with self._lock:
                    self._beat_count += 1
                    self._last_beat_mono_ns = int(ev.get("actual_output_mono_ns", 0))
                    self._last_beat_error_ms = float(ev.get("timing_error_ms", 0.0))
                if self.on_beat is not None:
                    try:
                        self.on_beat(ev)
                    except Exception:
                        pass
            elif kind == "record_started":
                with self._lock:
                    self._last_rec_started = ev
                self._rec_start_evt.set()
            elif kind == "record_stopped":
                with self._lock:
                    self._last_rec_stopped = ev
                self._rec_stop_evt.set()
            elif kind == "record_error":
                with self._lock:
                    self._last_rec_stopped = ev
                self._rec_start_evt.set()
                self._rec_stop_evt.set()

        # Process ended; check stderr if never became ready
        if not self._ready_evt.is_set():
            err_txt = ""
            if proc.stderr is not None:
                try:
                    err_txt = proc.stderr.read().strip()
                except Exception:
                    err_txt = ""
            with self._lock:
                self._backend_ready = False
                if err_txt:
                    self._backend_error = err_txt
                elif not self._backend_error:
                    self._backend_error = f"audio_process_exited_{proc.poll()}"
            self._ready_evt.set()
        self._rec_start_evt.set()
        self._rec_stop_evt.set()

    def set_enabled(self, enabled: bool) -> bool:
        en = bool(enabled)
        with self._lock:
            changed = (en != self._enabled)
            self._enabled = en
            bpm = self._bpm
            vol = self._volume
        self._send_cmd({"cmd": "set_enabled", "enabled": en})
        if changed and self.on_state_change is not None:
            self.on_state_change({"kind": "enabled", "enabled": en, "bpm": bpm, "volume": vol})
        return en

    def toggle_enabled(self) -> bool:
        with self._lock:
            nxt = not self._enabled
        return self.set_enabled(nxt)

    def set_bpm(self, bpm: float) -> float:
        val = round(float(max(30.0, min(240.0, bpm))), 1)
        with self._lock:
            changed = abs(val - self._bpm) > 1e-4
            self._bpm = val
            self._preset_idx = self._find_preset_idx(val)
            en = self._enabled
            vol = self._volume
        self._send_cmd({"cmd": "set_bpm", "bpm": val})
        if changed and self.on_state_change is not None:
            self.on_state_change({"kind": "bpm", "enabled": en, "bpm": val, "volume": vol})
        return val

    def set_bpm_preset_index(self, index: int) -> float:
        idx = int(index) % len(self._presets)
        with self._lock:
            self._preset_idx = idx
            val = float(self._presets[idx])
        return self.set_bpm(val)

    def cycle_bpm_preset(self) -> float:
        with self._lock:
            if self._preset_idx >= 0:
                nxt_idx = (self._preset_idx + 1) % len(self._presets)
            else:
                # Pick nearest preset greater than current, or wrap to 0
                nxt_idx = 0
                for idx, p in enumerate(self._presets):
                    if float(p) > self._bpm + 0.5:
                        nxt_idx = idx
                        break
        return self.set_bpm_preset_index(nxt_idx)

    def set_volume(self, volume: float) -> float:
        val = round(float(max(0.0, min(1.0, volume))), 2)
        with self._lock:
            changed = abs(val - self._volume) > 1e-4
            self._volume = val
            en = self._enabled
            bpm = self._bpm
        self._send_cmd({"cmd": "set_volume", "volume": val})
        if changed and self.on_state_change is not None:
            self.on_state_change({"kind": "volume", "enabled": en, "bpm": bpm, "volume": val})
        return val

    def adjust_volume(self, delta: float) -> float:
        with self._lock:
            cur = self._volume
        return self.set_volume(cur + float(delta))

    def start_audio_recording(self, wav_path: str | Path, timeout_s: float = 2.0) -> Optional[Dict[str, Any]]:
        p = Path(wav_path)
        p.parent.mkdir(parents=True, exist_ok=True)
        with self._lock:
            self._last_rec_started = None
            self._last_rec_stopped = None
        self._rec_start_evt.clear()
        self._rec_stop_evt.clear()
        if not self._send_cmd({"cmd": "record_start", "wav_path": str(p)}):
            return None
        self._rec_start_evt.wait(timeout=timeout_s)
        with self._lock:
            return dict(self._last_rec_started) if self._last_rec_started is not None else None

    def stop_audio_recording(self, timeout_s: float = 4.0) -> Optional[Dict[str, Any]]:
        if not self._send_cmd({"cmd": "record_stop"}):
            with self._lock:
                return dict(self._last_rec_stopped) if self._last_rec_stopped is not None else None
        self._rec_stop_evt.wait(timeout=timeout_s)
        with self._lock:
            return dict(self._last_rec_stopped) if self._last_rec_stopped is not None else None

    def get_status(
        self,
        visual_enabled: bool = True,
        estimated_cadence_spm: Optional[float] = None,
        extra_fields: Optional[Dict[str, Any]] = None,
    ) -> AudioCueStatus:
        extra = dict(extra_fields) if extra_fields else {}
        with self._lock:
            v_en = bool(visual_enabled)
            a_en = bool(self._enabled)
            return AudioCueStatus(
                visual_enabled=v_en,
                audio_enabled=a_en,
                modality=compute_assistance_modality(v_en, a_en),
                bpm=self._bpm,
                bpm_level=classify_bpm_level(self._bpm, self._presets),
                bpm_presets=self._presets,
                volume=self._volume,
                device_name=self._device_name,
                device_uid=self._device_uid,
                device_transport=self._device_transport,
                device_matched_viture=self._device_matched_viture,
                device_mode=self._device_mode,
                sample_rate=self._sample_rate,
                output_latency_ms=self._output_latency_ms,
                beat_count=self._beat_count,
                last_beat_mono_ns=self._last_beat_mono_ns,
                last_beat_error_ms=self._last_beat_error_ms,
                backend_ready=self._backend_ready,
                backend_error=self._backend_error,
                estimated_cadence_spm=estimated_cadence_spm,
                cue_mode=str(extra.get("cue_mode", self.cfg.cue_mode)),
                adaptive_state=str(extra.get("adaptive_state", "MANUAL")),
                baseline_cadence_spm=extra.get("baseline_cadence_spm"),
                cap_bpm=extra.get("cap_bpm"),
                target_bpm=extra.get("target_bpm"),
                nudge_pct=float(extra.get("nudge_pct", self.cfg.nudge_pct)),
                max_gain_pct=float(extra.get("max_gain_pct", self.cfg.max_gain_pct)),
                step_count=int(extra.get("step_count", 0)),
                cadence_confidence=float(extra.get("cadence_confidence", 0.0)),
                step_length_m=extra.get("step_length_m"),
                step_cv_pct=extra.get("step_cv_pct"),
                last_step_beat_async_ms=extra.get("last_step_beat_async_ms"),
                calibration_progress=float(extra.get("calibration_progress", 0.0)),
            )

    def close(self) -> None:
        self._stop_evt.set()
        with self._lock:
            proc = self._proc
        if proc is not None and proc.poll() is None:
            try:
                if proc.stdin is not None:
                    proc.stdin.write('{"cmd":"quit"}\n')
                    proc.stdin.flush()
            except OSError:
                pass
            try:
                proc.wait(timeout=2.5)
            except subprocess.TimeoutExpired:
                proc.terminate()
                try:
                    proc.wait(timeout=1.5)
                except subprocess.TimeoutExpired:
                    proc.kill()
        if self._reader_thread is not None and self._reader_thread.is_alive():
            self._reader_thread.join(timeout=1.5)
        with self._lock:
            self._proc = None
            self._backend_ready = False

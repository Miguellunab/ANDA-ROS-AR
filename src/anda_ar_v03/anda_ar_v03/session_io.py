"""Grabación y reproducción ligera de sesiones reales (pose 6DoF + IMU + RGB + eventos) para ANDA."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Dict, Iterator, List, Optional, Tuple

import cv2
import numpy as np


class SessionRecorder:
    """Guarda poses 6DoF, IMU, eventos y fotogramas JPEG originales en disco externo."""

    def __init__(self, out_dir: str | Path, meta: Optional[Dict[str, Any]] = None) -> None:
        self.root = Path(out_dir)
        self.rgb_dir = self.root / "rgb"
        self.rgb_dir.mkdir(parents=True, exist_ok=True)
        self._meta: Dict[str, Any] = dict(meta or {})
        self._poses_fp = (self.root / "poses.jsonl").open("w", encoding="utf-8")
        self._frames_fp = (self.root / "frames.jsonl").open("w", encoding="utf-8")
        self._events_fp = (self.root / "events.jsonl").open("w", encoding="utf-8")
        self._states_fp: Optional[Any] = None
        self._audio_events_fp: Optional[Any] = None
        self._frame_idx = 0
        self._pose_idx = 0
        self._event_idx = 0
        self._state_idx = 0
        self._audio_event_idx = 0
        self._metronome_beat_count = 0
        self._incident_count = 0

        self._first_pose_ns: Optional[int] = None
        self._last_pose_ns: Optional[int] = None
        self._last_frame_ns: Optional[int] = None
        self._pose_stable_count = 0
        self._pose_gaps_gt_50ms = 0
        self._frame_gaps_gt_200ms = 0
        self._non_monotonic_poses = 0
        self._non_monotonic_frames = 0
        self._tracking_loss_count = 0
        self._prev_pose_status: Optional[int] = None

        (self.root / "meta.json").write_text(
            json.dumps(self._meta, indent=2, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )

    def write_pose(self, pkt: Dict[str, Any]) -> None:
        self._poses_fp.write(json.dumps(pkt, separators=(",", ":")) + "\n")
        self._pose_idx += 1

        mono_ns = int(pkt.get("mono_ns", 0))
        status = int(pkt.get("status", 1))
        if status == 0:
            self._pose_stable_count += 1
        if self._prev_pose_status == 0 and status != 0:
            self._tracking_loss_count += 1
        self._prev_pose_status = status

        if self._first_pose_ns is None:
            self._first_pose_ns = mono_ns
        if self._last_pose_ns is not None:
            dt_ns = mono_ns - self._last_pose_ns
            if dt_ns < 0:
                self._non_monotonic_poses += 1
            elif dt_ns > 50_000_000:
                self._pose_gaps_gt_50ms += 1
        self._last_pose_ns = mono_ns

        if (self._pose_idx % 30) == 0:
            self._poses_fp.flush()

    def write_frame(
        self,
        jpeg_bytes: bytes,
        capture_mono_ns: int,
        sdk_ts_ns: int,
        seq: int,
        width: int,
        height: int,
    ) -> str:
        rel = f"rgb/frame_{self._frame_idx:06d}.jpg"
        (self.root / rel).write_bytes(jpeg_bytes)
        cap_ns = int(capture_mono_ns)
        rec = {
            "idx": self._frame_idx,
            "file": rel,
            "capture_mono_ns": cap_ns,
            "sdk_ts_ns": int(sdk_ts_ns),
            "seq": int(seq),
            "width": int(width),
            "height": int(height),
        }
        self._frames_fp.write(json.dumps(rec, separators=(",", ":")) + "\n")
        self._frames_fp.flush()
        self._frame_idx += 1

        if self._last_frame_ns is not None:
            dt_ns = cap_ns - self._last_frame_ns
            if dt_ns < 0:
                self._non_monotonic_frames += 1
            elif dt_ns > 200_000_000:
                self._frame_gaps_gt_200ms += 1
        self._last_frame_ns = cap_ns
        return rel

    def write_event(
        self,
        mono_ns: int,
        event_type: str,
        payload: Optional[Dict[str, Any]] = None,
    ) -> None:
        rec = {
            "idx": self._event_idx,
            "mono_ns": int(mono_ns),
            "type": str(event_type),
            "payload": payload or {},
        }
        self._events_fp.write(json.dumps(rec, separators=(",", ":")) + "\n")
        self._events_fp.flush()
        self._event_idx += 1
        if str(event_type) == "USER_INCIDENT_MARK":
            self._incident_count += 1

    def write_state(self, state_rec: Dict[str, Any]) -> None:
        if self._states_fp is None:
            self._states_fp = (self.root / "states.jsonl").open("w", encoding="utf-8")
        rec = {"idx": self._state_idx}
        rec.update(state_rec)
        self._states_fp.write(json.dumps(rec, separators=(",", ":")) + "\n")
        self._state_idx += 1
        if (self._state_idx % 30) == 0:
            self._states_fp.flush()

    def write_audio_event(self, event_rec: Dict[str, Any]) -> None:
        if self._audio_events_fp is None:
            self._audio_events_fp = (self.root / "audio_events.jsonl").open("w", encoding="utf-8")
        rec = {"idx": self._audio_event_idx}
        rec.update(event_rec)
        self._audio_events_fp.write(json.dumps(rec, separators=(",", ":")) + "\n")
        self._audio_events_fp.flush()
        self._audio_event_idx += 1
        if str(rec.get("type", "")) == "METRONOME_BEAT":
            self._metronome_beat_count += 1

    def update_meta(self, patch: Dict[str, Any]) -> None:
        self._meta.update(patch)
        (self.root / "meta.json").write_text(
            json.dumps(self._meta, indent=2, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )

    def close(self) -> Dict[str, Any]:
        self._poses_fp.flush()
        self._frames_fp.flush()
        self._events_fp.flush()
        if self._states_fp is not None:
            self._states_fp.flush()
            self._states_fp.close()
            self._states_fp = None
        if self._audio_events_fp is not None:
            self._audio_events_fp.flush()
            self._audio_events_fp.close()
            self._audio_events_fp = None
        self._poses_fp.close()
        self._frames_fp.close()
        self._events_fp.close()

        dur_s = 0.0
        if self._first_pose_ns is not None and self._last_pose_ns is not None and self._last_pose_ns > self._first_pose_ns:
            dur_s = (self._last_pose_ns - self._first_pose_ns) * 1e-9

        stable_pct = (100.0 * self._pose_stable_count / self._pose_idx) if self._pose_idx > 0 else 0.0
        summary = {
            "poses": self._pose_idx,
            "frames": self._frame_idx,
            "events": self._event_idx,
            "states": self._state_idx,
            "audio_events": self._audio_event_idx,
            "metronome_beats": self._metronome_beat_count,
            "incident_marks": self._incident_count,
            "duration_s": round(dur_s, 3),
            "pose_stable_count": self._pose_stable_count,
            "pose_stable_pct": round(stable_pct, 2),
            "pose_gaps_gt_50ms": self._pose_gaps_gt_50ms,
            "frame_gaps_gt_200ms": self._frame_gaps_gt_200ms,
            "non_monotonic_poses": self._non_monotonic_poses,
            "non_monotonic_frames": self._non_monotonic_frames,
            "tracking_loss_count": self._tracking_loss_count,
        }
        self._meta["recording_summary"] = summary
        (self.root / "meta.json").write_text(
            json.dumps(self._meta, indent=2, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )
        return summary


class SessionPlayer:
    """Itera eventos de pose, RGB y control en orden cronológico monotónico para replay offline."""

    def __init__(self, session_dir: str | Path) -> None:
        self.root = Path(session_dir)
        if not self.root.is_dir():
            raise FileNotFoundError(f"Sesión no encontrada: {self.root}")

        meta_path = self.root / "meta.json"
        self.meta: Dict[str, Any] = json.loads(meta_path.read_text(encoding="utf-8")) if meta_path.is_file() else {}

        self.poses: List[Dict[str, Any]] = []
        poses_path = self.root / "poses.jsonl"
        if poses_path.is_file():
            for line in poses_path.read_text(encoding="utf-8").splitlines():
                if line.strip():
                    self.poses.append(json.loads(line))

        self.frames: List[Dict[str, Any]] = []
        frames_path = self.root / "frames.jsonl"
        if frames_path.is_file():
            for line in frames_path.read_text(encoding="utf-8").splitlines():
                if line.strip():
                    self.frames.append(json.loads(line))

        self.events: List[Dict[str, Any]] = []
        events_path = self.root / "events.jsonl"
        if events_path.is_file():
            for line in events_path.read_text(encoding="utf-8").splitlines():
                if line.strip():
                    self.events.append(json.loads(line))

        self.states: List[Dict[str, Any]] = []
        states_path = self.root / "states.jsonl"
        if states_path.is_file():
            for line in states_path.read_text(encoding="utf-8").splitlines():
                if line.strip():
                    self.states.append(json.loads(line))

        self.audio_events: List[Dict[str, Any]] = []
        audio_events_path = self.root / "audio_events.jsonl"
        if audio_events_path.is_file():
            for line in audio_events_path.read_text(encoding="utf-8").splitlines():
                if line.strip():
                    self.audio_events.append(json.loads(line))

    def iter_events(self) -> Iterator[Tuple[str, int, Dict[str, Any]]]:
        """Genera ('pose'|'frame'|'event', mono_ns, payload) ordenados por tiempo monotónico."""
        pi, fi, ei = 0, 0, 0
        np_len, nf_len, ne_len = len(self.poses), len(self.frames), len(self.events)
        while pi < np_len or fi < nf_len or ei < ne_len:
            cands: List[Tuple[int, int, str]] = []
            if pi < np_len:
                cands.append((int(self.poses[pi].get("mono_ns", 0)), 0, "pose"))
            if fi < nf_len:
                cands.append((int(self.frames[fi].get("capture_mono_ns", 0)), 1, "frame"))
            if ei < ne_len:
                cands.append((int(self.events[ei].get("mono_ns", 0)), 2, "event"))
            cands.sort(key=lambda x: (x[0], x[1]))
            ts_ns, _, kind = cands[0]
            if kind == "pose":
                yield ("pose", ts_ns, self.poses[pi])
                pi += 1
            elif kind == "frame":
                yield ("frame", ts_ns, self.frames[fi])
                fi += 1
            else:
                yield ("event", ts_ns, self.events[ei])
                ei += 1

    def load_frame_bgr(self, frame_rec: Dict[str, Any]) -> Optional[np.ndarray]:
        img_path = self.root / str(frame_rec["file"])
        if not img_path.is_file():
            return None
        return cv2.imread(str(img_path), cv2.IMREAD_COLOR)

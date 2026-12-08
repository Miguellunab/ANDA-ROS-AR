"""Grabación y reproducción ligera de sesiones reales (pose 6DoF + IMU + RGB) para ANDA V0.3.0."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Dict, Iterator, List, Optional, Tuple

import cv2
import numpy as np


class SessionRecorder:
    """Guarda poses 6DoF, IMU y fotogramas JPEG originales en disco externo sin recodificar."""

    def __init__(self, out_dir: str | Path, meta: Optional[Dict[str, Any]] = None) -> None:
        self.root = Path(out_dir)
        self.rgb_dir = self.root / "rgb"
        self.rgb_dir.mkdir(parents=True, exist_ok=True)
        self._poses_fp = (self.root / "poses.jsonl").open("w", encoding="utf-8")
        self._frames_fp = (self.root / "frames.jsonl").open("w", encoding="utf-8")
        self._frame_idx = 0
        self._pose_idx = 0
        (self.root / "meta.json").write_text(
            json.dumps(meta or {}, indent=2, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )

    def write_pose(self, pkt: Dict[str, Any]) -> None:
        self._poses_fp.write(json.dumps(pkt, separators=(",", ":")) + "\n")
        self._pose_idx += 1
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
        rec = {
            "idx": self._frame_idx,
            "file": rel,
            "capture_mono_ns": int(capture_mono_ns),
            "sdk_ts_ns": int(sdk_ts_ns),
            "seq": int(seq),
            "width": int(width),
            "height": int(height),
        }
        self._frames_fp.write(json.dumps(rec, separators=(",", ":")) + "\n")
        self._frames_fp.flush()
        self._frame_idx += 1
        return rel

    def close(self) -> Dict[str, int]:
        self._poses_fp.flush()
        self._frames_fp.flush()
        self._poses_fp.close()
        self._frames_fp.close()
        return {"poses": self._pose_idx, "frames": self._frame_idx}


class SessionPlayer:
    """Itera eventos de pose y RGB en orden cronológico monotónico para replay offline."""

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

    def iter_events(self) -> Iterator[Tuple[str, int, Dict[str, Any]]]:
        """Genera ('pose'|'frame', mono_ns, payload) ordenados por tiempo monotónico."""
        pi, fi = 0, 0
        np_len, nf_len = len(self.poses), len(self.frames)
        while pi < np_len or fi < nf_len:
            p_ns = int(self.poses[pi].get("mono_ns", 0)) if pi < np_len else None
            f_ns = int(self.frames[fi].get("capture_mono_ns", 0)) if fi < nf_len else None
            if p_ns is not None and (f_ns is None or p_ns <= f_ns):
                yield ("pose", p_ns, self.poses[pi])
                pi += 1
            else:
                assert f_ns is not None
                yield ("frame", f_ns, self.frames[fi])
                fi += 1

    def load_frame_bgr(self, frame_rec: Dict[str, Any]) -> Optional[np.ndarray]:
        img_path = self.root / str(frame_rec["file"])
        if not img_path.is_file():
            return None
        return cv2.imread(str(img_path), cv2.IMREAD_COLOR)

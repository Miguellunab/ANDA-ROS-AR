"""Read-only SQLite loader for ANDA multisensor recordings (`anda-multisensor/1`)."""

from __future__ import annotations

import contextlib
from dataclasses import dataclass
import math
from pathlib import Path
import sqlite3
import sys
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT / "src" / "anda_ar_v03") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src" / "anda_ar_v03"))

from anda_ar_v03.pose_buffer import (  # noqa: E402
    gl_pose_to_ros,
    head_forward_xy_from_quat,
    ros_quat_to_ypr_deg,
)

DEFAULT_DATASET_ROOT = Path("/Volumes/HumanDev/ANDA/ANDA-Dataset")
DEFAULT_RESULTS_ROOT = Path("/Volumes/HumanDev/ANDA/Results/Multisensor-Benchmark")

SESSIONS = (
    "P01_B01_Cabeza_Estatica",
    "P01_B02_Caminata_Frente",
    "P01_B03_Caminata_Abajo",
    "P01_B04_Caminata_Natural",
)

STREAM_RGB = 1
STREAM_STEREO = 2
STREAM_IMU = 3
STREAM_POSE_VIO = 4
STREAM_POSE_CURRENT = 5
STREAM_POSE_PREDICTED = 6
STREAM_VSYNC = 7
STREAM_DEVICE_STATE = 8

STREAM_NAMES = {
    STREAM_RGB: "rgb",
    STREAM_STEREO: "stereo",
    STREAM_IMU: "imu",
    STREAM_POSE_VIO: "pose_vio",
    STREAM_POSE_CURRENT: "pose_current",
    STREAM_POSE_PREDICTED: "pose_predicted",
    STREAM_VSYNC: "vsync",
    STREAM_DEVICE_STATE: "device_state",
}


@dataclass(frozen=True)
class ImuData:
    sequence: np.ndarray  # (N,) int64
    host_ns: np.ndarray   # (N,) int64
    t_s: np.ndarray       # (N,) float64
    sdk_time: np.ndarray  # (N,) float64 (seconds)
    acc: np.ndarray       # (N, 3) float64 [ax, ay, az] in m/s^2
    gyr: np.ndarray       # (N, 3) float64 [gx, gy, gz] in rad/s


@dataclass(frozen=True)
class PoseStreamData:
    stream_id: int
    sequence: np.ndarray      # (N,) int64
    host_ns: np.ndarray       # (N,) int64
    t_s: np.ndarray           # (N,) float64
    query_end_ns: np.ndarray  # (N,) int64
    result: np.ndarray        # (N,) int32
    status: np.ndarray        # (N,) int32 (-1 if unavailable)
    pose_gl: np.ndarray       # (N, 7) float64 [px,py,pz,qw,qx,qy,qz]
    pos_ros: np.ndarray       # (N, 3) float64 [x_fwd, y_left, z_up]
    quat_ros: np.ndarray      # (N, 4) float64 [x, y, z, w]
    ypr_deg: np.ndarray       # (N, 3) float64 [yaw, pitch, roll]
    head_fwd_xy: np.ndarray   # (N, 2) float64


@dataclass(frozen=True)
class VioPoseData:
    sequence: np.ndarray  # (N,) int64
    host_ns: np.ndarray   # (N,) int64
    t_s: np.ndarray       # (N,) float64
    sdk_time: np.ndarray  # (N,) float64
    raw7: np.ndarray      # (N, 7) float64 (NOT pos+quat in SDK 2.4.3!)


@dataclass(frozen=True)
class VsyncData:
    sequence: np.ndarray
    host_ns: np.ndarray
    t_s: np.ndarray
    sdk_time: np.ndarray


@dataclass(frozen=True)
class RgbMeta:
    sequence: int
    host_ns: int
    t_s: float
    sdk_ns: Optional[int]
    sdk_sequence: Optional[int]
    width: int
    height: int
    byte_len: int


@dataclass(frozen=True)
class StereoMeta:
    sequence: int
    host_ns: int
    t_s: float
    sdk_time: Optional[float]
    width: int
    height: int
    mask: int


class MultisensorSession:
    """Strictly read-only reader for ANDA `session.sqlite3` multisensor captures."""

    def __init__(self, session_path: str | Path, *, live: bool = False) -> None:
        p = Path(session_path)
        if p.is_dir():
            p = p / "session.sqlite3"
        if not p.is_file():
            raise FileNotFoundError(f"SQLite session not found: {p}")
        self.db_path = p.resolve()
        self.session_dir = self.db_path.parent
        self.name = self.session_dir.name
        self._conn = sqlite3.connect(
            f"{self.db_path.as_uri()}?mode=ro",
            uri=True,
            isolation_level=None,
            timeout=1.0,
        )
        self._conn.row_factory = sqlite3.Row
        self._conn.execute("PRAGMA busy_timeout=1000")
        self._conn.execute("PRAGMA query_only=ON")
        self._conn.execute("PRAGMA temp_store=MEMORY")

        version = int(self._fetchone("PRAGMA user_version")[0])
        if version != 1:
            self.close()
            raise ValueError(f"Unsupported user_version={version} in {self.db_path}")

        self.metadata: Dict[str, str] = {
            str(r["key"]): str(r["value"])
            for r in self._fetchall("SELECT key, value FROM metadata")
        }
        if self.metadata.get("format") != "anda-multisensor":
            self.close()
            raise ValueError(f"Invalid format={self.metadata.get('format')} in {self.db_path}")

        self.counts: Dict[str, Dict[str, int]] = {}
        for r in self._fetchall("SELECT * FROM counts"):
            sname = STREAM_NAMES.get(int(r["stream"]), str(r["stream"]))
            self.counts[sname] = {
                "received": int(r["received"]),
                "written": int(r["written"]),
                "invalid": int(r["invalid"]),
                "queue_dropped": int(r["queue_dropped"]),
            }

        if live:
            self.start_host_ns = int(self.metadata.get("start_host_ns",
                                     self.metadata.get("start_anchor_monotonic_after_ns", 0)))
            self.end_host_ns = int(self.metadata.get("end_host_ns", self.start_host_ns))
        else:
            self.start_host_ns = int(self.metadata["start_host_ns"])
            self.end_host_ns = int(self.metadata["end_host_ns"])
        self.duration_s = (self.end_host_ns - self.start_host_ns) * 1e-9

    def _fetchone(self, query: str, params: Tuple[object, ...] = ()) -> Optional[sqlite3.Row]:
        with contextlib.closing(self._conn.execute(query, params)) as cur:
            return cur.fetchone()

    def _fetchall(self, query: str, params: Tuple[object, ...] = ()) -> List[sqlite3.Row]:
        with contextlib.closing(self._conn.execute(query, params)) as cur:
            return cur.fetchall()

    def close(self) -> None:
        if getattr(self, "_conn", None) is not None:
            with contextlib.suppress(Exception):
                self._conn.close()
            self._conn = None  # type: ignore[assignment]

    def __enter__(self) -> "MultisensorSession":
        return self

    def __exit__(self, *_: object) -> None:
        self.close()

    def load_imu(self) -> ImuData:
        rows = self._conn.execute(
            "SELECT sequence, host_ns, sdk_time, payload FROM events WHERE stream=? ORDER BY sequence",
            (STREAM_IMU,),
        ).fetchall()
        n = len(rows)
        if n == 0:
            empty_i = np.zeros(0, dtype=np.int64)
            empty_f = np.zeros(0, dtype=np.float64)
            return ImuData(empty_i, empty_i, empty_f, empty_f, np.zeros((0, 3)), np.zeros((0, 3)))
        seq = np.array([r[0] for r in rows], dtype=np.int64)
        hns = np.array([r[1] for r in rows], dtype=np.int64)
        sdk_t = np.array([np.nan if r[2] is None else float(r[2]) for r in rows], dtype=np.float64)
        buf = b"".join(bytes(r[3]) for r in rows)
        arr = np.frombuffer(buf, dtype=np.float32).reshape(n, 6).astype(np.float64)
        t_s = (hns - self.start_host_ns) * 1e-9
        return ImuData(seq, hns, t_s, sdk_t, arr[:, :3].copy(), arr[:, 3:].copy())

    def load_pose_stream(self, stream_id: int) -> PoseStreamData:
        if stream_id not in (STREAM_POSE_CURRENT, STREAM_POSE_PREDICTED):
            raise ValueError(f"Expected stream 5 or 6, got {stream_id}")
        rows = self._conn.execute(
            "SELECT sequence, host_ns, query_end_ns, result, status, payload "
            "FROM events WHERE stream=? ORDER BY sequence",
            (stream_id,),
        ).fetchall()
        n = len(rows)
        seq = np.empty(n, dtype=np.int64)
        hns = np.empty(n, dtype=np.int64)
        qend = np.empty(n, dtype=np.int64)
        res = np.empty(n, dtype=np.int32)
        stat = np.empty(n, dtype=np.int32)
        pose_gl = np.full((n, 7), np.nan, dtype=np.float64)
        pos_ros = np.full((n, 3), np.nan, dtype=np.float64)
        quat_ros = np.full((n, 4), np.nan, dtype=np.float64)
        ypr_deg = np.full((n, 3), np.nan, dtype=np.float64)
        head_fwd = np.full((n, 2), np.nan, dtype=np.float64)

        for i, r in enumerate(rows):
            seq[i] = int(r[0])
            hns[i] = int(r[1])
            qend[i] = int(r[2]) if r[2] is not None else int(r[1])
            res[i] = int(r[3]) if r[3] is not None else -1
            stat[i] = int(r[4]) if r[4] is not None else -1
            pl = r[5]
            if pl is not None and len(pl) == 28:
                p7 = np.frombuffer(pl, dtype=np.float32).astype(np.float64)
                pose_gl[i] = p7
                pr, qr = gl_pose_to_ros(p7)
                pos_ros[i] = pr
                quat_ros[i] = qr
                ypr_deg[i] = ros_quat_to_ypr_deg(qr)
                head_fwd[i] = head_forward_xy_from_quat(qr)

        t_s = (hns - self.start_host_ns) * 1e-9
        return PoseStreamData(
            stream_id=stream_id,
            sequence=seq,
            host_ns=hns,
            t_s=t_s,
            query_end_ns=qend,
            result=res,
            status=stat,
            pose_gl=pose_gl,
            pos_ros=pos_ros,
            quat_ros=quat_ros,
            ypr_deg=ypr_deg,
            head_fwd_xy=head_fwd,
        )

    def load_pose_vio(self) -> VioPoseData:
        rows = self._conn.execute(
            "SELECT sequence, host_ns, sdk_time, payload FROM events WHERE stream=? ORDER BY sequence",
            (STREAM_POSE_VIO,),
        ).fetchall()
        n = len(rows)
        if n == 0:
            empty_i = np.zeros(0, dtype=np.int64)
            empty_f = np.zeros(0, dtype=np.float64)
            return VioPoseData(empty_i, empty_i, empty_f, empty_f, np.zeros((0, 7)))
        seq = np.array([r[0] for r in rows], dtype=np.int64)
        hns = np.array([r[1] for r in rows], dtype=np.int64)
        sdk_t = np.array([np.nan if r[2] is None else float(r[2]) for r in rows], dtype=np.float64)
        buf = b"".join(bytes(r[3]) for r in rows)
        raw7 = np.frombuffer(buf, dtype=np.float32).reshape(n, 7).astype(np.float64)
        t_s = (hns - self.start_host_ns) * 1e-9
        return VioPoseData(seq, hns, t_s, sdk_t, raw7)

    def load_vsync(self) -> VsyncData:
        rows = self._conn.execute(
            "SELECT sequence, host_ns, sdk_time FROM events WHERE stream=? ORDER BY sequence",
            (STREAM_VSYNC,),
        ).fetchall()
        seq = np.array([r[0] for r in rows], dtype=np.int64)
        hns = np.array([r[1] for r in rows], dtype=np.int64)
        sdk_t = np.array([np.nan if r[2] is None else float(r[2]) for r in rows], dtype=np.float64)
        t_s = (hns - self.start_host_ns) * 1e-9
        return VsyncData(seq, hns, t_s, sdk_t)

    def load_rgb_index(self) -> List[RgbMeta]:
        rows = self._conn.execute(
            "SELECT sequence, host_ns, sdk_ns, sdk_sequence, width, height, length(payload) "
            "FROM events WHERE stream=? ORDER BY sequence",
            (STREAM_RGB,),
        ).fetchall()
        out: List[RgbMeta] = []
        for r in rows:
            hns = int(r[1])
            out.append(
                RgbMeta(
                    sequence=int(r[0]),
                    host_ns=hns,
                    t_s=(hns - self.start_host_ns) * 1e-9,
                    sdk_ns=int(r[2]) if r[2] is not None else None,
                    sdk_sequence=int(r[3]) if r[3] is not None else None,
                    width=int(r[4]),
                    height=int(r[5]),
                    byte_len=int(r[6]),
                )
            )
        return out

    def latest_calibration_frames(self, after, cutoff_ns=None, *, cameras=("left0", "right0", "rgb")):
        """Newest first-pair callback and a fresh nearby RGB frame, by host receipt."""
        cutoff = 2**63 - 1 if cutoff_ns is None else cutoff_ns

        def latest(stream):
            if cutoff_ns is not None:
                return recent(stream, max(0, cutoff-500_000_000), cutoff)
            return self._fetchone(
                "SELECT sequence, host_ns, sdk_time, sdk_ns, sdk_sequence FROM events "
                "WHERE stream=? AND sequence>? ORDER BY sequence DESC LIMIT 1",
                (stream, after.get(stream, -1)),
            )

        def recent(stream, lower, upper):
            return self._fetchone(
                "SELECT sequence, host_ns, sdk_time, sdk_ns, sdk_sequence FROM events "
                "WHERE stream=? AND host_ns BETWEEN ? AND ? AND sequence>? "
                "ORDER BY host_ns DESC LIMIT 1",
                (stream, lower, upper, after.get(stream, -1)),
            )

        stereo = latest(STREAM_STEREO) if "left0" in cameras or "right0" in cameras else None
        rgb = None
        if stereo and "rgb" in cameras:
            center = stereo["host_ns"]
            gap = 100_000_000
            if cutoff_ns is None:
                candidates = self._fetchall(
                    "SELECT sequence, host_ns, sdk_time, sdk_ns, sdk_sequence FROM events "
                    "WHERE stream=? AND sequence>? ORDER BY sequence DESC LIMIT 12",
                    (STREAM_RGB, after.get(STREAM_RGB, -1)),
                )
                rgb = min(
                    (row for row in candidates if abs(row["host_ns"] - center) <= gap),
                    key=lambda row: abs(row["host_ns"] - center),
                    default=None,
                )
                if candidates and rgb is None:
                    after[STREAM_RGB] = max(after.get(STREAM_RGB, -1), candidates[0]["sequence"])
            else:
                before = recent(STREAM_RGB, max(0, center - gap), center)
                following = self._fetchone(
                    "SELECT sequence, host_ns, sdk_time, sdk_ns, sdk_sequence FROM events "
                    "WHERE stream=? AND host_ns BETWEEN ? AND ? AND sequence>? "
                    "ORDER BY host_ns LIMIT 1",
                    (STREAM_RGB, center, min(center + gap, cutoff), after.get(STREAM_RGB, -1)),
                )
                rgb = min(
                    (row for row in (before, following) if row is not None),
                    key=lambda row: abs(row["host_ns"] - center),
                    default=None,
                )
        if rgb is None and "rgb" in cameras:
            rgb = latest(STREAM_RGB)
        frames = {}
        if stereo is not None:
            planes = self.decode_stereo(stereo["sequence"], cameras=cameras)
            for name in ("left0", "right0"):
                if planes[name] is not None:
                    frames[name] = (planes[name], dict(stereo))
        if rgb is not None:
            image = self.decode_rgb(rgb["sequence"])
            if image is not None:
                frames["rgb"] = (image, dict(rgb))
        for stream, row in ((STREAM_RGB, rgb), (STREAM_STEREO, stereo)):
            if row is not None:
                after[stream] = row["sequence"]
        return frames

    def decode_rgb(self, sequence: int) -> Optional[np.ndarray]:
        row = self._fetchone(
            "SELECT payload FROM events WHERE stream=? AND sequence=?",
            (STREAM_RGB, int(sequence)),
        )
        if row is None or row[0] is None:
            return None
        arr = np.frombuffer(row[0], dtype=np.uint8)
        img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
        return img

    def load_stereo_index(self) -> List[StereoMeta]:
        rows = self._conn.execute(
            "SELECT sequence, host_ns, sdk_time, width, height, mask "
            "FROM events WHERE stream=? ORDER BY sequence",
            (STREAM_STEREO,),
        ).fetchall()
        out: List[StereoMeta] = []
        for r in rows:
            hns = int(r[1])
            out.append(
                StereoMeta(
                    sequence=int(r[0]),
                    host_ns=hns,
                    t_s=(hns - self.start_host_ns) * 1e-9,
                    sdk_time=float(r[2]) if r[2] is not None else None,
                    width=int(r[3]),
                    height=int(r[4]),
                    mask=int(r[5]),
                )
            )
        return out

    def decode_stereo(self, sequence: int, *, cameras=None) -> Dict[str, Optional[np.ndarray]]:
        row = self._fetchone(
            "SELECT width, height, mask, payload FROM events WHERE stream=? AND sequence=?",
            (STREAM_STEREO, int(sequence)),
        )
        if row is None:
            return {"left0": None, "right0": None, "left1": None, "right1": None}
        w, h, mask, blob = int(row[0]), int(row[1]), int(row[2]), bytes(row[3])
        plane_size = w * h
        names = ("left0", "right0", "left1", "right1")
        out: Dict[str, Optional[np.ndarray]] = {}
        offset = 0
        for bit, name in enumerate(names):
            out[name] = None
            if mask & (1 << bit):
                if cameras is None or name in cameras:
                    plane = np.frombuffer(blob, dtype=np.uint8, count=plane_size, offset=offset).reshape(h, w)
                    out[name] = plane.copy() if cameras is None else plane
                offset += plane_size
        return out

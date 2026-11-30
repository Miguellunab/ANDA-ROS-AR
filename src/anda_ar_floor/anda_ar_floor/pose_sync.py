"""Sincronización temporal e interpolación SE(3) entre pose 6DoF y máscaras semánticas."""

from __future__ import annotations

from bisect import bisect_left
from dataclasses import dataclass
import math
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np


def quat_xyzw_to_rotmat(q: Sequence[float]) -> np.ndarray:
    """Convierte cuaternión [x, y, z, w] a matriz de rotación 3x3 en SO(3)."""
    q_arr = np.asarray(q, dtype=np.float64)
    norm = float(np.linalg.norm(q_arr))
    if norm <= 1e-12:
        raise ValueError("Cuaternión nulo no puede normalizarse.")
    x, y, z, w = q_arr / norm
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    return np.array(
        [
            [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
            [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
            [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
        ],
        dtype=np.float64,
    )


def rotmat_to_quat_xyzw(R: np.ndarray) -> np.ndarray:
    """Convierte una matriz de rotación 3x3 en SO(3) a cuaternión unitario [x, y, z, w]."""
    m = np.asarray(R, dtype=np.float64)
    trace = float(m[0, 0] + m[1, 1] + m[2, 2])
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        qw = 0.25 * s
        qx = (m[2, 1] - m[1, 2]) / s
        qy = (m[0, 2] - m[2, 0]) / s
        qz = (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        qw = (m[2, 1] - m[1, 2]) / s
        qx = 0.25 * s
        qy = (m[0, 1] + m[1, 0]) / s
        qz = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        qw = (m[0, 2] - m[2, 0]) / s
        qx = (m[0, 1] + m[1, 0]) / s
        qy = 0.25 * s
        qz = (m[1, 2] + m[2, 1]) / s
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
        qw = (m[1, 0] - m[0, 1]) / s
        qx = (m[0, 2] + m[2, 0]) / s
        qy = (m[1, 2] + m[2, 1]) / s
        qz = 0.25 * s
    q = np.array([qx, qy, qz, qw], dtype=np.float64)
    return q / float(np.linalg.norm(q))


def pose_to_se3(pos_xyz: Sequence[float], quat_xyzw: Sequence[float]) -> np.ndarray:
    """Construye una matriz homogénea SE(3) 4x4 desde traslación y cuaternión [x, y, z, w]."""
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = quat_xyzw_to_rotmat(quat_xyzw)
    T[:3, 3] = np.asarray(pos_xyz, dtype=np.float64).reshape(3)
    return T


def slerp_quat_xyzw(q0: Sequence[float], q1: Sequence[float], alpha: float) -> np.ndarray:
    """Interpolación esférica (SLERP) de camino más corto entre cuaterniones [x, y, z, w]."""
    a = np.asarray(q0, dtype=np.float64)
    b = np.asarray(q1, dtype=np.float64)
    a = a / float(np.linalg.norm(a))
    b = b / float(np.linalg.norm(b))

    dot = float(np.dot(a, b))
    if dot < 0.0:
        b = -b
        dot = -dot

    t = float(np.clip(alpha, 0.0, 1.0))
    if dot > 0.9995:
        res = a + t * (b - a)
        return res / float(np.linalg.norm(res))

    theta_0 = math.acos(min(1.0, max(-1.0, dot)))
    sin_theta_0 = math.sin(theta_0)
    theta = theta_0 * t
    s0 = math.sin(theta_0 - theta) / sin_theta_0
    s1 = math.sin(theta) / sin_theta_0
    res = s0 * a + s1 * b
    return res / float(np.linalg.norm(res))


def interpolate_se3(T0: np.ndarray, T1: np.ndarray, alpha: float) -> np.ndarray:
    """Interpola linealmente en traslación y con SLERP en rotación entre dos poses SE(3)."""
    t = float(np.clip(alpha, 0.0, 1.0))
    q0 = rotmat_to_quat_xyzw(T0[:3, :3])
    q1 = rotmat_to_quat_xyzw(T1[:3, :3])
    q_interp = slerp_quat_xyzw(q0, q1, t)

    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = quat_xyzw_to_rotmat(q_interp)
    T[:3, 3] = (1.0 - t) * T0[:3, 3] + t * T1[:3, 3]
    return T


@dataclass(frozen=True)
class PoseSample:
    """Muestra de pose 6DoF en mundo asociada a un sello temporal exacto."""

    stamp_ns: int
    arrival_mono: float
    T_world_cam: np.ndarray
    frame_id: str


@dataclass(frozen=True)
class SyncLookupResult:
    """Resultado de emparejamiento temporal entre máscara semántica y pose 6DoF."""

    matched: bool
    mode: str
    reason: str
    T_world_cam: Optional[np.ndarray]
    frame_id: str
    sync_error_ms: Optional[float]
    mask_lag_ms: Optional[float]


class PoseSyncBuffer:
    """Buffer temporal acotado para sincronizar poses 6DoF con máscaras retrasadas."""

    def __init__(self, max_entries: int = 120) -> None:
        self.max_entries = max(4, int(max_entries))
        self._stamps: List[int] = []
        self._samples: Dict[int, PoseSample] = {}
        self.tracking_valid: bool = False
        self.tracking_reason: str = "waiting_pose"
        self.last_pose_mono: Optional[float] = None
        self.latest_sample: Optional[PoseSample] = None

    def __len__(self) -> int:
        return len(self._stamps)

    def clear(self) -> None:
        """Limpia el historial de poses y reinicia el estado de seguimiento."""
        self._stamps.clear()
        self._samples.clear()
        self.tracking_valid = False
        self.tracking_reason = "waiting_pose"
        self.last_pose_mono = None
        self.latest_sample = None

    def add_pose(
        self,
        stamp_ns: int,
        arrival_mono: float,
        T_world_cam: np.ndarray,
        frame_id: str,
    ) -> None:
        """Inserta una pose válida manteniendo orden cronológico y tamaño máximo."""
        sample = PoseSample(
            stamp_ns=int(stamp_ns),
            arrival_mono=float(arrival_mono),
            T_world_cam=np.asarray(T_world_cam, dtype=np.float64).copy(),
            frame_id=str(frame_id),
        )
        if sample.stamp_ns not in self._samples:
            idx = bisect_left(self._stamps, sample.stamp_ns)
            self._stamps.insert(idx, sample.stamp_ns)
        self._samples[sample.stamp_ns] = sample

        while len(self._stamps) > self.max_entries:
            oldest = self._stamps.pop(0)
            self._samples.pop(oldest, None)

        self.tracking_valid = True
        self.tracking_reason = "ok"
        self.last_pose_mono = sample.arrival_mono
        self.latest_sample = self._samples[self._stamps[-1]]

    def mark_tracking_lost(self, reason: str = "tracking_lost") -> None:
        """Marca el seguimiento en vivo como inválido sin borrar poses históricas ya válidas."""
        self.tracking_valid = False
        self.tracking_reason = reason

    def get_live_pose(
        self,
        now_mono: float,
        pose_timeout_ms: float,
    ) -> Tuple[bool, str, Optional[PoseSample]]:
        """Devuelve la pose más reciente solo si el seguimiento sigue vigente."""
        if not self.tracking_valid or self.last_pose_mono is None or self.latest_sample is None:
            return False, self.tracking_reason, None

        age_ms = (float(now_mono) - self.last_pose_mono) * 1000.0
        if age_ms > float(pose_timeout_ms):
            self.tracking_valid = False
            self.tracking_reason = "pose_timeout"
            return False, self.tracking_reason, None

        return True, "ok", self.latest_sample

    def latest_stamp_ns(self) -> Optional[int]:
        """Devuelve el sello más reciente en nanosegundos si existe."""
        return self._stamps[-1] if self._stamps else None

    def lookup(
        self,
        target_stamp_ns: int,
        max_sync_diff_ms: float = 20.0,
        max_interp_gap_ms: float = 50.0,
        max_mask_lag_ms: float = 600.0,
    ) -> SyncLookupResult:
        """Busca la pose sincronizada para `target_stamp_ns` sin extrapolar poses obsoletas."""
        if not self._stamps:
            return SyncLookupResult(False, "rejected", "no_pose_history", None, "", None, None)

        target = int(target_stamp_ns)
        latest_ns = self._stamps[-1]
        mask_lag_ms = (latest_ns - target) * 1e-6

        if mask_lag_ms > float(max_mask_lag_ms):
            return SyncLookupResult(False, "rejected", "stale_mask", None, "", None, mask_lag_ms)

        exact = self._samples.get(target)
        if exact is not None:
            return SyncLookupResult(
                True, "exact", "ok", exact.T_world_cam, exact.frame_id, 0.0, mask_lag_ms
            )

        idx = bisect_left(self._stamps, target)

        if 0 < idx < len(self._stamps):
            s0 = self._samples[self._stamps[idx - 1]]
            s1 = self._samples[self._stamps[idx]]
            gap_ms = (s1.stamp_ns - s0.stamp_ns) * 1e-6
            err0_ms = (target - s0.stamp_ns) * 1e-6
            err1_ms = (s1.stamp_ns - target) * 1e-6
            min_err_ms = min(err0_ms, err1_ms)

            if (
                s0.frame_id == s1.frame_id
                and gap_ms <= float(max_interp_gap_ms)
                and min_err_ms <= float(max_sync_diff_ms)
            ):
                alpha = (target - s0.stamp_ns) / float(s1.stamp_ns - s0.stamp_ns)
                T_interp = interpolate_se3(s0.T_world_cam, s1.T_world_cam, alpha)
                return SyncLookupResult(
                    True,
                    "interpolated",
                    "ok",
                    T_interp,
                    s0.frame_id,
                    min_err_ms,
                    mask_lag_ms,
                )

            if min_err_ms <= float(max_sync_diff_ms):
                chosen = s0 if err0_ms <= err1_ms else s1
                return SyncLookupResult(
                    True,
                    "nearest",
                    "ok",
                    chosen.T_world_cam,
                    chosen.frame_id,
                    min_err_ms,
                    mask_lag_ms,
                )

            return SyncLookupResult(False, "rejected", "no_synced_pose", None, "", min_err_ms, mask_lag_ms)

        neighbor = self._samples[self._stamps[0]] if idx == 0 else self._samples[self._stamps[-1]]
        err_ms = abs(target - neighbor.stamp_ns) * 1e-6
        if err_ms <= float(max_sync_diff_ms):
            return SyncLookupResult(
                True,
                "nearest",
                "ok",
                neighbor.T_world_cam,
                neighbor.frame_id,
                err_ms,
                mask_lag_ms,
            )

        return SyncLookupResult(False, "rejected", "no_synced_pose", None, "", err_ms, mask_lag_ms)

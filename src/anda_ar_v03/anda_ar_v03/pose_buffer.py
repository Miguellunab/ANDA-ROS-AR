"""Transformaciones de marcos, sincronización temporal 6DoF-RGB y rumbo de marcha."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from typing import Deque, Optional, Sequence, Tuple

import cv2
import numpy as np


def normalize_quat_xyzw(q: Sequence[float]) -> np.ndarray:
    arr = np.asarray(q, dtype=np.float64).reshape(4)
    n = float(np.linalg.norm(arr))
    if not math.isfinite(n) or n < 1e-12:
        return np.array([0.0, 0.0, 0.0, 1.0], dtype=np.float64)
    return arr / n


def gl_pose_to_ros(pose_gl_7: Sequence[float]) -> Tuple[np.ndarray, np.ndarray]:
    """Convierte pose Carina OpenGL [px,py,pz, qw,qx,qy,qz] a ROS REP-103 (pos, quat_xyzw)."""
    gx, gy, gz, qw, qx, qy, qz = [float(v) for v in pose_gl_7]
    pos_ros = np.array([-gz, -gx, gy], dtype=np.float64)
    quat_ros = normalize_quat_xyzw((-qz, -qx, qy, qw))
    return pos_ros, quat_ros


def ros_point_to_gl(p_ros: Sequence[float]) -> Tuple[float, float, float]:
    """Convierte punto ROS REP-103 [x_fwd, y_left, z_up] a Carina OpenGL [x_right, y_up, z_back]."""
    rx, ry, rz = float(p_ros[0]), float(p_ros[1]), float(p_ros[2])
    return (-ry, rz, -rx)


def quat_xyzw_to_rotmat(q: Sequence[float]) -> np.ndarray:
    x, y, z, w = normalize_quat_xyzw(q)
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


def slerp_xyzw(q0: Sequence[float], q1: Sequence[float], alpha: float) -> np.ndarray:
    a = normalize_quat_xyzw(q0)
    b = normalize_quat_xyzw(q1)
    dot = float(np.dot(a, b))
    if dot < 0.0:
        b = -b
        dot = -dot
    t = float(np.clip(alpha, 0.0, 1.0))
    if dot > 0.9995:
        return normalize_quat_xyzw(a + t * (b - a))
    theta0 = math.acos(min(1.0, max(-1.0, dot)))
    sin_theta0 = math.sin(theta0)
    s0 = math.sin((1.0 - t) * theta0) / sin_theta0
    s1 = math.sin(t * theta0) / sin_theta0
    return normalize_quat_xyzw(s0 * a + s1 * b)


def ros_quat_to_ypr_deg(q: Sequence[float]) -> Tuple[float, float, float]:
    """Devuelve (yaw_deg, pitch_deg, roll_deg) en convención ZYX sobre ROS REP-103."""
    x, y, z, w = normalize_quat_xyzw(q)
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return (math.degrees(yaw), math.degrees(pitch), math.degrees(roll))


@dataclass(frozen=True)
class PoseSample:
    mono_ns: int
    recenter_gen: int
    status: int
    pos_ros: np.ndarray
    quat_ros_xyzw: np.ndarray


class PoseBuffer:
    """Búfer temporal de poses 6DoF para interpolar en el instante exacto de captura RGB."""

    def __init__(self, max_age_s: float = 2.5, max_samples: int = 300) -> None:
        self.max_age_ns = int(max(0.2, float(max_age_s)) * 1e9)
        self._samples: Deque[PoseSample] = deque(maxlen=max_samples)

    def clear(self) -> None:
        self._samples.clear()

    def push(self, sample: PoseSample) -> None:
        if self._samples and sample.mono_ns < self._samples[-1].mono_ns:
            return
        self._samples.append(sample)
        cutoff = sample.mono_ns - self.max_age_ns
        while len(self._samples) > 1 and self._samples[0].mono_ns < cutoff:
            self._samples.popleft()

    @property
    def latest(self) -> Optional[PoseSample]:
        return self._samples[-1] if self._samples else None

    def lookup(
        self,
        target_mono_ns: int,
        expected_gen: Optional[int] = None,
        max_interp_gap_ns: int = 120_000_000,
        max_extrap_ns: int = 45_000_000,
    ) -> Optional[Tuple[np.ndarray, np.ndarray, float]]:
        """Devuelve (pos_ros, quat_ros_xyzw, sync_error_ms) para target_mono_ns o None."""
        valid = [
            s
            for s in self._samples
            if s.status == 0 and (expected_gen is None or s.recenter_gen == expected_gen)
        ]
        if not valid:
            return None

        if target_mono_ns <= valid[0].mono_ns:
            dt_ns = valid[0].mono_ns - target_mono_ns
            if dt_ns > max_extrap_ns:
                return None
            return valid[0].pos_ros.copy(), valid[0].quat_ros_xyzw.copy(), dt_ns * 1e-6

        if target_mono_ns >= valid[-1].mono_ns:
            dt_ns = target_mono_ns - valid[-1].mono_ns
            if dt_ns > max_extrap_ns:
                return None
            return valid[-1].pos_ros.copy(), valid[-1].quat_ros_xyzw.copy(), dt_ns * 1e-6

        for i in range(len(valid) - 1):
            a = valid[i]
            b = valid[i + 1]
            if a.mono_ns <= target_mono_ns <= b.mono_ns:
                span = b.mono_ns - a.mono_ns
                if span > max_interp_gap_ns or span <= 0:
                    return None
                alpha = float(target_mono_ns - a.mono_ns) / float(span)
                pos = (1.0 - alpha) * a.pos_ros + alpha * b.pos_ros
                quat = slerp_xyzw(a.quat_ros_xyzw, b.quat_ros_xyzw, alpha)
                nearest_ns = min(target_mono_ns - a.mono_ns, b.mono_ns - target_mono_ns)
                return pos, quat, nearest_ns * 1e-6
        return None


def compute_camera_world_pose(
    pos_glasses_ros: np.ndarray,
    quat_glasses_xyzw: np.ndarray,
    t_glasses_rgb: np.ndarray,
    r_glasses_rgb: np.ndarray,
) -> Tuple[np.ndarray, np.ndarray]:
    """Compone T_world_rgb = T_world_glasses @ T_glasses_rgb -> (cam_pos_world, R_world_cam)."""
    r_wg = quat_xyzw_to_rotmat(quat_glasses_xyzw)
    cam_pos_world = np.asarray(pos_glasses_ros, dtype=np.float64).reshape(3) + r_wg @ t_glasses_rgb
    r_wc = r_wg @ r_glasses_rgb
    return cam_pos_world, r_wc


def compute_ground_homography_from_pose(
    pos_glasses_ros: np.ndarray,
    quat_glasses_xyzw: np.ndarray,
    z_floor_m: float,
    t_glasses_rgb: np.ndarray,
    r_glasses_rgb: np.ndarray,
) -> Optional[Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, float]]:
    """Calcula (H_g2n, H_n2g, cam_xy, cam_fwd_xy, cam_height_m) exactas desde pose 6DoF."""
    cam_pos_w, r_wc = compute_camera_world_pose(
        pos_glasses_ros, quat_glasses_xyzw, t_glasses_rgb, r_glasses_rgb
    )
    cam_height_m = float(cam_pos_w[2] - z_floor_m)
    if not math.isfinite(cam_height_m) or cam_height_m < 0.15:
        return None

    r_cw = r_wc.T
    t_cw = -r_cw @ cam_pos_w
    h_g2n = np.column_stack([r_cw[:, 0], r_cw[:, 1], r_cw[:, 2] * float(z_floor_m) + t_cw])
    if not np.all(np.isfinite(h_g2n)) or abs(float(np.linalg.det(h_g2n))) < 1e-10:
        return None
    h_n2g = np.linalg.inv(h_g2n)

    # Eje óptico +Z_c proyectado al plano horizontal XY (si mira casi vertical, usar -Y_c)
    fwd = r_wc[:2, 2].copy()
    if float(np.linalg.norm(fwd)) < 0.18:
        fwd = -r_wc[:2, 1].copy()
    n = float(np.linalg.norm(fwd))
    fwd_xy = (fwd / n) if n > 1e-6 else np.array([1.0, 0.0], dtype=np.float64)
    return h_g2n, h_n2g, cam_pos_w[:2].copy(), fwd_xy, cam_height_m


def project_world_points_to_rgb(
    pts_world: np.ndarray,
    pos_glasses_ros: np.ndarray,
    quat_glasses_xyzw: np.ndarray,
    t_glasses_rgb: np.ndarray,
    r_glasses_rgb: np.ndarray,
    K: np.ndarray,
    D: Optional[np.ndarray],
) -> Tuple[np.ndarray, np.ndarray]:
    """Proyecta puntos 3D (N, 3) del mundo a píxeles (u, v) de la cámara RGB y máscara z_cam > 0.12."""
    pts = np.asarray(pts_world, dtype=np.float64).reshape(-1, 3)
    cam_pos_w, r_wc = compute_camera_world_pose(
        pos_glasses_ros, quat_glasses_xyzw, t_glasses_rgb, r_glasses_rgb
    )
    pts_cam = (pts - cam_pos_w) @ r_wc
    front = pts_cam[:, 2] > 0.12
    uv = np.full((len(pts), 2), np.nan, dtype=np.float64)
    if not np.any(front):
        return uv, front

    valid_cam = pts_cam[front]
    if D is not None and len(D) > 0 and float(np.max(np.abs(D))) > 1e-10:
        proj, _ = cv2.projectPoints(
            valid_cam,
            np.zeros((3, 1), dtype=np.float64),
            np.zeros((3, 1), dtype=np.float64),
            K,
            D,
        )
        uv[front] = proj.reshape(-1, 2)
    else:
        fx, fy = float(K[0, 0]), float(K[1, 1])
        cx, cy = float(K[0, 2]), float(K[1, 2])
        inv_z = 1.0 / valid_cam[:, 2]
        uv[front, 0] = fx * valid_cam[:, 0] * inv_z + cx
        uv[front, 1] = fy * valid_cam[:, 1] * inv_z + cy
    return uv, front


class GaitHeadingEstimator:
    """Estima dirección de marcha desde desplazamiento XY 6DoF, inmune a giros breves de cabeza."""

    def __init__(
        self,
        min_disp_m: float = 0.22,
        window_s: float = 1.5,
        stationary_hold_s: float = 2.0,
        head_realign_deg: float = 55.0,
        head_realign_hold_s: float = 1.2,
    ) -> None:
        self.min_disp_m = float(min_disp_m)
        self.window_s = float(window_s)
        self.stationary_hold_s = float(stationary_hold_s)
        self.head_realign_deg = float(head_realign_deg)
        self.head_realign_hold_s = float(head_realign_hold_s)
        self._history: Deque[Tuple[float, np.ndarray]] = deque()
        self._heading_xy: Optional[np.ndarray] = None
        self._last_walk_s: Optional[float] = None
        self._turn_cand_since_s: Optional[float] = None
        self.is_walking: bool = False
        self.speed_mps: float = 0.0

    def reset(self, initial_fwd_xy: Optional[np.ndarray] = None) -> None:
        self._history.clear()
        self._last_walk_s = None
        self._turn_cand_since_s = None
        self.is_walking = False
        self.speed_mps = 0.0
        if initial_fwd_xy is not None:
            n = float(np.linalg.norm(initial_fwd_xy))
            self._heading_xy = (initial_fwd_xy / n) if n > 1e-6 else np.array([1.0, 0.0])
        else:
            self._heading_xy = None

    @property
    def heading_deg(self) -> Optional[float]:
        if self._heading_xy is None:
            return None
        return math.degrees(math.atan2(float(self._heading_xy[1]), float(self._heading_xy[0])))

    def update(self, pos_xy: np.ndarray, head_fwd_xy: np.ndarray, now_s: float, valid_6dof: bool) -> np.ndarray:
        head_n = float(np.linalg.norm(head_fwd_xy))
        head_u = (head_fwd_xy / head_n) if head_n > 1e-6 else np.array([1.0, 0.0], dtype=np.float64)

        if self._heading_xy is None:
            self._heading_xy = head_u.copy()

        if not valid_6dof:
            self.is_walking = False
            self.speed_mps = 0.0
            return self._heading_xy

        xy = np.asarray(pos_xy, dtype=np.float64).reshape(2).copy()
        if self._history and (now_s - self._history[-1][0] < 0.0 or now_s - self._history[-1][0] > 1.0):
            self._history.clear()
        if not self._history or now_s > self._history[-1][0]:
            self._history.append((float(now_s), xy))
        while len(self._history) > 1 and (now_s - self._history[0][0]) > self.window_s:
            self._history.popleft()

        t0, p0 = self._history[0]
        dt = float(now_s - t0)
        disp = xy - p0
        dist = float(np.linalg.norm(disp))
        if dt >= 0.30 and dist >= self.min_disp_m:
            walk_u = disp / dist
            # Evitar invertir rumbo al dar pasos laterales/retroceso menor
            if float(np.dot(walk_u, head_u)) >= -0.25:
                self._heading_xy = self._blend(self._heading_xy, walk_u, 0.35)
                self._last_walk_s = float(now_s)
                self._turn_cand_since_s = None
                self.is_walking = True
                self.speed_mps = dist / dt
                return self._heading_xy

        self.is_walking = False
        self.speed_mps = 0.0

        # En reposo: mantener el rumbo actual ante giros de cabeza rápidos/exploratorios;
        # solo realinear si el usuario gira el cuerpo/cabeza de forma sostenida (>head_realign_deg por >1.2s)
        # cuando lleva tiempo detenido.
        recently_walked = self._last_walk_s is not None and (now_s - self._last_walk_s) < self.stationary_hold_s
        if not recently_walked:
            dot = float(np.clip(np.dot(self._heading_xy, head_u), -1.0, 1.0))
            ang_deg = math.degrees(math.acos(dot))
            if ang_deg >= self.head_realign_deg:
                if self._turn_cand_since_s is None:
                    self._turn_cand_since_s = float(now_s)
                elif (now_s - self._turn_cand_since_s) >= self.head_realign_hold_s:
                    self._heading_xy = self._blend(self._heading_xy, head_u, 0.30)
            else:
                self._turn_cand_since_s = None
        return self._heading_xy

    @staticmethod
    def _blend(a: np.ndarray, b: np.ndarray, alpha: float) -> np.ndarray:
        v = (1.0 - alpha) * a + alpha * b
        n = float(np.linalg.norm(v))
        return (v / n) if n > 1e-6 else b.copy()

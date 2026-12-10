"""Reproyección de un plan validado sin llamadas al tracker ni al planificador."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math

import cv2
import numpy as np

from anda_ar_v02.adaptive_planner import AnchoredLine
from anda_ar_v02.ground_geometry import compute_frame_homography_px, project_homography_to_se3
from anda_ar_v02.pose_provider import PoseProvider, PoseSample, PoseState, from_rotation_vector, rotation_matrix

GROUND_FRAME = "anda_ground"
FLOOR_MAX_AGE_NS = 350_000_000
_ERODE = np.ones((5, 5), dtype=np.uint8)


def visual_pose(stamp_ns, camera_frame, H_g2n, camera_xy, forward_xy):
    if stamp_ns <= 0 or not camera_frame:
        return None
    witness = (camera_xy + 2.0 * forward_xy).reshape(1, 2)
    geometry = project_homography_to_se3(H_g2n, witness)
    if geometry is None:
        return None
    _, R_cg, t_cg = geometry
    position = -R_cg.T @ t_cg
    if position[2] <= 0.2:
        return None
    rvec, _ = cv2.Rodrigues(R_cg.T)
    return PoseSample(stamp_ns, GROUND_FRAME, camera_frame, from_rotation_vector(tuple(rvec.ravel())),
                      tuple(position), "visual_floor")


def ground_homography(pose: PoseSample) -> np.ndarray:
    R_cg = rotation_matrix(pose.orientation_xyzw).T
    return np.column_stack((R_cg[:, :2], -R_cg @ pose.position_m))


class TravelHeading:
    """Dirección inicial +Y del mundo; después usa solo desplazamiento visual observado."""

    def __init__(self):
        self.direction = np.array([0., 1.])
        self._positions = deque(maxlen=90)

    def clear_history(self):
        self._positions.clear()

    def update(self, stamp_ns, position_xy):
        if self._positions and not 0 < stamp_ns - self._positions[-1][0] <= 200_000_000:
            self.clear_history()
        self._positions.append((stamp_ns, position_xy.copy()))
        while stamp_ns - self._positions[0][0] > 800_000_000:
            self._positions.popleft()
        start_ns, start_xy = self._positions[0]
        displacement = position_xy - start_xy
        distance = float(np.linalg.norm(displacement))
        if stamp_ns - start_ns >= 250_000_000 and distance >= 0.30:
            self.direction = displacement / distance
        return self.direction, math.degrees(math.atan2(self.direction[1], self.direction[0]))


@dataclass(frozen=True)
class ProjectionScene:
    """Copia del plan y evidencia semántica sincronizada en el mismo mundo."""

    world_frame: str
    camera_frame: str
    lines: tuple[AnchoredLine, ...]
    floor_stamp_ns: int
    safe_floor_u8: np.ndarray
    H_seg_to_ground: np.ndarray


class FloorMaskWarp:
    """Reproyecta soporte observado; mantiene la distorsión de la imagen de salida."""

    def __init__(self, K, D, width, height):
        self.K = K
        self.K_inv = np.linalg.inv(K)
        self.size = (width, height)
        self._x, self._y = np.arange(width), np.arange(height)[:, None]
        self._rectify = self._distort = None
        if D is not None and np.any(np.abs(D) > 1e-12):
            self._rectify = cv2.initUndistortRectifyMap(K, D, None, K, self.size, cv2.CV_32FC1)
            y, x = np.indices((height, width), dtype=np.float32)
            coordinates = np.stack((x, y), axis=-1).reshape(-1, 1, 2)
            uv = cv2.undistortPoints(coordinates, K, D, P=K).reshape(height, width, 2)
            self._distort = (uv, None)

    def project(self, mask, H_ground_to_now, H_seg_to_ground):
        if self._rectify is not None:
            mask = cv2.remap(mask, *self._rectify, interpolation=cv2.INTER_NEAREST)
        transform = compute_frame_homography_px(H_ground_to_now, H_seg_to_ground, self.K, self.K_inv)
        if transform is None:
            return np.zeros(self.size[::-1], dtype=np.uint8)
        inverse = np.linalg.inv(transform)
        mask = cv2.warpPerspective(
            mask, inverse, self.size, flags=cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP,
        )
        # Un rayo con profundidad negativa en la vista semántica queda fuera de su evidencia.
        a, b, c = inverse[2]
        mask[a * self._x + b * self._y + c <= 0] = 0
        if self._distort is not None:
            mask = cv2.remap(mask, *self._distort, interpolation=cv2.INTER_NEAREST)
        return cv2.erode(mask, _ERODE, borderType=cv2.BORDER_CONSTANT, borderValue=0)


@dataclass(frozen=True)
class Projection:
    reason: str
    H_ground_to_camera: np.ndarray | None = None
    safe_mask: np.ndarray | None = None


def prepare_projection(
    provider: PoseProvider, scene: ProjectionScene | None, stamp_ns: int,
    camera_frame: str, warp: FloorMaskWarp,
) -> Projection:
    if scene is None:
        return Projection("no_valid_scene")
    if scene.camera_frame != camera_frame or scene.safe_floor_u8.shape != warp.size[::-1]:
        return Projection("camera_mismatch")
    if not 0 <= stamp_ns - scene.floor_stamp_ns <= FLOOR_MAX_AGE_NS or scene.floor_stamp_ns <= 0:
        return Projection("floor_expired")

    estimate = provider.estimate(stamp_ns)
    pose = estimate.pose
    if estimate.state is PoseState.LOST or pose is None:
        return Projection(estimate.reason or "pose_lost")
    if pose.stamp_ns != stamp_ns:
        return Projection("pose_stamp_mismatch")
    if estimate.position_stamp_ns is None or not 0 <= stamp_ns - estimate.position_stamp_ns <= 100_000_000:
        return Projection("position_expired")
    if (pose.world_frame, pose.child_frame) != (scene.world_frame, camera_frame):
        return Projection("frame_mismatch")
    if pose.position_m is None or pose.position_m[2] <= 0.2:
        return Projection("no_ground_position")
    H = ground_homography(pose)
    mask = warp.project(scene.safe_floor_u8, H, scene.H_seg_to_ground)
    if cv2.countNonZero(mask) < max(1, mask.size // 100):
        return Projection("no_safe_floor")
    return Projection(estimate.state.value, H, mask)

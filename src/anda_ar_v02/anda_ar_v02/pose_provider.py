"""Contratos de pose y puente causal de giroscopio, sin dependencias de ROS."""

from __future__ import annotations

from bisect import bisect_right
from collections import deque
from dataclasses import dataclass
from enum import Enum
import math
from threading import Lock
from typing import Protocol

import numpy as np

Vector3 = tuple[float, float, float]
Quaternion = tuple[float, float, float, float]  # xyzw
IDENTITY: Quaternion = (0., 0., 0., 1.)


def _components(values, size):
    result = tuple(float(value) for value in values)
    if len(result) != size or not all(math.isfinite(value) for value in result):
        raise ValueError(f"Se requieren {size} componentes finitas")
    return result


def _unit_quaternion(values) -> Quaternion:
    q = _components(values, 4)
    norm = math.hypot(*q)
    if abs(norm - 1.) > 0.01:
        raise ValueError("El cuaternión debe ser unitario (xyzw)")
    return tuple(value / norm for value in q)


def from_rotation_vector(vector: Vector3) -> Quaternion:
    angle = math.hypot(*vector)
    scale = 0.5 if angle < 1e-10 else math.sin(angle / 2.) / angle
    return (*(component * scale for component in vector), math.cos(angle / 2.))


def multiply(a: Quaternion, b: Quaternion) -> Quaternion:
    x, y, z, w = a
    i, j, k, s = b
    return (
        w*i + x*s + y*k - z*j,
        w*j - x*k + y*s + z*i,
        w*k + x*j - y*i + z*s,
        w*s - x*i - y*j - z*k,
    )


def rotation_matrix(q: Quaternion) -> np.ndarray:
    x, y, z, w = q
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y)],
        [2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x)],
        [2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)],
    ])


class PoseState(str, Enum):
    TRACKED = "tracked"
    PREDICTED = "predicted"
    LOST = "lost"


@dataclass(frozen=True)
class RigidTransform:
    """T_parent_child: transforma puntos del hijo al padre, metros y xyzw."""

    parent: str
    child: str
    orientation_xyzw: Quaternion = IDENTITY
    translation_m: Vector3 = (0., 0., 0.)

    def __post_init__(self):
        if not self.parent or not self.child:
            raise ValueError("La extrínseca requiere ambos marcos")
        object.__setattr__(self, "orientation_xyzw", _unit_quaternion(self.orientation_xyzw))
        object.__setattr__(self, "translation_m", _components(self.translation_m, 3))


@dataclass(frozen=True)
class PoseSample:
    """T_world_child en el reloj de captura. Posición ausente = solo actitud."""

    stamp_ns: int
    world_frame: str
    child_frame: str
    orientation_xyzw: Quaternion
    position_m: Vector3 | None
    source: str

    def __post_init__(self):
        if self.stamp_ns <= 0 or not self.world_frame or not self.child_frame or not self.source:
            raise ValueError("La pose requiere sello positivo, marcos y procedencia")
        object.__setattr__(self, "orientation_xyzw", _unit_quaternion(self.orientation_xyzw))
        if self.position_m is not None:
            object.__setattr__(self, "position_m", _components(self.position_m, 3))

    def at_child(self, extrinsic: RigidTransform) -> PoseSample:
        """Compone T_world_child @ T_child_new, incluido el brazo de palanca."""
        if self.child_frame != extrinsic.parent:
            raise ValueError("La extrínseca parte de un marco distinto al de la pose")
        position = None
        if self.position_m is not None:
            position = tuple(self.position_m + rotation_matrix(self.orientation_xyzw) @ extrinsic.translation_m)
        return PoseSample(
            self.stamp_ns, self.world_frame, extrinsic.child,
            multiply(self.orientation_xyzw, extrinsic.orientation_xyzw), position, self.source,
        )


@dataclass(frozen=True)
class GyroSample:
    stamp_ns: int
    frame: str
    rad_s: Vector3

    def __post_init__(self):
        if self.stamp_ns <= 0 or not self.frame:
            raise ValueError("El giro requiere sello positivo y marco")
        object.__setattr__(self, "rad_s", _components(self.rad_s, 3))


@dataclass(frozen=True)
class PoseEstimate:
    state: PoseState
    pose: PoseSample | None
    position_stamp_ns: int | None = None
    gyro_stamp_ns: int | None = None
    reason: str = ""


class PoseProvider(Protocol):
    def estimate(self, stamp_ns: int) -> PoseEstimate:
        """Devuelve el estado disponible causalmente al consultar el sello solicitado."""
        ...


class GyroPoseProvider:
    """Un ancla visual o externa y una ventana acotada de velocidad angular corporal."""

    def __init__(
        self, world_frame: str, camera_from_imu: RigidTransform, *,
        max_prediction_ns: int = 100_000_000, max_gyro_gap_ns: int = 25_000_000,
        gyro_bias_rad_s: Vector3 = (0., 0., 0.),
    ):
        if not world_frame or not 0 < max_gyro_gap_ns <= max_prediction_ns:
            raise ValueError("Marco y ventanas de integración inválidos")
        self.world_frame = world_frame
        self.camera_frame = camera_from_imu.parent
        self.imu_frame = camera_from_imu.child
        self.max_prediction_ns = max_prediction_ns
        self.max_gyro_gap_ns = max_gyro_gap_ns
        self._camera_from_imu = rotation_matrix(camera_from_imu.orientation_xyzw)
        self._bias = np.array(_components(gyro_bias_rad_s, 3))
        self._gyro = deque(maxlen=512)
        self._anchor: PoseSample | None = None
        self._last_correction_ns = 0
        self._lock = Lock()

    def add_gyro(self, sample: GyroSample) -> bool:
        if sample.frame != self.imu_frame or math.hypot(*sample.rad_s) > 35.0:
            return False
        with self._lock:
            if self._gyro and sample.stamp_ns <= self._gyro[-1][0]:
                return False
            rates = self._camera_from_imu @ (sample.rad_s - self._bias)
            self._gyro.append((sample.stamp_ns, tuple(rates)))
        return True

    def correct(self, sample: PoseSample) -> bool:
        if (sample.world_frame, sample.child_frame) != (self.world_frame, self.camera_frame):
            return False
        with self._lock:
            if sample.stamp_ns <= self._last_correction_ns:
                return False
            self._anchor = sample
            self._last_correction_ns = sample.stamp_ns
        return True

    def invalidate(self, stamp_ns: int) -> None:
        with self._lock:
            if stamp_ns >= self._last_correction_ns:
                self._anchor = None
                self._last_correction_ns = stamp_ns

    def reset(self) -> None:
        """Reinicia también el reloj al cambiar de bag, calibración o mundo."""
        with self._lock:
            self._anchor = None
            self._last_correction_ns = 0
            self._gyro.clear()

    def estimate(self, stamp_ns: int) -> PoseEstimate:
        with self._lock:
            anchor = self._anchor
            gyro = tuple(self._gyro)
        if anchor is None or stamp_ns < anchor.stamp_ns:
            return PoseEstimate(PoseState.LOST, None, reason="no_anchor")
        position_stamp = anchor.stamp_ns if anchor.position_m is not None else None
        if stamp_ns == anchor.stamp_ns:
            return PoseEstimate(PoseState.TRACKED, anchor, position_stamp)
        if stamp_ns - anchor.stamp_ns > self.max_prediction_ns:
            return PoseEstimate(PoseState.LOST, None, reason="anchor_expired")

        first = bisect_right(gyro, anchor.stamp_ns, key=lambda entry: entry[0]) - 1
        last = bisect_right(gyro, stamp_ns, key=lambda entry: entry[0])
        if first < 0 or stamp_ns - gyro[last - 1][0] > self.max_gyro_gap_ns:
            return PoseEstimate(PoseState.LOST, None, reason="gyro_gap")

        q = anchor.orientation_xyzw
        cursor = anchor.stamp_ns
        for index in range(first, last):
            timestamp, rates = gyro[index]
            end = gyro[index + 1][0] if index + 1 < last else stamp_ns
            if end - timestamp > self.max_gyro_gap_ns:
                return PoseEstimate(PoseState.LOST, None, reason="gyro_gap")
            seconds = (end - cursor) * 1e-9
            q = multiply(q, from_rotation_vector(tuple(rate * seconds for rate in rates)))
            cursor = end

        alignment = abs(sum(a * b for a, b in zip(anchor.orientation_xyzw, q)))
        if alignment < math.cos(math.radians(15.0)):
            return PoseEstimate(PoseState.LOST, None, reason="angular_limit")
        pose = PoseSample(stamp_ns, anchor.world_frame, anchor.child_frame, q, anchor.position_m, anchor.source)
        return PoseEstimate(PoseState.PREDICTED, pose, position_stamp, gyro[last - 1][0])

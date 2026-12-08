"""Transformaciones de coordenadas OpenGL <-> ROS REP-103 <-> Optica y rumbo de marcha."""

from __future__ import annotations

from dataclasses import dataclass
import math

Vector3 = tuple[float, float, float]
QuatXYZW = tuple[float, float, float, float]

# Cambio de base de OpenGL (+X derecha, +Y arriba, +Z atras)
# a ROS REP-103 (+X adelante, +Y izquierda, +Z arriba).
# det(GL_TO_ROS_MATRIX) == +1 (ortogonal propia).
GL_TO_ROS_MATRIX: tuple[Vector3, Vector3, Vector3] = (
    (0.0, 0.0, -1.0),
    (-1.0, 0.0, 0.0),
    (0.0, 1.0, 0.0),
)

# Cuaternion fijo T_body_optical (xyzw) entre viture_glasses_link (+X adelante, +Y izq, +Z arriba)
# y marco optico ROS (+X derecha, +Y abajo, +Z adelante).
BODY_TO_OPTICAL_QUAT_XYZW: QuatXYZW = (-0.5, 0.5, -0.5, 0.5)


def normalize_quat_xyzw(q: QuatXYZW) -> QuatXYZW:
    x, y, z, w = q
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 1e-12 or not math.isfinite(norm):
        return (0.0, 0.0, 0.0, 1.0)
    return (x / norm, y / norm, z / norm, w / norm)


def gl_vec_to_ros(gx: float, gy: float, gz: float) -> Vector3:
    """Convierte vector OpenGL (x=der, y=arr, z=atras) a ROS (x=adel, y=izq, z=arr)."""
    return (-float(gz), -float(gx), float(gy))


def gl_quat_wxyz_to_ros_xyzw(qw: float, qx: float, qy: float, qz: float) -> QuatXYZW:
    """Convierte cuaternion OpenGL [w, x, y, z] a ROS [x, y, z, w] via R_ros = C * R_gl * C^T."""
    return normalize_quat_xyzw((-float(qz), -float(qx), float(qy), float(qw)))


def quat_multiply(a: QuatXYZW, b: QuatXYZW) -> QuatXYZW:
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def quat_rotate_vec(q: QuatXYZW, v: Vector3) -> Vector3:
    qx, qy, qz, qw = normalize_quat_xyzw(q)
    vx, vy, vz = v
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (
        vx + qw * tx + (qy * tz - qz * ty),
        vy + qw * ty + (qz * tx - qx * tz),
        vz + qw * tz + (qx * ty - qy * tx),
    )


def quat_to_rotation_matrix(q: QuatXYZW) -> tuple[Vector3, Vector3, Vector3]:
    x, y, z, w = normalize_quat_xyzw(q)
    return (
        (1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)),
        (2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)),
        (2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)),
    )


def ros_quat_to_ypr_deg(q: QuatXYZW) -> tuple[float, float, float]:
    """Devuelve (yaw_deg, pitch_deg, roll_deg) en convencion ZYX sobre ROS REP-103."""
    x, y, z, w = normalize_quat_xyzw(q)
    sinr = 2.0 * (w * x + y * z)
    cosr = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr, cosr)

    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)

    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny, cosy)
    return (math.degrees(yaw), math.degrees(pitch), math.degrees(roll))


def compose_rigid_transform(
    pos_a_b: Vector3,
    quat_a_b: QuatXYZW,
    pos_b_c: Vector3,
    quat_b_c: QuatXYZW,
) -> tuple[Vector3, QuatXYZW]:
    """Compone T_A_C = T_A_B @ T_B_C incluyendo brazo de palanca."""
    rot_offset = quat_rotate_vec(quat_a_b, pos_b_c)
    pos_a_c = (
        pos_a_b[0] + rot_offset[0],
        pos_a_b[1] + rot_offset[1],
        pos_a_b[2] + rot_offset[2],
    )
    quat_a_c = normalize_quat_xyzw(quat_multiply(quat_a_b, quat_b_c))
    return pos_a_c, quat_a_c


@dataclass(frozen=True)
class ExtrinsicConfig:
    """Extrinseca configurable entre marco corporal de gafas y camara RGB frontal."""

    parent_frame: str = "viture_glasses_link"
    child_frame: str = "viture_rgb_optical_frame"
    translation_m: Vector3 = (0.0, 0.0, 0.0)
    rotation_xyzw: QuatXYZW = BODY_TO_OPTICAL_QUAT_XYZW
    calibrated: bool = False


def wrap_deg(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


class WalkingHeadingEstimator:
    """Estima el rumbo de marcha desde desplazamiento XY sin confundirlo con yaw de cabeza."""

    def __init__(self, min_step_m: float = 0.12, stale_s: float = 1.2) -> None:
        if min_step_m <= 0.0:
            raise ValueError("min_step_m debe ser positivo")
        self.min_step_m = float(min_step_m)
        self.stale_s = float(stale_s)
        self._anchor_xy: tuple[float, float] | None = None
        self._anchor_t_s: float = 0.0
        self._last_move_t_s: float = 0.0
        self.heading_deg: float | None = None
        self.speed_mps: float = 0.0
        self.is_moving: bool = False

    def update(self, ros_x: float, ros_y: float, time_s: float, valid_6dof: bool) -> None:
        if not valid_6dof or not (math.isfinite(ros_x) and math.isfinite(ros_y) and math.isfinite(time_s)):
            self.is_moving = False
            return
        if self._anchor_xy is None:
            self._anchor_xy = (ros_x, ros_y)
            self._anchor_t_s = time_s
            self.is_moving = False
            return

        dx = ros_x - self._anchor_xy[0]
        dy = ros_y - self._anchor_xy[1]
        dist = math.hypot(dx, dy)
        if dist >= self.min_step_m:
            raw_deg = math.degrees(math.atan2(dy, dx))
            if self.heading_deg is None:
                self.heading_deg = raw_deg
            else:
                diff = wrap_deg(raw_deg - self.heading_deg)
                self.heading_deg = wrap_deg(self.heading_deg + 0.35 * diff)
            dt = time_s - self._anchor_t_s
            self.speed_mps = dist / dt if dt > 1e-3 else 0.0
            self._anchor_xy = (ros_x, ros_y)
            self._anchor_t_s = time_s
            self._last_move_t_s = time_s
            self.is_moving = True
        elif self.heading_deg is not None and (time_s - self._last_move_t_s) > self.stale_s:
            self.is_moving = False
            self.speed_mps = 0.0

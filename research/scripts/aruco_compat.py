"""Utilidades matemáticas, compatibilidad OpenCV 4.6/4.7+, filtrado 1-Euro y recorte 3D.

Diseñado para el laboratorio independiente ANDA-ROS-AR sin modificar el repositorio
principal ni acceder a hardware de cámara.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

import cv2
import numpy as np


# --- Matrices exactas de cambio de base entre convenciones ---
# OpenCV óptico: +X derecha, +Y abajo, +Z frente (profundidad)
# ROS REP-103 enlace corporal: +X frente, +Y izquierda, +Z arriba
# OpenGL cámara: +X derecha, +Y arriba, -Z frente (+Z sale hacia atrás de la cámara)

# v_ros = R_ROS_FROM_CV @ v_cv
R_ROS_FROM_CV = np.array(
    [
        [0.0, 0.0, 1.0],
        [-1.0, 0.0, 0.0],
        [0.0, -1.0, 0.0],
    ],
    dtype=np.float64,
)

R_CV_FROM_ROS = R_ROS_FROM_CV.T

# v_gl = R_GL_FROM_CV @ v_cv
R_GL_FROM_CV = np.diag([1.0, -1.0, -1.0]).astype(np.float64)
R_CV_FROM_GL = R_GL_FROM_CV.T

# v_ros = R_ROS_FROM_GL @ v_gl
R_ROS_FROM_GL = R_ROS_FROM_CV @ R_CV_FROM_GL
R_GL_FROM_ROS = R_ROS_FROM_GL.T


# --- Capa de compatibilidad OpenCV ArUco (4.6.0 vs 4.7+) ---


def is_opencv_47_plus() -> bool:
    return hasattr(cv2.aruco, "ArucoDetector")


def get_dictionary(dict_id: int = cv2.aruco.DICT_4X4_50):
    return cv2.aruco.getPredefinedDictionary(dict_id)


def create_detector_parameters():
    if hasattr(cv2.aruco, "DetectorParameters_create"):
        return cv2.aruco.DetectorParameters_create()
    return cv2.aruco.DetectorParameters()


def create_aruco_detector(dictionary, parameters):
    if hasattr(cv2.aruco, "ArucoDetector"):
        return cv2.aruco.ArucoDetector(dictionary, parameters)
    return (dictionary, parameters)


def detect_markers_compat(image: np.ndarray, detector_or_tuple):
    if hasattr(cv2.aruco, "ArucoDetector") and isinstance(
        detector_or_tuple, cv2.aruco.ArucoDetector
    ):
        return detector_or_tuple.detectMarkers(image)
    dictionary, parameters = detector_or_tuple
    return cv2.aruco.detectMarkers(image, dictionary, parameters=parameters)


def generate_marker_image(dictionary, marker_id: int, side_pixels: int, border_bits: int = 1) -> np.ndarray:
    if hasattr(cv2.aruco, "generateImageMarker"):
        return cv2.aruco.generateImageMarker(dictionary, marker_id, side_pixels, borderBits=border_bits)
    return cv2.aruco.drawMarker(dictionary, marker_id, side_pixels, borderBits=border_bits)


def create_charuco_board_compat(
    squares_x: int,
    squares_y: int,
    square_length: float,
    marker_length: float,
    dictionary,
):
    if hasattr(cv2.aruco, "CharucoBoard_create"):
        return cv2.aruco.CharucoBoard_create(
            squares_x, squares_y, square_length, marker_length, dictionary
        )
    return cv2.aruco.CharucoBoard(
        (squares_x, squares_y), square_length, marker_length, dictionary
    )


def marker_object_points(marker_size: float) -> np.ndarray:
    """Esquinas 3D del marcador cuadrado en su propio marco (Z=0, +X der, +Y arriba, +Z hacia cámara).

    El orden coincide con detectMarkers(): TL, TR, BR, BL.
    """
    half = marker_size / 2.0
    return np.array(
        [
            [-half, half, 0.0],
            [half, half, 0.0],
            [half, -half, 0.0],
            [-half, -half, 0.0],
        ],
        dtype=np.float64,
    )


# --- Utilidades SE(3) y rotaciones ---


def rvec_tvec_to_T(rvec: np.ndarray, tvec: np.ndarray) -> np.ndarray:
    """Convierte (rvec, tvec) a matriz homogénea SE(3) 4x4."""
    R, _ = cv2.Rodrigues(np.asarray(rvec, dtype=np.float64).reshape(3, 1))
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(tvec, dtype=np.float64).reshape(3)
    return T


def T_to_rvec_tvec(T: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Convierte matriz homogénea SE(3) 4x4 a (rvec, tvec)."""
    rvec, _ = cv2.Rodrigues(np.asarray(T[:3, :3], dtype=np.float64))
    tvec = np.asarray(T[:3, 3], dtype=np.float64).reshape(3, 1)
    return rvec, tvec


def invert_se3(T: np.ndarray) -> np.ndarray:
    """Invierte una matriz SE(3) explotando ortogonalidad: T^-1 = [[R^T, -R^T t], [0, 1]]."""
    R = T[:3, :3]
    t = T[:3, 3]
    ortho_err = np.linalg.norm(R.T @ R - np.eye(3))
    det_err = abs(np.linalg.det(R) - 1.0)
    if ortho_err > 1e-6 or det_err > 1e-6:
        raise ValueError(f"Matriz no pertenece a SO(3): ortho_err={ortho_err}, det_err={det_err}")
    T_inv = np.eye(4, dtype=np.float64)
    T_inv[:3, :3] = R.T
    T_inv[:3, 3] = -R.T @ t
    return T_inv


def rotmat_to_quat_xyzw(R: np.ndarray) -> np.ndarray:
    """Convierte matriz de rotación 3x3 a cuaternión unitario [x, y, z, w] (método de Shepperd)."""
    R = np.asarray(R, dtype=np.float64)
    tr = np.trace(R)
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    q = np.array([x, y, z, w], dtype=np.float64)
    return q / np.linalg.norm(q)


def quat_xyzw_to_rotmat(q: np.ndarray) -> np.ndarray:
    """Convierte cuaternión [x, y, z, w] a matriz de rotación 3x3."""
    x, y, z, w = np.asarray(q, dtype=np.float64) / np.linalg.norm(q)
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


def rotation_angle_deg(R_a: np.ndarray, R_b: np.ndarray) -> float:
    """Ángulo geodésico en grados entre dos matrices de rotación SO(3)."""
    dR = R_a.T @ R_b
    cos_theta = np.clip((np.trace(dR) - 1.0) * 0.5, -1.0, 1.0)
    return math.degrees(math.acos(cos_theta))


def quat_slerp(q0: np.ndarray, q1: np.ndarray, alpha: float) -> np.ndarray:
    """Interpolación esférica lineal (SLERP) con alineación de hemisferio (q ≡ -q)."""
    q0 = q0 / np.linalg.norm(q0)
    q1 = q1 / np.linalg.norm(q1)
    dot = float(np.dot(q0, q1))
    if dot < 0.0:
        q1 = -q1
        dot = -dot
    dot = min(1.0, max(-1.0, dot))
    if dot > 0.9995:
        res = q0 + alpha * (q1 - q0)
        return res / np.linalg.norm(res)
    theta_0 = math.acos(dot)
    theta = theta_0 * alpha
    sin_theta = math.sin(theta)
    sin_theta_0 = math.sin(theta_0)
    s0 = math.cos(theta) - dot * sin_theta / sin_theta_0
    s1 = sin_theta / sin_theta_0
    res = s0 * q0 + s1 * q1
    return res / np.linalg.norm(res)


# --- Filtro 1-Euro (Casiez et al., CHI 2012) ---


def _smoothing_factor(dt: float, cutoff: float) -> float:
    r = 2.0 * math.pi * cutoff * dt
    return r / (r + 1.0)


@dataclass
class OneEuroFilterScalar:
    min_cutoff: float = 1.0
    beta: float = 0.05
    d_cutoff: float = 1.0
    _x_prev: Optional[float] = None
    _dx_prev: float = 0.0

    def reset(self) -> None:
        self._x_prev = None
        self._dx_prev = 0.0

    def __call__(self, x: float, dt: float) -> float:
        if self._x_prev is None or dt <= 0.0:
            self._x_prev = x
            self._dx_prev = 0.0
            return x
        a_d = _smoothing_factor(dt, self.d_cutoff)
        dx = (x - self._x_prev) / dt
        dx_hat = a_d * dx + (1.0 - a_d) * self._dx_prev
        cutoff = self.min_cutoff + self.beta * abs(dx_hat)
        a = _smoothing_factor(dt, cutoff)
        x_hat = a * x + (1.0 - a) * self._x_prev
        self._x_prev = x_hat
        self._dx_prev = dx_hat
        return x_hat


class OneEuroFilterSE3:
    """Filtro 1-Euro en SE(3): 3 filtros escalares para traslación y SLERP adaptativo en SO(3)."""

    def __init__(
        self,
        pos_min_cutoff: float = 1.2,
        pos_beta: float = 4.0,
        rot_min_cutoff: float = 1.0,
        rot_beta: float = 0.15,
        d_cutoff: float = 1.0,
    ):
        self.pos_filters = [
            OneEuroFilterScalar(pos_min_cutoff, pos_beta, d_cutoff) for _ in range(3)
        ]
        self.rot_min_cutoff = rot_min_cutoff
        self.rot_beta = rot_beta
        self.d_cutoff = d_cutoff
        self._q_prev: Optional[np.ndarray] = None
        self._omega_prev: float = 0.0
        self._last_t: Optional[float] = None

    def reset(self) -> None:
        for f in self.pos_filters:
            f.reset()
        self._q_prev = None
        self._omega_prev = 0.0
        self._last_t = None

    def update(self, T: np.ndarray, t_sec: float) -> np.ndarray:
        p = T[:3, 3]
        q = rotmat_to_quat_xyzw(T[:3, :3])
        if self._last_t is None or t_sec <= self._last_t:
            dt = 0.0
            p_hat = p.copy()
            q_hat = q.copy()
            for f, v in zip(self.pos_filters, p):
                f(float(v), 0.0)
            self._omega_prev = 0.0
        else:
            dt = t_sec - self._last_t
            p_hat = np.array([f(float(v), dt) for f, v in zip(self.pos_filters, p)], dtype=np.float64)
            # Velocidad angular instantánea entre q_prev y q (en rad/s)
            dot = abs(float(np.dot(self._q_prev, q)))
            dot = min(1.0, max(0.0, dot))
            angle_rad = 2.0 * math.acos(dot)
            omega = angle_rad / dt
            a_d = _smoothing_factor(dt, self.d_cutoff)
            omega_hat = a_d * omega + (1.0 - a_d) * self._omega_prev
            cutoff = self.rot_min_cutoff + self.rot_beta * omega_hat
            alpha_rot = _smoothing_factor(dt, cutoff)
            q_hat = quat_slerp(self._q_prev, q, alpha_rot)
            self._omega_prev = omega_hat

        self._q_prev = q_hat
        self._last_t = t_sec
        T_out = np.eye(4, dtype=np.float64)
        T_out[:3, :3] = quat_xyzw_to_rotmat(q_hat)
        T_out[:3, 3] = p_hat
        return T_out


# --- Recorte 3D contra plano cercano (Sutherland-Hodgman) y render sintético ---


def clip_polygon_near_plane(pts_cam: np.ndarray, z_near: float = 0.05) -> np.ndarray:
    """Recorta un polígono 3D en coordenadas de cámara contra el semiespacio Z >= z_near."""
    if len(pts_cam) == 0:
        return np.empty((0, 3), dtype=np.float64)
    output = []
    n = len(pts_cam)
    for i in range(n):
        curr = pts_cam[i]
        prev = pts_cam[(i - 1) % n]
        curr_in = curr[2] >= z_near
        prev_in = prev[2] >= z_near
        if curr_in:
            if not prev_in:
                t = (z_near - prev[2]) / (curr[2] - prev[2])
                output.append(prev + t * (curr - prev))
            output.append(curr)
        elif prev_in:
            t = (z_near - prev[2]) / (curr[2] - prev[2])
            output.append(prev + t * (curr - prev))
    return np.array(output, dtype=np.float64) if output else np.empty((0, 3), dtype=np.float64)


def subdivide_polygon_edges(pts: np.ndarray, samples_per_edge: int = 8) -> np.ndarray:
    """Subdivide bordes de un polígono 3D para que cv2.projectPoints respete la curvatura radial."""
    if len(pts) < 2 or samples_per_edge <= 1:
        return pts
    out = []
    n = len(pts)
    for i in range(n):
        p0 = pts[i]
        p1 = pts[(i + 1) % n]
        for k in range(samples_per_edge):
            t = k / samples_per_edge
            out.append(p0 + t * (p1 - p0))
    return np.array(out, dtype=np.float64)


def reprojection_error_px(
    obj_pts: np.ndarray,
    img_pts: np.ndarray,
    rvec: np.ndarray,
    tvec: np.ndarray,
    K: np.ndarray,
    D: np.ndarray,
) -> float:
    proj, _ = cv2.projectPoints(
        np.asarray(obj_pts, dtype=np.float64).reshape(-1, 1, 3),
        np.asarray(rvec, dtype=np.float64),
        np.asarray(tvec, dtype=np.float64),
        K,
        D,
    )
    proj = proj.reshape(-1, 2)
    obs = np.asarray(img_pts, dtype=np.float64).reshape(-1, 2)
    return float(np.sqrt(np.mean(np.sum((proj - obs) ** 2, axis=1))))


def render_synthetic_distorted_scene(
    width: int,
    height: int,
    K: np.ndarray,
    D: np.ndarray,
    T_cam_marker: np.ndarray,
    marker_size: float = 0.15,
    marker_id: int = 0,
    dict_id: int = cv2.aruco.DICT_4X4_50,
    background_bgr: Optional[np.ndarray] = None,
) -> Tuple[np.ndarray, np.ndarray]:
    """Renderiza una escena sintética con marcador ArUco incluyendo distorsión óptica exacta.

    Genera la proyección ideal del plano Z=0 con homografía sobre una imagen plana de alta
    resolución y remapea cada píxel de la imagen final distorsionada usando undistortPoints
    para que la geometría distorsionada coincida a nivel subpíxel con cv2.projectPoints.
    """
    dictionary = get_dictionary(dict_id)
    marker_gray = generate_marker_image(dictionary, marker_id, 400, border_bits=1)
    # Margen blanco alrededor del marcador (quiet zone)
    pad = 60
    tile_size = marker_gray.shape[0] + 2 * pad
    tile = np.full((tile_size, tile_size, 3), 240, dtype=np.uint8)
    marker_bgr = cv2.cvtColor(marker_gray, cv2.COLOR_GRAY2BGR)
    tile[pad : pad + marker_gray.shape[0], pad : pad + marker_gray.shape[1]] = marker_bgr

    # Esquinas físicas del tile completo (con quiet zone) y del marcador real
    phys_pad = marker_size * (pad / marker_gray.shape[0])
    half_tile = marker_size / 2.0 + phys_pad
    tile_pts_3d = np.array(
        [
            [-half_tile, half_tile, 0.0],
            [half_tile, half_tile, 0.0],
            [half_tile, -half_tile, 0.0],
            [-half_tile, -half_tile, 0.0],
        ],
        dtype=np.float64,
    )
    tile_px = np.array(
        [[0.0, 0.0], [tile_size - 1, 0.0], [tile_size - 1, tile_size - 1], [0.0, tile_size - 1]],
        dtype=np.float64,
    )

    rvec, tvec = T_to_rvec_tvec(T_cam_marker)
    # Proyección SIN distorsión para construir la imagen ideal y luego aplicar distorsión exacta
    ideal_proj, _ = cv2.projectPoints(tile_pts_3d, rvec, tvec, K, np.zeros(5))
    ideal_proj = ideal_proj.reshape(4, 2)

    if background_bgr is None:
        ideal_img = np.full((height, width, 3), 180, dtype=np.uint8)
    else:
        ideal_img = background_bgr.copy()

    H_tile_to_ideal = cv2.getPerspectiveTransform(
        tile_px.astype(np.float32), ideal_proj.astype(np.float32)
    )
    warped = cv2.warpPerspective(
        tile,
        H_tile_to_ideal,
        (width, height),
        flags=cv2.INTER_LINEAR,
        borderMode=cv2.BORDER_TRANSPARENT,
    )
    mask_tile = np.full((tile_size, tile_size), 255, dtype=np.uint8)
    warped_mask = cv2.warpPerspective(mask_tile, H_tile_to_ideal, (width, height), flags=cv2.INTER_NEAREST)
    ideal_img[warped_mask > 0] = warped[warped_mask > 0]

    # Aplicar distorsión: para cada píxel (u_d, v_d) de la imagen final, hallar su posición ideal (u_u, v_u)
    if np.any(np.abs(D) > 1e-12):
        uu, vv = np.meshgrid(np.arange(width, dtype=np.float64), np.arange(height, dtype=np.float64))
        pts_d = np.stack([uu.ravel(), vv.ravel()], axis=1).reshape(-1, 1, 2)
        pts_u = cv2.undistortPoints(pts_d, K, D, P=K).reshape(height, width, 2)
        map_x = pts_u[:, :, 0].astype(np.float32)
        map_y = pts_u[:, :, 1].astype(np.float32)
        dist_img = cv2.remap(
            ideal_img, map_x, map_y, interpolation=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE
        )
    else:
        dist_img = ideal_img

    # Esquinas ground-truth exactas en imagen distorsionada
    obj_pts = marker_object_points(marker_size)
    gt_corners, _ = cv2.projectPoints(obj_pts, rvec, tvec, K, D)
    return dist_img, gt_corners.reshape(4, 2)


def _self_test() -> None:
    # 1. Verificar relación exacta entre R_ROS_FROM_CV y ROTACION_OPTICA de anda_sim/escena.py
    # En escena.py:44: ROTACION_OPTICA = Quaternion(x=-0.5, y=0.5, z=-0.5, w=0.5)
    # T_link_opt rota vectores del marco óptico al marco link (REP-103).
    q_ros_from_cv = rotmat_to_quat_xyzw(R_ROS_FROM_CV)
    q_expected = np.array([-0.5, 0.5, -0.5, 0.5], dtype=np.float64)
    assert np.allclose(q_ros_from_cv, q_expected, atol=1e-12) or np.allclose(
        q_ros_from_cv, -q_expected, atol=1e-12
    ), f"Mismatch: {q_ros_from_cv} vs {q_expected}"

    # 2. Verificar inversión SE(3)
    rvec = np.array([[0.3], [-0.5], [0.2]], dtype=np.float64)
    tvec = np.array([[0.15], [-0.42], [1.35]], dtype=np.float64)
    T = rvec_tvec_to_T(rvec, tvec)
    T_inv = invert_se3(T)
    assert np.allclose(T @ T_inv, np.eye(4), atol=1e-12)
    assert np.allclose(T_inv @ T, np.eye(4), atol=1e-12)

    # 3. Verificar recorte contra Z >= 0.05
    poly = np.array(
        [[-0.4, 0.2, -0.1], [0.4, 0.2, -0.1], [0.4, 0.2, 0.5], [-0.4, 0.2, 0.5]],
        dtype=np.float64,
    )
    clipped = clip_polygon_near_plane(poly, z_near=0.05)
    assert len(clipped) == 4
    assert np.all(clipped[:, 2] >= 0.05 - 1e-12)

    # 4. Verificar OpenGL <-> ROS
    assert np.allclose(R_ROS_FROM_GL @ R_GL_FROM_ROS, np.eye(3), atol=1e-12)
    print(
        f"[aruco_compat] OK | OpenCV={cv2.__version__} | 4.7+={is_opencv_47_plus()} | "
        f"q_link_opt={np.round(q_ros_from_cv, 6).tolist()}"
    )


if __name__ == "__main__":
    _self_test()

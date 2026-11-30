"""Utilidades matemáticas, compatibilidad OpenCV ArUco, IPPE_SQUARE y filtro 1-Euro SE(3)."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional, Sequence, Tuple

import cv2
import numpy as np


DICT_MAP = {
    "DICT_4X4_50": cv2.aruco.DICT_4X4_50,
    "DICT_4X4_100": cv2.aruco.DICT_4X4_100,
    "DICT_4X4_250": cv2.aruco.DICT_4X4_250,
    "DICT_4X4_1000": cv2.aruco.DICT_4X4_1000,
    "DICT_5X5_50": cv2.aruco.DICT_5X5_50,
    "DICT_5X5_100": cv2.aruco.DICT_5X5_100,
    "DICT_5X5_250": cv2.aruco.DICT_5X5_250,
    "DICT_6X6_50": cv2.aruco.DICT_6X6_50,
    "DICT_6X6_100": cv2.aruco.DICT_6X6_100,
    "DICT_6X6_250": cv2.aruco.DICT_6X6_250,
    "DICT_7X7_50": cv2.aruco.DICT_7X7_50,
}


@dataclass(frozen=True)
class PoseEstimate:
    """Resultado geométrico de un marcador cuadrado estimado mediante IPPE_SQUARE."""

    T_cam_marker: np.ndarray
    T_marker_cam: np.ndarray
    reproj_error_px: float
    ippe_ratio: float
    chosen_idx: int


def get_dictionary(dictionary_name: str = "DICT_4X4_50"):
    """Devuelve el diccionario ArUco a partir de su nombre estándar."""
    key = dictionary_name.strip().upper()
    if key not in DICT_MAP:
        supported = ", ".join(sorted(DICT_MAP))
        raise ValueError(f"Diccionario ArUco no soportado: {dictionary_name!r}. Opciones: {supported}")
    return cv2.aruco.getPredefinedDictionary(DICT_MAP[key])


def create_detector_parameters():
    """Crea parámetros del detector compatibles con OpenCV 4.6 y 4.7+."""
    if hasattr(cv2.aruco, "DetectorParameters_create"):
        params = cv2.aruco.DetectorParameters_create()
    else:
        params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return params


def create_aruco_detector(dictionary, parameters):
    """Construye el detector compatible con OpenCV 4.6 y 4.7+."""
    if hasattr(cv2.aruco, "ArucoDetector"):
        return cv2.aruco.ArucoDetector(dictionary, parameters)
    return (dictionary, parameters)


def detect_markers_compat(image: np.ndarray, detector_or_tuple):
    """Ejecuta detectMarkers en OpenCV 4.6 o ArucoDetector.detectMarkers en 4.7+."""
    if hasattr(cv2.aruco, "ArucoDetector") and isinstance(
        detector_or_tuple, cv2.aruco.ArucoDetector
    ):
        return detector_or_tuple.detectMarkers(image)
    dictionary, parameters = detector_or_tuple
    return cv2.aruco.detectMarkers(image, dictionary, parameters=parameters)


def generate_marker_image(
    dictionary, marker_id: int, side_pixels: int, border_bits: int = 1
) -> np.ndarray:
    """Genera una imagen binaria de marcador ArUco compatible con OpenCV 4.6 y 4.7+."""
    if hasattr(cv2.aruco, "generateImageMarker"):
        return cv2.aruco.generateImageMarker(
            dictionary, marker_id, side_pixels, borderBits=border_bits
        )
    return cv2.aruco.drawMarker(dictionary, marker_id, side_pixels, borderBits=border_bits)


def marker_object_points(marker_size_m: float) -> np.ndarray:
    """Esquinas 3D del marcador en su propio marco (Z=0, +X der, +Y arriba, +Z hacia cámara).

    El orden coincide con detectMarkers(): TL, TR, BR, BL.
    """
    half = float(marker_size_m) / 2.0
    return np.array(
        [
            [-half, half, 0.0],
            [half, half, 0.0],
            [half, -half, 0.0],
            [-half, -half, 0.0],
        ],
        dtype=np.float64,
    )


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
    """Invierte una matriz SE(3) validando ortogonalidad: T^-1 = [[R^T, -R^T t], [0, 1]]."""
    R = np.asarray(T[:3, :3], dtype=np.float64)
    t = np.asarray(T[:3, 3], dtype=np.float64)
    ortho_err = float(np.linalg.norm(R.T @ R - np.eye(3)))
    det_err = abs(float(np.linalg.det(R)) - 1.0)
    if ortho_err > 1e-6 or det_err > 1e-6:
        raise ValueError(f"Matriz no pertenece a SO(3): ortho_err={ortho_err}, det_err={det_err}")
    T_inv = np.eye(4, dtype=np.float64)
    T_inv[:3, :3] = R.T
    T_inv[:3, 3] = -R.T @ t
    return T_inv


def rotmat_to_quat_xyzw(R: np.ndarray) -> np.ndarray:
    """Convierte matriz de rotación 3x3 a cuaternión unitario [x, y, z, w] (método de Shepperd)."""
    R = np.asarray(R, dtype=np.float64)
    tr = float(np.trace(R))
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


def rotmat_to_euler_xyz_deg(R: np.ndarray) -> Tuple[float, float, float]:
    """Devuelve (roll_deg, pitch_deg, yaw_deg) según la convención extrínseca XYZ / intrínseca ZYX."""
    R = np.asarray(R, dtype=np.float64)
    roll = math.degrees(math.atan2(R[2, 1], R[2, 2]))
    pitch = math.degrees(math.asin(-float(np.clip(R[2, 0], -1.0, 1.0))))
    yaw = math.degrees(math.atan2(R[1, 0], R[0, 0]))
    return roll, pitch, yaw


def rotation_angle_deg(R_a: np.ndarray, R_b: np.ndarray) -> float:
    """Ángulo geodésico en grados entre dos matrices de rotación SO(3)."""
    dR = R_a.T @ R_b
    cos_theta = float(np.clip((np.trace(dR) - 1.0) * 0.5, -1.0, 1.0))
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


def _smoothing_factor(dt: float, cutoff: float) -> float:
    r = 2.0 * math.pi * cutoff * dt
    return r / (r + 1.0)


@dataclass
class OneEuroFilterScalar:
    """Filtro 1-Euro unidimensional (Casiez et al., CHI 2012)."""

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
    """Filtro 1-Euro en SE(3): traslación por eje y SLERP adaptativo en SO(3)."""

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
        for filt in self.pos_filters:
            filt.reset()
        self._q_prev = None
        self._omega_prev = 0.0
        self._last_t = None

    def update(self, T: np.ndarray, t_sec: float) -> np.ndarray:
        p = np.asarray(T[:3, 3], dtype=np.float64)
        q = rotmat_to_quat_xyzw(T[:3, :3])
        if self._last_t is None or t_sec <= self._last_t:
            p_hat = p.copy()
            q_hat = q.copy()
            for filt, val in zip(self.pos_filters, p):
                filt(float(val), 0.0)
            self._omega_prev = 0.0
        else:
            dt = t_sec - self._last_t
            p_hat = np.array(
                [filt(float(val), dt) for filt, val in zip(self.pos_filters, p)],
                dtype=np.float64,
            )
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


def select_ippe_disambiguated(
    rvecs: Sequence[np.ndarray],
    tvecs: Sequence[np.ndarray],
    reproj_errs: np.ndarray,
    T_prev: Optional[np.ndarray],
    ratio_threshold: float = 2.2,
) -> Optional[Tuple[np.ndarray, int, float, float]]:
    """Desambigua soluciones de SOLVEPNP_IPPE_SQUARE por cheiralidad y continuidad rotacional."""
    errs = np.asarray(reproj_errs, dtype=np.float64).ravel()
    candidates = []
    for idx, (rv, tv) in enumerate(zip(rvecs, tvecs)):
        if float(np.asarray(tv).reshape(3)[2]) <= 0.0:
            continue
        T_cand = rvec_tvec_to_T(rv, tv)
        err = float(errs[idx]) if idx < len(errs) else 0.0
        candidates.append((idx, T_cand, err))

    if not candidates:
        return None
    if len(candidates) == 1:
        idx, T_cand, err = candidates[0]
        return T_cand, idx, err, 999.0

    e1 = max(candidates[0][2], 1e-9)
    e2 = candidates[1][2]
    ratio = e2 / e1

    if ratio < ratio_threshold and T_prev is not None:
        best_cand = min(
            candidates,
            key=lambda cand: rotation_angle_deg(T_prev[:3, :3], cand[1][:3, :3]),
        )
        return best_cand[1], best_cand[0], best_cand[2], ratio

    idx, T_cand, err = candidates[0]
    return T_cand, idx, err, ratio


def estimate_marker_pose(
    corners_px: np.ndarray,
    marker_size_m: float,
    K: np.ndarray,
    D: np.ndarray,
    T_prev_cam_marker: Optional[np.ndarray] = None,
    ratio_threshold: float = 2.2,
) -> Optional[PoseEstimate]:
    """Estima T_cam_marker y T_marker_cam a partir de las 4 esquinas detectadas del marcador."""
    obj_pts = marker_object_points(marker_size_m)
    img_pts = np.asarray(corners_px, dtype=np.float64).reshape(4, 2)
    ret, rvecs, tvecs, reproj_errs = cv2.solvePnPGeneric(
        obj_pts,
        img_pts,
        np.asarray(K, dtype=np.float64).reshape(3, 3),
        np.asarray(D, dtype=np.float64),
        flags=cv2.SOLVEPNP_IPPE_SQUARE,
    )
    if not ret:
        return None

    selected = select_ippe_disambiguated(
        rvecs,
        tvecs,
        reproj_errs,
        T_prev=T_prev_cam_marker,
        ratio_threshold=ratio_threshold,
    )
    if selected is None:
        return None

    T_cam_marker, chosen_idx, reproj_err, ratio = selected
    T_marker_cam = invert_se3(T_cam_marker)
    return PoseEstimate(
        T_cam_marker=T_cam_marker,
        T_marker_cam=T_marker_cam,
        reproj_error_px=reproj_err,
        ippe_ratio=ratio,
        chosen_idx=chosen_idx,
    )

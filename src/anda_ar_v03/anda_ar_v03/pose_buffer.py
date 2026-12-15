"""Transformaciones de marcos, sincronización temporal 6DoF-RGB y rumbo de marcha."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from typing import Deque, Optional, Sequence, Tuple

from anda_ar_v03.calibration import AndaCalibrationConfig, DisplayOpticsCalibration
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


def head_forward_xy_from_rotmat(r_wg: np.ndarray) -> np.ndarray:
    """Rumbo horizontal de la cabeza (+X cuerpo) inmune a singularidad gimbal al mirar abajo.

    Usa (eje izquierdo +Y cuerpo) x (+Z mundo) = (r_wg[1,1], -r_wg[0,1]) cuando el eje izquierdo
    tiene proyección horizontal suficiente, cayendo a r_wg[:2, 0] si hay alabeo extremo.
    """
    left_xy = np.array([float(r_wg[0, 1]), float(r_wg[1, 1])], dtype=np.float64)
    if float(np.linalg.norm(left_xy)) > 0.25:
        fwd = np.array([left_xy[1], -left_xy[0]], dtype=np.float64)
    else:
        fwd = np.array([float(r_wg[0, 0]), float(r_wg[1, 0])], dtype=np.float64)
    n = float(np.linalg.norm(fwd))
    return (fwd / n) if n > 1e-6 else np.array([1.0, 0.0], dtype=np.float64)


def head_forward_xy_from_quat(quat_ros_xyzw: Sequence[float]) -> np.ndarray:
    """Rumbo horizontal de la cabeza desde cuaternión ROS REP-103."""
    return head_forward_xy_from_rotmat(quat_xyzw_to_rotmat(quat_ros_xyzw))


def _rot_x_gl(rad: float) -> np.ndarray:
    c, s = math.cos(rad), math.sin(rad)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]], dtype=np.float64)


def _rot_y_gl(rad: float) -> np.ndarray:
    c, s = math.cos(rad), math.sin(rad)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=np.float64)


def _rot_z_gl(rad: float) -> np.ndarray:
    c, s = math.cos(rad), math.sin(rad)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def clip_poly_near_z_gl(pts_cam_gl: np.ndarray, near_z: float = -0.15) -> np.ndarray:
    """Recorte Sutherland-Hodgman contra z <= near_z en coordenadas OpenGL de cámara."""
    pts = np.asarray(pts_cam_gl, dtype=np.float64).reshape(-1, 3)
    n = len(pts)
    if n < 3:
        return np.empty((0, 3), dtype=np.float64)
    out = []
    for i in range(n):
        cur = pts[i]
        nxt = pts[(i + 1) % n]
        cur_in = cur[2] <= near_z
        nxt_in = nxt[2] <= near_z
        if cur_in and nxt_in:
            out.append(nxt)
        elif cur_in and not nxt_in:
            t = (near_z - cur[2]) / (nxt[2] - cur[2])
            out.append(cur + t * (nxt - cur))
        elif not cur_in and nxt_in:
            t = (near_z - cur[2]) / (nxt[2] - cur[2])
            out.append(cur + t * (nxt - cur))
            out.append(nxt)
    return np.asarray(out, dtype=np.float64) if out else np.empty((0, 3), dtype=np.float64)


def display_camera_transform_gl(
    pos_glasses_ros: np.ndarray,
    quat_glasses_xyzw: np.ndarray,
    display_optics: Optional[DisplayOpticsCalibration] = None,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Devuelve (t_gl, r_wc_gl, r_disp_gl) equivalente al renderizador nativo AndaAR."""
    opt = display_optics or DisplayOpticsCalibration()
    t_gl = np.array(ros_point_to_gl(pos_glasses_ros), dtype=np.float64)
    x, y, z, w = normalize_quat_xyzw(quat_glasses_xyzw)
    # Inverso de gl_pose_to_ros: (-qz, -qx, qy, qw) -> GL [qw, qx, qy, qz] = [w, -y, z, -x]
    r_wc_ros = quat_xyzw_to_rotmat([x, y, z, w])
    # P_gl = M_ros2gl @ P_ros con M_ros2gl = [[0,-1,0],[0,0,1],[-1,0,0]]
    m_r2g = np.array([[0.0, -1.0, 0.0], [0.0, 0.0, 1.0], [-1.0, 0.0, 0.0]], dtype=np.float64)
    r_wc_gl = m_r2g @ r_wc_ros @ m_r2g.T
    r_disp = (
        _rot_z_gl(math.radians(opt.roll_offset_deg))
        @ _rot_x_gl(math.radians(opt.pitch_offset_deg))
        @ _rot_y_gl(math.radians(opt.yaw_offset_deg))
    )
    return t_gl, r_wc_gl, r_disp


def quad_visible_in_display(
    pts_world_ros: np.ndarray,
    pos_glasses_ros: np.ndarray,
    quat_glasses_xyzw: np.ndarray,
    display_optics: Optional[DisplayOpticsCalibration] = None,
    width: int = 1920,
    height: int = 1200,
    near_z: float = -0.15,
    cam_transform: Optional[Tuple[np.ndarray, np.ndarray, np.ndarray]] = None,
) -> bool:
    """Devuelve True si el polígono 3D en mundo ROS cae dentro del frustum OLED de las gafas."""
    opt = display_optics or DisplayOpticsCalibration()
    pts = np.asarray(pts_world_ros, dtype=np.float64).reshape(-1, 3)
    if len(pts) < 3:
        return False

    t_gl, r_wc_gl, r_disp = (
        cam_transform
        if cam_transform is not None
        else display_camera_transform_gl(pos_glasses_ros, quat_glasses_xyzw, opt)
    )
    pts_gl = np.column_stack([-pts[:, 1], pts[:, 2], -pts[:, 0]])
    cam_pts = ((pts_gl - t_gl) @ r_wc_gl) @ r_disp.T
    clipped = clip_poly_near_z_gl(cam_pts, near_z=near_z)
    if len(clipped) < 3:
        return False

    hfov_rad = math.radians(float(np.clip(opt.hfov_deg, 15.0, 110.0)))
    fx = (0.5 * float(width)) / math.tan(0.5 * hfov_rad)
    fy = fx
    cx = 0.5 * float(width) + float(opt.cx_offset_px)
    cy = 0.5 * float(height) + float(opt.cy_offset_px)

    inv_neg_z = 1.0 / (-clipped[:, 2])
    u = cx + fx * clipped[:, 0] * inv_neg_z
    v = cy + fy * clipped[:, 1] * inv_neg_z
    return bool(
        float(np.max(u)) >= 0.0
        and float(np.min(u)) <= float(width)
        and float(np.max(v)) >= 0.0
        and float(np.min(v)) <= float(height)
    )


def batch_quads_visible_in_display(
    corners_world_ros: np.ndarray,
    pos_glasses_ros: np.ndarray,
    quat_glasses_xyzw: np.ndarray,
    display_optics: Optional[DisplayOpticsCalibration] = None,
    width: int = 1920,
    height: int = 1200,
    near_z: float = -0.15,
    cam_transform: Optional[Tuple[np.ndarray, np.ndarray, np.ndarray]] = None,
) -> np.ndarray:
    """Evalúa en lote la visibilidad en el frustum OLED de N quads (N, 4, 3) ROS."""
    arr = np.asarray(corners_world_ros, dtype=np.float64)
    if arr.size == 0:
        return np.zeros(0, dtype=bool)
    arr = arr.reshape(-1, 4, 3)
    n_quads = len(arr)
    opt = display_optics or DisplayOpticsCalibration()
    tf = (
        cam_transform
        if cam_transform is not None
        else display_camera_transform_gl(pos_glasses_ros, quat_glasses_xyzw, opt)
    )
    t_gl, r_wc_gl, r_disp = tf

    pts_flat = arr.reshape(-1, 3)
    pts_gl = np.column_stack([-pts_flat[:, 1], pts_flat[:, 2], -pts_flat[:, 0]])
    cam_pts = ((pts_gl - t_gl) @ r_wc_gl) @ r_disp.T
    cam_q = cam_pts.reshape(n_quads, 4, 3)

    front = cam_q[:, :, 2] <= near_z
    all_front = front.all(axis=1)
    out = np.zeros(n_quads, dtype=bool)
    # Resolver con el camino de referencia los casos sensibles al orden de redondeo.
    scalar = (front.any(axis=1) & ~all_front) | np.any(
        np.abs(cam_q[:, :, 2] - near_z) <= 1e-12, axis=1
    )

    if np.any(all_front):
        hfov_rad = math.radians(float(np.clip(opt.hfov_deg, 15.0, 110.0)))
        fx = (0.5 * float(width)) / math.tan(0.5 * hfov_rad)
        fy = fx
        cx = 0.5 * float(width) + float(opt.cx_offset_px)
        cy = 0.5 * float(height) + float(opt.cy_offset_px)

        cf = cam_q[all_front]
        inv_neg_z = 1.0 / (-cf[:, :, 2])
        u = cx + fx * cf[:, :, 0] * inv_neg_z
        v = cy + fy * cf[:, :, 1] * inv_neg_z
        margins = np.column_stack((
            np.max(u, axis=1), float(width) - np.min(u, axis=1),
            np.max(v, axis=1), float(height) - np.min(v, axis=1),
        ))
        out[all_front] = (margins >= 0.0).all(axis=1)
        scalar[all_front] |= np.any(np.abs(margins) <= 1e-8, axis=1)

    for i in np.flatnonzero(scalar):
        out[i] = quad_visible_in_display(
            arr[i],
            pos_glasses_ros,
            quat_glasses_xyzw,
            opt,
            width=width,
            height=height,
            near_z=near_z,
            cam_transform=tf,
        )

    return out


def project_world_points_to_display(
    pts_world_ros: np.ndarray,
    pos_glasses_ros: np.ndarray,
    quat_glasses_xyzw: np.ndarray,
    display_optics: Optional[DisplayOpticsCalibration] = None,
    width: int = 1920,
    height: int = 1200,
    near_z: float = -0.15,
    cam_transform: Optional[Tuple[np.ndarray, np.ndarray, np.ndarray]] = None,
) -> Tuple[np.ndarray, np.ndarray]:
    """Proyecta puntos 3D ROS al lienzo OLED (u, v) con coordenadas Cocoa (y arriba) o píxeles."""
    opt = display_optics or DisplayOpticsCalibration()
    pts = np.asarray(pts_world_ros, dtype=np.float64).reshape(-1, 3)
    t_gl, r_wc_gl, r_disp = (
        cam_transform
        if cam_transform is not None
        else display_camera_transform_gl(pos_glasses_ros, quat_glasses_xyzw, opt)
    )
    pts_gl = np.column_stack([-pts[:, 1], pts[:, 2], -pts[:, 0]])
    cam_pts = ((pts_gl - t_gl) @ r_wc_gl) @ r_disp.T
    front = cam_pts[:, 2] <= near_z
    uv = np.full((len(pts), 2), np.nan, dtype=np.float64)
    if not np.any(front):
        return uv, front

    hfov_rad = math.radians(float(np.clip(opt.hfov_deg, 15.0, 110.0)))
    fx = (0.5 * float(width)) / math.tan(0.5 * hfov_rad)
    fy = fx
    cx = 0.5 * float(width) + float(opt.cx_offset_px)
    cy = 0.5 * float(height) + float(opt.cy_offset_px)
    inv_neg_z = 1.0 / (-cam_pts[front, 2])
    uv[front, 0] = cx + fx * cam_pts[front, 0] * inv_neg_z
    uv[front, 1] = cy + fy * cam_pts[front, 1] * inv_neg_z
    return uv, front


def quad_visible_in_rgb(
    pts_world_ros: np.ndarray,
    pos_glasses_ros: np.ndarray,
    quat_glasses_xyzw: np.ndarray,
    t_glasses_rgb: np.ndarray,
    r_glasses_rgb: np.ndarray,
    K: np.ndarray,
    D: Optional[np.ndarray],
    width: int,
    height: int,
) -> bool:
    """Devuelve True si el polígono 3D cae dentro de la vista RGB."""
    uv, front = project_world_points_to_rgb(
        pts_world_ros, pos_glasses_ros, quat_glasses_xyzw, t_glasses_rgb, r_glasses_rgb, K, D
    )
    if not np.all(front) or not np.all(np.isfinite(uv)):
        return False
    return bool(
        float(np.max(uv[:, 0])) >= 0.0
        and float(np.min(uv[:, 0])) <= float(width)
        and float(np.max(uv[:, 1])) >= 0.0
        and float(np.min(uv[:, 1])) <= float(height)
    )


def batch_floor_visibility(
    corners: np.ndarray,
    pos: np.ndarray,
    quat: np.ndarray,
    calibration: AndaCalibrationConfig,
    compute_rgb: bool = True,
    cam_transform: Optional[Tuple[np.ndarray, np.ndarray, np.ndarray]] = None,
    display_height: int = 1200,
) -> Tuple[np.ndarray, np.ndarray]:
    """Evalúa los frustums con una transformación por cámara y lote de cuadriláteros."""
    glasses = batch_quads_visible_in_display(
        corners,
        pos,
        quat,
        calibration.display_optics,
        width=1920,
        height=display_height,
        cam_transform=cam_transform,
    )
    if not compute_rgb or len(glasses) == 0:
        return glasses, np.zeros(len(glasses), dtype=bool)

    K, D = calibration.rgb_camera.intrinsics_for_size(640, 360)
    extrinsic = calibration.rgb_extrinsic
    rgb_uv, rgb_front = project_world_points_to_rgb(
        corners, pos, quat, extrinsic.translation_m, extrinsic.rotation_matrix(), K, D
    )
    rgb = _visible_quad_bounds(rgb_uv, rgb_front.reshape(-1, 4), 640, 360)
    return glasses, rgb


def _visible_quad_bounds(uv: np.ndarray, front: np.ndarray, width: int, height: int) -> np.ndarray:
    quads = uv.reshape(-1, 4, 2)
    return (
        front.all(axis=1)
        & np.isfinite(quads).all(axis=(1, 2))
        & (quads.max(axis=1) >= 0).all(axis=1)
        & (quads.min(axis=1) <= (width, height)).all(axis=1)
    )


def project_display_fov_to_rgb(
    pos_glasses_ros: np.ndarray,
    quat_glasses_xyzw: np.ndarray,
    z_floor_m: float,
    display_optics: Optional[DisplayOpticsCalibration],
    t_glasses_rgb: np.ndarray,
    r_glasses_rgb: np.ndarray,
    K: np.ndarray,
    D: Optional[np.ndarray],
    width_disp: int = 1920,
    height_disp: int = 1200,
) -> Optional[np.ndarray]:
    """Proyecta las esquinas del FOV de las gafas (intersectadas con el suelo o a 2.5m) al frame RGB."""
    opt = display_optics or DisplayOpticsCalibration()
    t_gl, r_wc_gl, r_disp = display_camera_transform_gl(pos_glasses_ros, quat_glasses_xyzw, opt)
    hfov_rad = math.radians(float(np.clip(opt.hfov_deg, 15.0, 110.0)))
    fx = (0.5 * float(width_disp)) / math.tan(0.5 * hfov_rad)
    fy = fx
    cx = 0.5 * float(width_disp) + float(opt.cx_offset_px)
    cy = 0.5 * float(height_disp) + float(opt.cy_offset_px)

    # En Cocoa Y va hacia arriba; para proyectar contorno basta tomar las 4 esquinas de la pantalla
    corners_px = [(0.0, 0.0), (float(width_disp), 0.0), (float(width_disp), float(height_disp)), (0.0, float(height_disp))]
    pts_w = []
    # M_gl2ros: x_ros = -z_gl, y_ros = -x_gl, z_ros = y_gl
    for u, v in corners_px:
        ray_disp = np.array([(u - cx) / fx, (v - cy) / fy, -1.0], dtype=np.float64)
        ray_disp /= float(np.linalg.norm(ray_disp))
        ray_gl = r_wc_gl @ (r_disp.T @ ray_disp)
        ray_ros = np.array([-ray_gl[2], -ray_gl[0], ray_gl[1]], dtype=np.float64)
        if ray_ros[2] < -0.05 and float(pos_glasses_ros[2]) > float(z_floor_m) + 0.05:
            t_hit = (float(z_floor_m) - float(pos_glasses_ros[2])) / float(ray_ros[2])
            t_hit = min(max(t_hit, 0.4), 8.0)
        else:
            t_hit = 2.5
        pts_w.append(np.asarray(pos_glasses_ros, dtype=np.float64) + t_hit * ray_ros)

    pts_arr = np.asarray(pts_w, dtype=np.float64)
    uv, front = project_world_points_to_rgb(
        pts_arr, pos_glasses_ros, quat_glasses_xyzw, t_glasses_rgb, r_glasses_rgb, K, D
    )
    if not np.all(front) or not np.all(np.isfinite(uv)):
        return None
    return uv


def _intersect_ray_with_floor_xy(
    origin_ros: np.ndarray,
    ray_ros: np.ndarray,
    z_floor_m: float,
    max_dist_m: float = 6.5,
) -> np.ndarray:
    """Intersecta un rayo 3D ROS con Z = z_floor_m o lo proyecta al horizonte a max_dist_m."""
    ox, oy, oz = float(origin_ros[0]), float(origin_ros[1]), float(origin_ros[2])
    rx, ry, rz = float(ray_ros[0]), float(ray_ros[1]), float(ray_ros[2])
    if rz < -1e-4 and oz > float(z_floor_m) + 0.05:
        t_hit = (float(z_floor_m) - oz) / rz
        t_hit = min(max(t_hit, 0.15), float(max_dist_m))
        return np.array([ox + t_hit * rx, oy + t_hit * ry], dtype=np.float64)
    horiz_n = math.hypot(rx, ry)
    if horiz_n > 1e-6:
        scale = float(max_dist_m) / horiz_n
        return np.array([ox + scale * rx, oy + scale * ry], dtype=np.float64)
    return np.array([ox, oy], dtype=np.float64)


def display_floor_near_bound_along_track(
    pos_glasses_ros: np.ndarray,
    quat_glasses_xyzw: np.ndarray,
    z_floor_m: float,
    track_heading_xy: np.ndarray,
    display_optics: Optional[DisplayOpticsCalibration] = None,
    width: int = 1920,
    height: int = 1200,
    bottom_margin_frac: float = 0.05,
    near_z: float = -0.15,
    cam_transform: Optional[Tuple[np.ndarray, np.ndarray, np.ndarray]] = None,
) -> Tuple[Optional[float], Optional[float]]:
    """Devuelve (d_lo, d_hi) en metros sobre la recta del suelo a lo largo de track_heading_xy dentro del frustum OLED."""
    opt = display_optics or DisplayOpticsCalibration()
    h_arr = np.asarray(track_heading_xy, dtype=np.float64).reshape(2)
    hn = float(np.linalg.norm(h_arr))
    if not math.isfinite(hn) or hn < 1e-9:
        return None, None
    h_u = h_arr / hn

    t_gl, r_wc_gl, r_disp = (
        cam_transform
        if cam_transform is not None
        else display_camera_transform_gl(pos_glasses_ros, quat_glasses_xyzw, opt)
    )
    hfov_rad = math.radians(float(np.clip(opt.hfov_deg, 15.0, 110.0)))
    fx = (0.5 * float(width)) / math.tan(0.5 * hfov_rad)
    fy = fx
    cx = 0.5 * float(width) + float(opt.cx_offset_px)
    cy = 0.5 * float(height) + float(opt.cy_offset_px)
    v_min = float(height) * float(np.clip(bottom_margin_frac, 0.0, 0.45))

    p0_gl = np.array([-float(pos_glasses_ros[1]), float(z_floor_m), -float(pos_glasses_ros[0])], dtype=np.float64)
    h_gl = np.array([-float(h_u[1]), 0.0, -float(h_u[0])], dtype=np.float64)
    c0 = ((p0_gl - t_gl) @ r_wc_gl) @ r_disp.T
    dc = (h_gl @ r_wc_gl) @ r_disp.T

    d_lo, d_hi = -2.0, 12.0
    inequalities = (
        (-dc[2], -c0[2] + float(near_z)),
        (fy * dc[1] + (v_min - cy) * dc[2], fy * c0[1] + (v_min - cy) * c0[2]),
        (-(fy * dc[1] + (float(height) - cy) * dc[2]), -(fy * c0[1] + (float(height) - cy) * c0[2])),
        (fx * dc[0] - cx * dc[2], fx * c0[0] - cx * c0[2]),
        (-(fx * dc[0] + (float(width) - cx) * dc[2]), -(fx * c0[0] + (float(width) - cx) * c0[2])),
    )
    for a, b in inequalities:
        if abs(a) < 1e-12:
            if b < 0.0:
                return None, None
        elif a > 0.0:
            d_lo = max(d_lo, -b / a)
        else:
            d_hi = min(d_hi, -b / a)

    if d_lo > d_hi:
        return None, None
    return float(d_lo), float(d_hi)


def project_display_floor_footprint_world(
    pos_glasses_ros: np.ndarray,
    quat_glasses_xyzw: np.ndarray,
    z_floor_m: float,
    display_optics: Optional[DisplayOpticsCalibration] = None,
    width_disp: int = 1920,
    height_disp: int = 1200,
    max_dist_m: float = 6.5,
) -> Optional[np.ndarray]:
    """Devuelve las 4 esquinas (4, 2) del área proyectable OLED en el suelo ROS XY ([0]->[1] es borde inferior)."""
    pos = np.asarray(pos_glasses_ros, dtype=np.float64).reshape(3)
    if float(pos[2]) <= float(z_floor_m) + 0.05:
        return None
    opt = display_optics or DisplayOpticsCalibration()
    _, r_wc_gl, r_disp = display_camera_transform_gl(pos, quat_glasses_xyzw, opt)
    hfov_rad = math.radians(float(np.clip(opt.hfov_deg, 15.0, 110.0)))
    fx = (0.5 * float(width_disp)) / math.tan(0.5 * hfov_rad)
    fy = fx
    cx = 0.5 * float(width_disp) + float(opt.cx_offset_px)
    cy = 0.5 * float(height_disp) + float(opt.cy_offset_px)

    corners_px = (
        (0.0, 0.0),
        (float(width_disp), 0.0),
        (float(width_disp), float(height_disp)),
        (0.0, float(height_disp)),
    )
    pts_xy = []
    for u, v in corners_px:
        ray_disp = np.array([(u - cx) / fx, (v - cy) / fy, -1.0], dtype=np.float64)
        ray_disp /= float(np.linalg.norm(ray_disp))
        ray_gl = r_wc_gl @ (r_disp.T @ ray_disp)
        ray_ros = np.array([-ray_gl[2], -ray_gl[0], ray_gl[1]], dtype=np.float64)
        pts_xy.append(_intersect_ray_with_floor_xy(pos, ray_ros, z_floor_m, max_dist_m=max_dist_m))
    return np.asarray(pts_xy, dtype=np.float64)


def project_rgb_floor_footprint_world(
    pos_glasses_ros: np.ndarray,
    quat_glasses_xyzw: np.ndarray,
    z_floor_m: float,
    t_glasses_rgb: np.ndarray,
    r_glasses_rgb: np.ndarray,
    K: np.ndarray,
    width: int = 640,
    height: int = 360,
    max_dist_m: float = 6.5,
) -> Optional[np.ndarray]:
    """Devuelve las 4 esquinas (4, 2) del FOV de la cámara RGB en el suelo ROS XY."""
    cam_pos_w, r_wc = compute_camera_world_pose(
        pos_glasses_ros, quat_glasses_xyzw, t_glasses_rgb, r_glasses_rgb
    )
    if float(cam_pos_w[2]) <= float(z_floor_m) + 0.05:
        return None
    fx, fy = float(K[0, 0]), float(K[1, 1])
    cx, cy = float(K[0, 2]), float(K[1, 2])
    if fx <= 1e-6 or fy <= 1e-6:
        return None

    corners_px = (
        (0.0, float(height)),
        (float(width), float(height)),
        (float(width), 0.0),
        (0.0, 0.0),
    )
    pts_xy = []
    for u, v in corners_px:
        ray_cam = np.array([(u - cx) / fx, (v - cy) / fy, 1.0], dtype=np.float64)
        ray_cam /= float(np.linalg.norm(ray_cam))
        ray_ros = r_wc @ ray_cam
        pts_xy.append(_intersect_ray_with_floor_xy(cam_pos_w, ray_ros, z_floor_m, max_dist_m=max_dist_m))
    return np.asarray(pts_xy, dtype=np.float64)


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

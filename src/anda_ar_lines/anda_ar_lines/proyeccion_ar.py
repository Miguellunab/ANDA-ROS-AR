"""Utilidades SE(3), recorte 3D de frustum, proyección y composición AR."""

from __future__ import annotations

import math
import re
from typing import List, Optional, Sequence, Tuple

import cv2
import numpy as np

from anda_ar_lines.corredor_plano import EstiloLineas, LineaMundo


_HEX_COLOR_RE = re.compile(r"^#[0-9a-fA-F]{6}$")


def parse_hex_color_bgr(hex_str: str) -> Tuple[int, int, int]:
    """Convierte '#RRGGBB' a tupla BGR (0..255) validando el formato."""
    if not isinstance(hex_str, str) or not _HEX_COLOR_RE.fullmatch(hex_str):
        raise ValueError(f"Color hexadecimal inválido: {hex_str!r}. Usa #RRGGBB.")
    r = int(hex_str[1:3], 16)
    g = int(hex_str[3:5], 16)
    b = int(hex_str[5:7], 16)
    return (b, g, r)


def parse_hex_color_rgb_norm(hex_str: str) -> Tuple[float, float, float]:
    """Convierte '#RRGGBB' a tupla RGB normalizada (0.0..1.0) para RViz."""
    b, g, r = parse_hex_color_bgr(hex_str)
    return (r / 255.0, g / 255.0, b / 255.0)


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


def pose_to_se3(pos_xyz: Sequence[float], quat_xyzw: Sequence[float]) -> np.ndarray:
    """Construye matriz homogénea SE(3) 4x4 a partir de traslación y cuaternión [x, y, z, w]."""
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = quat_xyzw_to_rotmat(quat_xyzw)
    T[:3, 3] = np.asarray(pos_xyz, dtype=np.float64).reshape(3)
    return T


def invert_se3(T: np.ndarray) -> np.ndarray:
    """Invierte una matriz SE(3) validando ortogonalidad: T^-1 = [[R^T, -R^T t], [0, 1]]."""
    R = np.asarray(T[:3, :3], dtype=np.float64)
    t = np.asarray(T[:3, 3], dtype=np.float64)
    ortho_err = float(np.linalg.norm(R.T @ R - np.eye(3)))
    det_err = abs(float(np.linalg.det(R)) - 1.0)
    if ortho_err > 1e-5 or det_err > 1e-5:
        raise ValueError(f"Matriz no pertenece a SO(3): ortho_err={ortho_err}, det_err={det_err}")
    T_inv = np.eye(4, dtype=np.float64)
    T_inv[:3, :3] = R.T
    T_inv[:3, 3] = -R.T @ t
    return T_inv


def T_to_rvec_tvec(T: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Convierte matriz homogénea SE(3) 4x4 a (rvec, tvec) para OpenCV."""
    rvec, _ = cv2.Rodrigues(np.asarray(T[:3, :3], dtype=np.float64))
    tvec = np.asarray(T[:3, 3], dtype=np.float64).reshape(3, 1)
    return rvec, tvec


def clip_polygon_halfspace(pts: np.ndarray, normal: np.ndarray, d: float) -> np.ndarray:
    """Recorta un polígono 3D (Sutherland-Hodgman) conservando `normal · p + d >= 0`."""
    if len(pts) == 0:
        return np.empty((0, 3), dtype=np.float64)
    n = len(pts)
    output: List[np.ndarray] = []
    for i in range(n):
        curr = pts[i]
        prev = pts[(i - 1) % n]
        dc = float(np.dot(normal, curr) + d)
        dp = float(np.dot(normal, prev) + d)
        curr_in = dc >= 0.0
        prev_in = dp >= 0.0
        if curr_in:
            if not prev_in:
                denom = dc - dp
                if abs(denom) > 1e-12:
                    t = -dp / denom
                    output.append(prev + t * (curr - prev))
            output.append(curr)
        elif prev_in:
            denom = dc - dp
            if abs(denom) > 1e-12:
                t = -dp / denom
                output.append(prev + t * (curr - prev))
    return np.asarray(output, dtype=np.float64) if output else np.empty((0, 3), dtype=np.float64)


def _max_monotonic_radius(D: Optional[np.ndarray]) -> Optional[float]:
    """Estima el radio normalizado máximo donde la distorsión radial sigue siendo monótona."""
    if D is None or len(D) < 2:
        return None
    d = np.asarray(D, dtype=np.float64).ravel()
    k1 = float(d[0])
    k2 = float(d[1])
    k3 = float(d[4]) if len(d) >= 5 else 0.0
    if k1 >= 0.0 and k2 >= 0.0 and k3 >= 0.0:
        return None
    r_grid = np.linspace(0.05, 3.0, 296)
    r2 = r_grid * r_grid
    deriv = 1.0 + 3.0 * k1 * r2 + 5.0 * k2 * (r2 * r2) + 7.0 * k3 * (r2 * r2 * r2)
    bad = np.flatnonzero(deriv <= 0.15)
    if len(bad) == 0:
        return None
    return float(r_grid[bad[0]]) * 0.90


def compute_frustum_tangents(
    K: np.ndarray,
    D: Optional[np.ndarray],
    width: int,
    height: int,
    margin: float = 0.15,
) -> Tuple[float, float, float, float]:
    """Calcula límites normalizados (x_min, x_max, y_min, y_max) para recorte seguro de frustum.

    Combina las esquinas reales de la imagen sin distorsionar con un margen acotado
    dentro de la región monótona de distorsión radial para evitar plegamientos (fold-back).
    """
    K_arr = np.asarray(K, dtype=np.float64).reshape(3, 3)
    w = max(2, int(width))
    h = max(2, int(height))

    us = np.linspace(0.0, float(w - 1), 5)
    vs = np.linspace(0.0, float(h - 1), 5)
    border_pts = []
    for u in us:
        border_pts.append([u, 0.0])
        border_pts.append([u, float(h - 1)])
    for v in vs[1:-1]:
        border_pts.append([0.0, v])
        border_pts.append([float(w - 1), v])
    pts_px = np.asarray(border_pts, dtype=np.float64).reshape(-1, 1, 2)

    D_arr = (
        np.zeros(5, dtype=np.float64)
        if D is None or len(D) == 0
        else np.asarray(D, dtype=np.float64)
    )
    if np.any(np.abs(D_arr) > 1e-12):
        undist = cv2.undistortPoints(pts_px, K_arr, D_arr).reshape(-1, 2)
    else:
        fx, fy = float(K_arr[0, 0]), float(K_arr[1, 1])
        cx, cy = float(K_arr[0, 2]), float(K_arr[1, 2])
        pts_flat = pts_px.reshape(-1, 2)
        undist = np.column_stack([(pts_flat[:, 0] - cx) / fx, (pts_flat[:, 1] - cy) / fy])

    x0, y0 = np.min(undist, axis=0)
    x1, y1 = np.max(undist, axis=0)
    span_x = max(1e-3, float(x1 - x0))
    span_y = max(1e-3, float(y1 - y0))

    r_corner = float(math.hypot(max(abs(x0), abs(x1)), max(abs(y0), abs(y1))))
    r_mono = _max_monotonic_radius(D_arr)
    eff_margin = float(margin)

    if r_mono is not None:
        r_safe = max(r_mono, r_corner * 1.02)
        # Escalar el margen si la expansión supera la zona monótona segura.
        while eff_margin > 0.0:
            cand_x = max(abs(x0 - eff_margin * span_x), abs(x1 + eff_margin * span_x))
            cand_y = max(abs(y0 - eff_margin * span_y), abs(y1 + eff_margin * span_y))
            if math.hypot(cand_x, cand_y) <= r_safe:
                break
            eff_margin *= 0.7
            if eff_margin < 0.01:
                eff_margin = 0.0
                break

    return (
        float(x0 - eff_margin * span_x),
        float(x1 + eff_margin * span_x),
        float(y0 - eff_margin * span_y),
        float(y1 + eff_margin * span_y),
    )


def clip_polygon_frustum(
    pts_cam: np.ndarray,
    frustum_bounds: Tuple[float, float, float, float],
    z_near: float = 0.05,
) -> np.ndarray:
    """Recorta un polígono 3D en marco cámara contra Z >= z_near y los 4 planos laterales."""
    x_min, x_max, y_min, y_max = frustum_bounds
    pts = clip_polygon_halfspace(
        np.asarray(pts_cam, dtype=np.float64),
        np.array([0.0, 0.0, 1.0], dtype=np.float64),
        -float(z_near),
    )
    if len(pts) < 3:
        return np.empty((0, 3), dtype=np.float64)

    planes = (
        np.array([1.0, 0.0, -x_min], dtype=np.float64),
        np.array([-1.0, 0.0, x_max], dtype=np.float64),
        np.array([0.0, 1.0, -y_min], dtype=np.float64),
        np.array([0.0, -1.0, y_max], dtype=np.float64),
    )
    for normal in planes:
        pts = clip_polygon_halfspace(pts, normal, 0.0)
        if len(pts) < 3:
            return np.empty((0, 3), dtype=np.float64)
    return pts


def subdivide_polygon_edges(pts: np.ndarray, samples_per_edge: int = 8) -> np.ndarray:
    """Subdivide bordes de un polígono 3D para que cv2.projectPoints siga la distorsión radial."""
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
    return np.asarray(out, dtype=np.float64)


def project_world_lines(
    lineas: Sequence[LineaMundo],
    T_world_cam: np.ndarray,
    K: np.ndarray,
    D: Optional[np.ndarray],
    width: int,
    height: int,
    z_near: float = 0.05,
    samples_per_edge: int = 8,
    frustum_bounds: Optional[Tuple[float, float, float, float]] = None,
) -> List[Optional[np.ndarray]]:
    """Proyecta líneas 3D del mundo sobre el plano de imagen aplicando recorte por frustum."""
    K_arr = np.asarray(K, dtype=np.float64).reshape(3, 3)
    D_arr = (
        np.zeros(5, dtype=np.float64)
        if D is None or len(D) == 0
        else np.asarray(D, dtype=np.float64)
    )
    bounds = (
        frustum_bounds
        if frustum_bounds is not None
        else compute_frustum_tangents(K_arr, D_arr, width, height)
    )

    T_cam_world = invert_se3(T_world_cam)
    R_cw = T_cam_world[:3, :3]
    t_cw = T_cam_world[:3, 3]
    zeros = np.zeros((3, 1), dtype=np.float64)

    projected: List[Optional[np.ndarray]] = []
    for linea in lineas:
        pts_cam = (R_cw @ linea.esquinas_mundo.T).T + t_cw
        clipped = clip_polygon_frustum(pts_cam, bounds, z_near=z_near)
        if len(clipped) < 3:
            projected.append(None)
            continue
        dense = subdivide_polygon_edges(clipped, samples_per_edge=samples_per_edge)
        uv, _ = cv2.projectPoints(dense, zeros, zeros, K_arr, D_arr)
        uv_pts = uv.reshape(-1, 2)
        if len(uv_pts) < 3 or not np.all(np.isfinite(uv_pts)):
            projected.append(None)
            continue
        projected.append(uv_pts)
    return projected


def _draw_hud_panel(
    bgr: np.ndarray,
    lines: Sequence[Tuple[str, Tuple[int, int, int]]],
    origin: Tuple[int, int] = (10, 10),
) -> None:
    """Dibuja un panel oscuro semitransparente con texto legible sobre BGR."""
    font = cv2.FONT_HERSHEY_SIMPLEX
    scale = 0.48
    thickness = 1
    line_h = 19
    pad_x = 10
    pad_y = 8
    max_w = max(cv2.getTextSize(text, font, scale, thickness)[0][0] for text, _ in lines)
    box_w = max_w + 2 * pad_x
    box_h = len(lines) * line_h + 2 * pad_y - 4

    x0, y0 = origin
    x1 = min(bgr.shape[1], x0 + box_w)
    y1 = min(bgr.shape[0], y0 + box_h)
    if x1 <= x0 or y1 <= y0:
        return
    roi = bgr[y0:y1, x0:x1]
    overlay = np.full_like(roi, (18, 18, 18))
    cv2.addWeighted(overlay, 0.72, roi, 0.28, 0.0, dst=roi)
    cv2.rectangle(bgr, (x0, y0), (x1 - 1, y1 - 1), (80, 80, 80), 1)

    for idx, (text, color) in enumerate(lines):
        y_text = y0 + pad_y + 13 + idx * line_h
        cv2.putText(bgr, text, (x0 + pad_x, y_text), font, scale, color, thickness, cv2.LINE_AA)


def render_augmented_frame(
    bgr: np.ndarray,
    lineas: Sequence[LineaMundo],
    estilo: EstiloLineas,
    tracking_valid: bool,
    T_world_cam: Optional[np.ndarray],
    K: Optional[np.ndarray],
    D: Optional[np.ndarray],
    color_bgr: Tuple[int, int, int] = (40, 220, 40),
    opacity: float = 0.75,
    mirror: bool = False,
    show_hud: bool = True,
    show_axes: bool = False,
    axis_length: float = 0.09,
    z_near: float = 0.05,
    samples_per_edge: int = 8,
    frustum_bounds: Optional[Tuple[float, float, float, float]] = None,
    status_reason: str = "",
) -> Tuple[np.ndarray, int]:
    """Compone las líneas ancladas sobre el fotograma BGR y aplica espejo visual opcional."""
    canvas = bgr.copy()
    h, w = canvas.shape[:2]
    visible_count = 0
    alpha = float(np.clip(opacity, 0.0, 1.0))

    can_project = (
        tracking_valid
        and T_world_cam is not None
        and K is not None
        and float(K[0, 0]) > 0.0
    )
    if can_project:
        polys = project_world_lines(
            lineas,
            T_world_cam,
            K,
            D,
            width=w,
            height=h,
            z_near=z_near,
            samples_per_edge=samples_per_edge,
            frustum_bounds=frustum_bounds,
        )
        valid_polys = [p for p in polys if p is not None and len(p) >= 3]
        visible_count = len(valid_polys)

        if valid_polys and alpha > 0.0:
            overlay = canvas.copy()
            border_bgr = tuple(max(0, int(c * 0.65)) for c in color_bgr)
            limit = 16384
            for poly in valid_polys:
                pts = np.clip(np.round(poly), -limit, limit).astype(np.int32).reshape(-1, 1, 2)
                cv2.fillPoly(overlay, [pts], color_bgr)
                cv2.polylines(overlay, [pts], isClosed=True, color=border_bgr, thickness=1, lineType=cv2.LINE_AA)
            cv2.addWeighted(overlay, alpha, canvas, 1.0 - alpha, 0.0, dst=canvas)

        if show_axes:
            D_arr = (
                np.zeros(5, dtype=np.float64)
                if D is None or len(D) == 0
                else np.asarray(D, dtype=np.float64)
            )
            T_cam_world = invert_se3(T_world_cam)
            rvec, tvec = T_to_rvec_tvec(T_cam_world)
            cv2.drawFrameAxes(canvas, K, D_arr, rvec, tvec, float(axis_length), 2)

    if mirror:
        canvas = cv2.flip(canvas, 1)

    if show_hud:
        espejo_tag = " | ESPEJO: ON" if mirror else ""
        if can_project:
            hud_lines = [
                (f"ANCLAJE ANDA: VALIDO ({visible_count}/{len(lineas)} visibles){espejo_tag}", (90, 240, 90)),
                (
                    f"Paso: {estilo.cantidad}x {estilo.longitud_m:.2f}m | sep={estilo.separacion_m:.2f}m | "
                    f"grosor={estilo.grosor_m * 100:.1f}cm",
                    (235, 235, 235),
                ),
            ]
        else:
            motivo = status_reason or "sin seguimiento"
            hud_lines = [
                (f"ANCLAJE ANDA: SIN SEGUIMIENTO ({motivo}){espejo_tag}", (80, 90, 255)),
                ("Lineas ocultas hasta recuperar referencia espacial", (220, 220, 220)),
            ]
        _draw_hud_panel(canvas, hud_lines, origin=(10, 10))

    return canvas, visible_count

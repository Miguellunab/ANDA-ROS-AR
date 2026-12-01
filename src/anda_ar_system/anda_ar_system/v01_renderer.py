"""Renderizado AR de líneas planificadas, mapa superior de planificación y vista debug."""

from __future__ import annotations

from typing import Optional, Sequence, Tuple

import cv2
import numpy as np

from anda_ar_lines.corredor_plano import LineaMundo
from anda_ar_lines.proyeccion_ar import (
    _draw_hud_panel,
    T_to_rvec_tvec,
    invert_se3,
    project_world_lines,
)
from anda_ar_occupancy.occupancy_renderer import (
    COLOR_AXIS_X_BGR,
    COLOR_AXIS_Y_BGR,
    COLOR_CAMERA_LOST_BGR,
    COLOR_CAMERA_VALID_BGR,
    COLOR_FREE_CONFIRMED_BGR,
    COLOR_GRID_MAJOR_BGR,
    COLOR_GRID_MINOR_BGR,
    COLOR_OBSTACLE_CONTACT_BGR,
    COLOR_OCCLUDED_BGR,
    COLOR_PANEL_BGR,
    COLOR_PERSON_CONTACT_BGR,
    COLOR_UNKNOWN_BGR,
    COLOR_WALL_CONTACT_BGR,
)
from anda_ar_system.environment_adapter import OccupancyGridAdapter


def _draw_poly_with_alpha(
    canvas: np.ndarray,
    pts: np.ndarray,
    color_bgr: Tuple[int, int, int],
    border_bgr: Tuple[int, int, int],
    alpha: float,
) -> None:
    """Dibuja un polígono semitransparente operando solo sobre su ROI acotado."""
    a = float(np.clip(alpha, 0.0, 1.0))
    if a <= 0.0:
        return
    h, w = canvas.shape[:2]
    xs = pts[:, 0, 0]
    ys = pts[:, 0, 1]
    x0 = max(0, int(np.min(xs)) - 2)
    y0 = max(0, int(np.min(ys)) - 2)
    x1 = min(w, int(np.max(xs)) + 3)
    y1 = min(h, int(np.max(ys)) + 3)
    if x1 <= x0 or y1 <= y0:
        return
    roi = canvas[y0:y1, x0:x1]
    local_pts = pts.copy()
    local_pts[:, 0, 0] -= x0
    local_pts[:, 0, 1] -= y0
    overlay = roi.copy()
    cv2.fillPoly(overlay, [local_pts], color_bgr)
    cv2.polylines(overlay, [local_pts], isClosed=True, color=border_bgr, thickness=1, lineType=cv2.LINE_AA)
    cv2.addWeighted(overlay, a, roi, 1.0 - a, 0.0, dst=roi)


def render_v01_augmented_frame(
    bgr: np.ndarray,
    lineas_mundo: Sequence[LineaMundo],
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
    status_code: str = "active",
    status_detail: str = "",
    free_area_m2: float = 0.0,
    estilo_summary: str = "",
) -> Tuple[np.ndarray, int]:
    """Compone líneas dinámicas con opacidad individual y modo espejo visual opcional."""
    canvas = bgr.copy()
    h, w = canvas.shape[:2]
    visible_count = 0
    base_alpha = float(np.clip(opacity, 0.0, 1.0))

    can_project = (
        tracking_valid
        and T_world_cam is not None
        and K is not None
        and float(K[0, 0]) > 0.0
    )

    if can_project and lineas_mundo:
        polys = project_world_lines(
            lineas_mundo,
            T_world_cam,
            K,
            D,
            width=w,
            height=h,
            z_near=z_near,
            samples_per_edge=samples_per_edge,
            frustum_bounds=frustum_bounds,
        )
        border_bgr = tuple(max(0, int(c * 0.65)) for c in color_bgr)
        limit = 16384
        solid_pts = []
        fade_items = []

        for linea, poly in zip(lineas_mundo, polys):
            if poly is None or len(poly) < 3 or linea.opacidad <= 0.0:
                continue
            pts = np.clip(np.round(poly), -limit, limit).astype(np.int32).reshape(-1, 1, 2)
            visible_count += 1
            if base_alpha <= 0.0:
                continue
            if linea.opacidad >= 0.98:
                solid_pts.append(pts)
            else:
                fade_items.append((pts, base_alpha * float(np.clip(linea.opacidad, 0.0, 1.0))))

        if solid_pts and base_alpha > 0.0:
            overlay = canvas.copy()
            for pts in solid_pts:
                cv2.fillPoly(overlay, [pts], color_bgr)
                cv2.polylines(overlay, [pts], isClosed=True, color=border_bgr, thickness=1, lineType=cv2.LINE_AA)
            cv2.addWeighted(overlay, base_alpha, canvas, 1.0 - base_alpha, 0.0, dst=canvas)

        for pts, line_alpha in fade_items:
            _draw_poly_with_alpha(canvas, pts, color_bgr, border_bgr, line_alpha)

    if can_project and show_axes:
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
        detail = status_detail or status_code
        if status_code == "active":
            title = f"ANDA V0.1: ACTIVO ({visible_count}/{len(lineas_mundo)} visibles){espejo_tag}"
            title_color = (90, 240, 90)
        elif status_code == "waiting_map":
            title = f"ANDA V0.1: ESPERANDO MAPA ({detail}){espejo_tag}"
            title_color = (60, 210, 250)
        elif status_code == "no_safe_floor":
            title = f"ANDA V0.1: SIN SUELO SEGURO ({detail}){espejo_tag}"
            title_color = (60, 210, 250)
        else:
            title = f"ANDA V0.1: INACTIVO ({detail}){espejo_tag}"
            title_color = (80, 90, 255)

        sub = f"Suelo libre: {free_area_m2:.2f} m2"
        if estilo_summary:
            sub = f"{sub} | {estilo_summary}"
        _draw_hud_panel(canvas, [(title, title_color), (sub, (230, 230, 230))], origin=(10, 10))

    return canvas, visible_count


def _world_to_pixel(
    x_m: float,
    y_m: float,
    origin_x: float,
    origin_y: float,
    width_m: float,
    height_m: float,
    map_size_px: int,
    top_offset_px: int,
) -> Tuple[int, int]:
    px = int(round((float(x_m) - origin_x) / width_m * map_size_px))
    py = top_offset_px + int(round((1.0 - (float(y_m) - origin_y) / height_m) * map_size_px))
    return px, py


def render_plan_map_bgr(
    adapter: Optional[OccupancyGridAdapter],
    lineas_mundo: Sequence[LineaMundo],
    camera_xyz: Optional[Tuple[float, float, float]],
    camera_fwd_xy: Optional[Tuple[float, float]],
    tracking_valid: bool,
    status_text: str,
    map_size_px: int = 520,
) -> np.ndarray:
    """Genera vista superior del mapa de ocupación con líneas planificadas superpuestas."""
    size = max(320, int(map_size_px))
    hud_h = 56
    total_h = hud_h + size
    canvas = np.full((total_h, size, 3), COLOR_PANEL_BGR, dtype=np.uint8)

    if adapter is None or adapter.rows == 0 or adapter.cols == 0:
        cv2.putText(
            canvas,
            "Esperando /anda/occupancy_map...",
            (20, hud_h + size // 2),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (200, 200, 200),
            1,
            cv2.LINE_AA,
        )
        cv2.putText(
            canvas,
            status_text,
            (12, 32),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.48,
            (90, 210, 250),
            1,
            cv2.LINE_AA,
        )
        return canvas

    g = adapter.grid_2d
    cell_bgr = np.full((adapter.rows, adapter.cols, 3), COLOR_UNKNOWN_BGR, dtype=np.uint8)
    cell_bgr[g == 0] = COLOR_FREE_CONFIRMED_BGR
    cell_bgr[(g > 0) & (g < adapter.occupied_threshold)] = COLOR_OCCLUDED_BGR
    cell_bgr[(g >= adapter.occupied_threshold) & (g < 95)] = COLOR_OBSTACLE_CONTACT_BGR
    cell_bgr[g == 95] = COLOR_WALL_CONTACT_BGR
    cell_bgr[g >= 100] = COLOR_PERSON_CONTACT_BGR

    cell_top_up = np.flipud(cell_bgr)
    canvas[hud_h : hud_h + size, :] = cv2.resize(cell_top_up, (size, size), interpolation=cv2.INTER_NEAREST)

    width_m = adapter.cols * adapter.resolution_m
    height_m = adapter.rows * adapter.resolution_m
    ox, oy = adapter.origin_x, adapter.origin_y

    step = 0.5
    for i in range(int(round(width_m / step)) + 1):
        xm = ox + i * step
        is_major = abs(xm - round(xm)) < 1e-6
        px, _ = _world_to_pixel(xm, oy, ox, oy, width_m, height_m, size, hud_h)
        px = min(size - 1, max(0, px))
        cv2.line(canvas, (px, hud_h), (px, hud_h + size - 1), COLOR_GRID_MAJOR_BGR if is_major else COLOR_GRID_MINOR_BGR, 1)

    for j in range(int(round(height_m / step)) + 1):
        ym = oy + j * step
        is_major = abs(ym - round(ym)) < 1e-6
        _, py = _world_to_pixel(ox, ym, ox, oy, width_m, height_m, size, hud_h)
        py = min(hud_h + size - 1, max(hud_h, py))
        cv2.line(canvas, (0, py), (size - 1, py), COLOR_GRID_MAJOR_BGR if is_major else COLOR_GRID_MINOR_BGR, 1)

    if ox <= 0.0 <= ox + width_m and oy <= 0.0 <= oy + height_m:
        px0, py0 = _world_to_pixel(0.0, 0.0, ox, oy, width_m, height_m, size, hud_h)
        px_x, py_x = _world_to_pixel(0.30, 0.0, ox, oy, width_m, height_m, size, hud_h)
        px_y, py_y = _world_to_pixel(0.0, 0.30, ox, oy, width_m, height_m, size, hud_h)
        cv2.arrowedLine(canvas, (px0, py0), (px_x, py_x), COLOR_AXIS_X_BGR, 2, tipLength=0.22)
        cv2.arrowedLine(canvas, (px0, py0), (px_y, py_y), COLOR_AXIS_Y_BGR, 2, tipLength=0.22)

    if lineas_mundo:
        for linea in lineas_mundo:
            pts_px = np.array(
                [
                    _world_to_pixel(p[0], p[1], ox, oy, width_m, height_m, size, hud_h)
                    for p in linea.esquinas_mundo
                ],
                dtype=np.int32,
            ).reshape(-1, 1, 2)
            _draw_poly_with_alpha(
                canvas,
                pts_px,
                (40, 235, 40),
                (180, 255, 180),
                0.75 * float(np.clip(linea.opacidad, 0.0, 1.0)),
            )

    if camera_xyz is not None:
        cpx, cpy = _world_to_pixel(camera_xyz[0], camera_xyz[1], ox, oy, width_m, height_m, size, hud_h)
        cam_col = COLOR_CAMERA_VALID_BGR if tracking_valid else COLOR_CAMERA_LOST_BGR
        if 0 <= cpx < size and hud_h <= cpy < hud_h + size:
            cv2.circle(canvas, (cpx, cpy), 6, cam_col, -1, cv2.LINE_AA)
            cv2.circle(canvas, (cpx, cpy), 8, (245, 245, 245), 1, cv2.LINE_AA)
            if camera_fwd_xy is not None:
                tip = _world_to_pixel(
                    camera_xyz[0] + camera_fwd_xy[0] * 0.40,
                    camera_xyz[1] + camera_fwd_xy[1] * 0.40,
                    ox,
                    oy,
                    width_m,
                    height_m,
                    size,
                    hud_h,
                )
                cv2.arrowedLine(canvas, (cpx, cpy), tip, cam_col, 2, cv2.LINE_AA, tipLength=0.28)

    summary = adapter.state_summary()
    cv2.putText(
        canvas,
        status_text,
        (12, 22),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.46,
        (90, 240, 90) if lineas_mundo else (90, 210, 250),
        1,
        cv2.LINE_AA,
    )
    cv2.putText(
        canvas,
        f"Libre:{summary['free_area_m2']:.2f}m2 | Obs:{summary['obstacle']} Par:{summary['wall']} Per:{summary['person']} | Lineas:{len(lineas_mundo)}",
        (12, 44),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.41,
        (220, 220, 220),
        1,
        cv2.LINE_AA,
    )
    return canvas


def _fit_panel(img_bgr: Optional[np.ndarray], w: int, h: int, title: str, placeholder: str) -> np.ndarray:
    """Ajusta una imagen al tamaño del cuadrante manteniendo proporción con barra de título."""
    panel = np.full((h, w, 3), COLOR_PANEL_BGR, dtype=np.uint8)
    title_h = 26
    cv2.rectangle(panel, (0, 0), (w - 1, title_h), (34, 34, 34), -1)
    cv2.putText(panel, title, (10, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (235, 235, 235), 1, cv2.LINE_AA)

    body_h = h - title_h
    if img_bgr is None or img_bgr.size == 0:
        cv2.putText(panel, placeholder, (16, title_h + body_h // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (160, 160, 160), 1, cv2.LINE_AA)
    else:
        ih, iw = img_bgr.shape[:2]
        scale = min(w / float(iw), body_h / float(ih))
        nw = max(1, int(round(iw * scale)))
        nh = max(1, int(round(ih * scale)))
        resized = cv2.resize(img_bgr, (nw, nh), interpolation=cv2.INTER_AREA if scale < 1.0 else cv2.INTER_LINEAR)
        x0 = (w - nw) // 2
        y0 = title_h + (body_h - nh) // 2
        panel[y0 : y0 + nh, x0 : x0 + nw] = resized

    cv2.rectangle(panel, (0, 0), (w - 1, h - 1), (85, 85, 85), 1)
    return panel


def compose_debug_view_rgb(
    seg_bgr: Optional[np.ndarray],
    aruco_bgr: Optional[np.ndarray],
    plan_map_bgr: Optional[np.ndarray],
    telemetry_lines: Sequence[Tuple[str, Tuple[int, int, int]]],
    quad_w: int = 480,
    quad_h: int = 360,
) -> np.ndarray:
    """Compone el mosaico 2x2 de depuración en `rgb8`."""
    tl = _fit_panel(seg_bgr, quad_w, quad_h, "1. Segmentacion Semantica", "Esperando /anda/image_segmentation...")
    tr = _fit_panel(aruco_bgr, quad_w, quad_h, "2. Seguimiento ArUco 6DoF", "Esperando /anda/image_debug...")
    bl = _fit_panel(plan_map_bgr, quad_w, quad_h, "3. Ocupacion + Lineas Planificadas", "Esperando mapa de ocupacion...")

    br = np.full((quad_h, quad_w, 3), COLOR_PANEL_BGR, dtype=np.uint8)
    cv2.rectangle(br, (0, 0), (quad_w - 1, 26), (34, 34, 34), -1)
    cv2.putText(br, "4. Telemetria ANDA V0.1", (10, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (235, 235, 235), 1, cv2.LINE_AA)
    y = 50
    for text, color in telemetry_lines:
        if y > quad_h - 10:
            break
        cv2.putText(br, text, (14, y), cv2.FONT_HERSHEY_SIMPLEX, 0.44, color, 1, cv2.LINE_AA)
        y += 24
    cv2.rectangle(br, (0, 0), (quad_w - 1, quad_h - 1), (85, 85, 85), 1)

    top = np.hstack([tl, tr])
    bot = np.hstack([bl, br])
    mosaic_bgr = np.vstack([top, bot])
    return cv2.cvtColor(mosaic_bgr, cv2.COLOR_BGR2RGB)

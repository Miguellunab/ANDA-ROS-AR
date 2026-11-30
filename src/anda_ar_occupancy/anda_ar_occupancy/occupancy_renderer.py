"""Renderizado 2D en vista superior del mapa dinámico de ocupación y obstáculos."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

import cv2
import numpy as np

from anda_ar_occupancy.observations import (
    STATE_FREE,
    STATE_OBSTACLE_CONTACT,
    STATE_OCCLUDED,
    STATE_PERSON_CONTACT,
    STATE_UNKNOWN,
    STATE_WALL_CONTACT,
)
from anda_ar_occupancy.occupancy_grid import DynamicOccupancyGrid

# Paleta BGR diferenciada por clase y estado de incertidumbre.
COLOR_UNKNOWN_BGR = (48, 42, 38)
COLOR_FREE_CONFIRMED_BGR = (72, 145, 56)
COLOR_FREE_CURRENT_BGR = (95, 225, 110)
COLOR_OCCLUDED_BGR = (55, 128, 178)
COLOR_OBSTACLE_CONTACT_BGR = (55, 55, 235)
COLOR_PERSON_CONTACT_BGR = (40, 220, 250)
COLOR_WALL_CONTACT_BGR = (240, 125, 50)

COLOR_GRID_MINOR_BGR = (70, 64, 58)
COLOR_GRID_MAJOR_BGR = (110, 102, 94)
COLOR_AXIS_X_BGR = (80, 90, 235)
COLOR_AXIS_Y_BGR = (90, 215, 90)
COLOR_FOV_BGR = (235, 215, 60)
COLOR_TRAIL_BGR = (90, 185, 255)
COLOR_CAMERA_VALID_BGR = (40, 155, 255)
COLOR_CAMERA_LOST_BGR = (120, 120, 150)
COLOR_PANEL_BGR = (22, 20, 18)


@dataclass(frozen=True)
class OccupancyRenderState:
    """Estado actual de cámara, seguimiento y sincronización para dibujar el mapa."""

    tracking_valid: bool
    tracking_reason: str
    world_frame: str
    camera_xyz: Optional[Tuple[float, float, float]]
    camera_forward_xy: Optional[Tuple[float, float]]
    camera_yaw_deg: Optional[float]
    fov_polygon_xy: Optional[np.ndarray]
    sync_mode: str
    sync_reason: str
    sync_error_ms: Optional[float]
    mask_lag_ms: Optional[float]
    marker_size_m: float = 0.15


def _world_to_pixel(
    x_m: float,
    y_m: float,
    grid: DynamicOccupancyGrid,
    map_size_px: int,
    top_offset_px: int,
) -> Tuple[int, int]:
    px = int(round((float(x_m) - grid.origin_x) / grid.width_m * map_size_px))
    py = top_offset_px + int(round((1.0 - (float(y_m) - grid.origin_y) / grid.height_m) * map_size_px))
    return px, py


def _draw_text_lines(
    canvas: np.ndarray,
    lines: Sequence[Tuple[str, Tuple[int, int, int]]],
    origin: Tuple[int, int],
    scale: float = 0.44,
    line_h: int = 18,
) -> None:
    font = cv2.FONT_HERSHEY_SIMPLEX
    x0, y0 = origin
    for idx, (text, color) in enumerate(lines):
        y = y0 + idx * line_h
        cv2.putText(canvas, text, (x0, y), font, scale, color, 1, cv2.LINE_AA)


def render_occupancy_map_bgr(
    grid: DynamicOccupancyGrid,
    state: OccupancyRenderState,
    map_size_px: int = 600,
) -> np.ndarray:
    """Genera el lienzo BGR en vista superior con estados dinámicos, incertidumbre y pose."""
    size = max(320, int(map_size_px))
    hud_h = 104
    legend_h = 62
    total_h = hud_h + size + legend_h
    canvas = np.full((total_h, size, 3), COLOR_PANEL_BGR, dtype=np.uint8)

    # 1. Capa de estados del mapa de ocupación.
    cell_bgr = np.full((grid.rows, grid.cols, 3), COLOR_UNKNOWN_BGR, dtype=np.uint8)
    sg = grid.state_grid
    cell_bgr[sg == STATE_FREE] = COLOR_FREE_CONFIRMED_BGR
    cell_bgr[(sg == STATE_FREE) & grid.last_floor_mask] = COLOR_FREE_CURRENT_BGR
    cell_bgr[sg == STATE_OCCLUDED] = COLOR_OCCLUDED_BGR
    cell_bgr[sg == STATE_OBSTACLE_CONTACT] = COLOR_OBSTACLE_CONTACT_BGR
    cell_bgr[sg == STATE_WALL_CONTACT] = COLOR_WALL_CONTACT_BGR
    cell_bgr[sg == STATE_PERSON_CONTACT] = COLOR_PERSON_CONTACT_BGR

    cell_bgr_top_up = np.flipud(cell_bgr)
    map_roi = cv2.resize(cell_bgr_top_up, (size, size), interpolation=cv2.INTER_NEAREST)
    canvas[hud_h : hud_h + size, :] = map_roi

    # 2. Cuadrícula métrica cada 0.5 m (menor) y 1.0 m (mayor).
    x_end = grid.origin_x + grid.width_m
    y_end = grid.origin_y + grid.height_m
    step_minor = 0.5
    n_x = int(round(grid.width_m / step_minor))
    for i in range(n_x + 1):
        xm = grid.origin_x + i * step_minor
        is_major = abs(xm - round(xm)) < 1e-6
        px, _ = _world_to_pixel(xm, grid.origin_y, grid, size, hud_h)
        px = min(size - 1, max(0, px))
        color = COLOR_GRID_MAJOR_BGR if is_major else COLOR_GRID_MINOR_BGR
        cv2.line(canvas, (px, hud_h), (px, hud_h + size - 1), color, 1)
        if is_major and 18 <= px <= size - 32:
            cv2.putText(
                canvas,
                f"{xm:+.0f}m",
                (px + 3, hud_h + size - 8),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.38,
                (185, 185, 185),
                1,
                cv2.LINE_AA,
            )

    n_y = int(round(grid.height_m / step_minor))
    for j in range(n_y + 1):
        ym = grid.origin_y + j * step_minor
        is_major = abs(ym - round(ym)) < 1e-6
        _, py = _world_to_pixel(grid.origin_x, ym, grid, size, hud_h)
        py = min(hud_h + size - 1, max(hud_h, py))
        color = COLOR_GRID_MAJOR_BGR if is_major else COLOR_GRID_MINOR_BGR
        cv2.line(canvas, (0, py), (size - 1, py), color, 1)
        if is_major and hud_h + 16 <= py <= hud_h + size - 16:
            cv2.putText(
                canvas,
                f"{ym:+.0f}m",
                (6, py - 4),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.38,
                (185, 185, 185),
                1,
                cv2.LINE_AA,
            )

    # 3. Marco de referencia mundial en el origen (0, 0).
    if grid.origin_x <= 0.0 <= x_end and grid.origin_y <= 0.0 <= y_end:
        half_m = max(0.03, float(state.marker_size_m) * 0.5)
        p0 = _world_to_pixel(-half_m, -half_m, grid, size, hud_h)
        p1 = _world_to_pixel(half_m, half_m, grid, size, hud_h)
        cv2.rectangle(canvas, (p0[0], p1[1]), (p1[0], p0[1]), (235, 235, 235), 1)
        ox, oy = _world_to_pixel(0.0, 0.0, grid, size, hud_h)
        ax_x = _world_to_pixel(0.35, 0.0, grid, size, hud_h)
        ax_y = _world_to_pixel(0.0, 0.35, grid, size, hud_h)
        cv2.arrowedLine(canvas, (ox, oy), ax_x, COLOR_AXIS_X_BGR, 2, tipLength=0.22)
        cv2.arrowedLine(canvas, (ox, oy), ax_y, COLOR_AXIS_Y_BGR, 2, tipLength=0.22)
        cv2.putText(
            canvas,
            state.world_frame,
            (ox + 8, oy + 15),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.40,
            (235, 235, 235),
            1,
            cv2.LINE_AA,
        )

    # 4. Huella FOV cuando el seguimiento está activo.
    if state.tracking_valid and state.fov_polygon_xy is not None and len(state.fov_polygon_xy) >= 3:
        fov_px = np.array(
            [_world_to_pixel(pt[0], pt[1], grid, size, hud_h) for pt in state.fov_polygon_xy],
            dtype=np.int32,
        ).reshape(-1, 1, 2)
        cv2.polylines(canvas, [fov_px], isClosed=True, color=COLOR_FOV_BGR, thickness=1, lineType=cv2.LINE_AA)

    # 5. Trayectoria reciente de la cámara.
    if len(grid.camera_trail) >= 2:
        trail_px = np.array(
            [_world_to_pixel(x, y, grid, size, hud_h) for x, y in grid.camera_trail],
            dtype=np.int32,
        ).reshape(-1, 1, 2)
        cv2.polylines(canvas, [trail_px], isClosed=False, color=COLOR_TRAIL_BGR, thickness=2, lineType=cv2.LINE_AA)

    # 6. Posición y orientación de cámara.
    if state.camera_xyz is not None:
        cx, cy, _ = state.camera_xyz
        cpx, cpy = _world_to_pixel(cx, cy, grid, size, hud_h)
        cam_color = COLOR_CAMERA_VALID_BGR if state.tracking_valid else COLOR_CAMERA_LOST_BGR
        if 0 <= cpx < size and hud_h <= cpy < hud_h + size:
            cv2.circle(canvas, (cpx, cpy), 7, cam_color, -1, cv2.LINE_AA)
            cv2.circle(canvas, (cpx, cpy), 9, (245, 245, 245), 1, cv2.LINE_AA)
            if state.camera_forward_xy is not None:
                dx, dy = state.camera_forward_xy
                tip = _world_to_pixel(cx + dx * 0.42, cy + dy * 0.42, grid, size, hud_h)
                cv2.arrowedLine(canvas, (cpx, cpy), tip, cam_color, 2, cv2.LINE_AA, tipLength=0.28)

    # 7. Barra de escala métrica (1.0 m).
    px_per_m = size / grid.width_m
    bar_w = int(round(px_per_m))
    bx1 = size - 16
    bx0 = max(16, bx1 - bar_w)
    by = hud_h + 22
    cv2.line(canvas, (bx0, by), (bx1, by), (235, 235, 235), 2)
    cv2.line(canvas, (bx0, by - 4), (bx0, by + 4), (235, 235, 235), 2)
    cv2.line(canvas, (bx1, by - 4), (bx1, by + 4), (235, 235, 235), 2)
    cv2.putText(
        canvas,
        "1.0 m",
        (bx0 + max(4, bar_w // 2 - 18), by - 6),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.42,
        (235, 235, 235),
        1,
        cv2.LINE_AA,
    )

    cv2.rectangle(canvas, (0, hud_h), (size - 1, hud_h + size - 1), (105, 105, 105), 1)

    # 8. Panel superior (HUD).
    counts = grid.state_counts()
    areas = grid.area_by_state_m2()
    trk_text = "POSE: ACTIVA" if state.tracking_valid else f"POSE: PERDIDA ({state.tracking_reason})"
    trk_color = (90, 235, 95) if state.tracking_valid else (90, 95, 245)

    if state.camera_xyz is not None and state.camera_yaw_deg is not None:
        pose_line = (
            f"Cam [{state.world_frame}]: X={state.camera_xyz[0]:+.2f}m "
            f"Y={state.camera_xyz[1]:+.2f}m Z={state.camera_xyz[2]:+.2f}m | "
            f"Yaw={state.camera_yaw_deg:+.0f} deg"
        )
    else:
        pose_line = f"Cam [{state.world_frame}]: sin referencia 6DoF activa"

    sync_err_txt = f"{state.sync_error_ms:.1f}ms" if state.sync_error_ms is not None else "--"
    lag_txt = f"{state.mask_lag_ms:.0f}ms" if state.mask_lag_ms is not None else "--"
    sync_line = f"Sync: {state.sync_mode} ({state.sync_reason}) err={sync_err_txt} lag={lag_txt}"

    occ_line = (
        f"Libre:{areas[STATE_FREE]:.2f}m2 | Ocl:{areas[STATE_OCCLUDED]:.2f}m2 | "
        f"Obst:{counts[STATE_OBSTACLE_CONTACT]}c Pers:{counts[STATE_PERSON_CONTACT]}c "
        f"Pared:{counts[STATE_WALL_CONTACT]}c"
    )
    dyn_line = (
        f"Dinamico: -{grid.floor_invalidated_total} inv / +{grid.floor_recovered_total} rec | "
        f"Sin profundidad (contacto suelo) | {grid.resolution_m*100:.0f}cm"
    )

    _draw_text_lines(
        canvas,
        [
            (trk_text, trk_color),
            (pose_line, (230, 230, 230)),
            (sync_line, (185, 215, 235)),
            (occ_line, (195, 235, 195)),
            (dyn_line, (220, 200, 150)),
        ],
        origin=(12, 18),
        scale=0.43,
        line_h=18,
    )

    # 9. Leyenda inferior en 2 filas para evitar recortes en 600 px.
    row1 = [
        ("Libre conf.", COLOR_FREE_CONFIRMED_BGR),
        ("Libre frame", COLOR_FREE_CURRENT_BGR),
        ("Ocluido", COLOR_OCCLUDED_BGR),
        ("Desconocido", COLOR_UNKNOWN_BGR),
    ]
    row2 = [
        ("Obstaculo", COLOR_OBSTACLE_CONTACT_BGR),
        ("Persona", COLOR_PERSON_CONTACT_BGR),
        ("Pared", COLOR_WALL_CONTACT_BGR),
        ("Camara", COLOR_CAMERA_VALID_BGR),
        ("FOV", COLOR_FOV_BGR),
    ]
    for r_idx, items in enumerate((row1, row2)):
        ly = hud_h + size + 10 + r_idx * 25
        lx = 12
        for label, col in items:
            cv2.rectangle(canvas, (lx, ly), (lx + 13, ly + 13), col, -1)
            cv2.rectangle(canvas, (lx, ly), (lx + 13, ly + 13), (160, 160, 160), 1)
            cv2.putText(
                canvas,
                label,
                (lx + 17, ly + 11),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.38,
                (225, 225, 225),
                1,
                cv2.LINE_AA,
            )
            text_w = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.38, 1)[0][0]
            lx += 26 + text_w

    return canvas


def render_occupancy_map_rgb(
    grid: DynamicOccupancyGrid,
    state: OccupancyRenderState,
    map_size_px: int = 600,
) -> np.ndarray:
    """Genera el lienzo RGB (`rgb8`) de vista superior del mapa dinámico de ocupación."""
    bgr = render_occupancy_map_bgr(grid=grid, state=state, map_size_px=map_size_px)
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)

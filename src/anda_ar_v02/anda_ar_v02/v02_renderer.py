"""Renderizado AR con recorte semántico sincronizado, mapa de memoria y mosaico debug V0.2."""

from __future__ import annotations

from typing import Dict, Optional, Sequence, Tuple

import cv2
import numpy as np

from anda_ar_lines.proyeccion_ar import _draw_hud_panel
from anda_ar_perception.taxonomy import (
    CLASS_FLOOR,
    CLASS_OBSTACLE,
    CLASS_PERSON,
    CLASS_UNKNOWN,
    CLASS_WALL,
)
from anda_ar_v02.adaptive_planner import AnchoredLine
from anda_ar_v02.floor_memory import CELL_BLOCKED, CELL_SAFE_FLOOR, FloorMemoryGrid
from anda_ar_v02.floor_tracker import TrackingSnapshot
from anda_ar_v02.ground_geometry import project_ground_points_to_px, project_ground_polygon

_KERNEL_CACHE: Dict[Tuple[int, int], np.ndarray] = {}
_BORDER_KERNEL = np.ones((3, 3), dtype=np.uint8)


def _get_ellipse_kernel(radius: int) -> np.ndarray:
    r = max(1, int(radius))
    key = (cv2.MORPH_ELLIPSE, r)
    k = _KERNEL_CACHE.get(key)
    if k is None:
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))
        _KERNEL_CACHE[key] = k
    return k


def build_perception_masks(
    mask_u8: np.ndarray,
    floor_erode_px: int = 4,
    obstacle_dilate_px: int = 4,
    unknown_dilate_px: int = 2,
    min_floor_component_ratio: float = 0.015,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Precalcula (safe_floor_bool, blocked_bool, safe_render_u8) filtrando islas aisladas de suelo."""
    raw_floor = (mask_u8 == CLASS_FLOOR).astype(np.uint8)
    h, w = raw_floor.shape[:2]
    if min_floor_component_ratio > 0.0 and h * w >= 20000 and np.any(raw_floor):
        n_lbl, labels, stats, _ = cv2.connectedComponentsWithStats(raw_floor, connectivity=8)
        min_area = max(250, int(float(min_floor_component_ratio) * h * w))
        filtered = np.zeros_like(raw_floor)
        for lbl in range(1, n_lbl):
            if int(stats[lbl, cv2.CC_STAT_AREA]) >= min_area:
                filtered[labels == lbl] = 1
        raw_floor = filtered

    if floor_erode_px > 0:
        safe_floor = cv2.erode(
            raw_floor,
            _get_ellipse_kernel(floor_erode_px),
            borderType=cv2.BORDER_CONSTANT,
            borderValue=0,
        ) > 0
    else:
        safe_floor = raw_floor > 0

    raw_blocked = (
        (mask_u8 == CLASS_WALL)
        | (mask_u8 == CLASS_OBSTACLE)
        | (mask_u8 == CLASS_PERSON)
    ).astype(np.uint8)
    if obstacle_dilate_px > 0:
        blocked = cv2.dilate(
            raw_blocked,
            _get_ellipse_kernel(obstacle_dilate_px),
            borderType=cv2.BORDER_CONSTANT,
            borderValue=0,
        ) > 0
    else:
        blocked = raw_blocked > 0

    safe_render = safe_floor & (~blocked)
    if unknown_dilate_px > 0:
        raw_unk = (mask_u8 == CLASS_UNKNOWN).astype(np.uint8)
        if np.any(raw_unk):
            unk_dil = cv2.dilate(
                raw_unk,
                _get_ellipse_kernel(unknown_dilate_px),
                borderType=cv2.BORDER_CONSTANT,
                borderValue=0,
            ) > 0
            safe_render &= ~unk_dil

    safe_render_u8 = np.where(safe_render, np.uint8(255), np.uint8(0))
    return safe_floor, blocked, safe_render_u8


def build_safe_render_mask(
    warped_mask: np.ndarray,
    warped_fov_valid: Optional[np.ndarray] = None,
    floor_erode_px: int = 4,
    obstacle_dilate_px: int = 4,
    strict_mask_clip: bool = True,
    unknown_dilate_px: int = 2,
) -> np.ndarray:
    """Construye máscara booleana donde es seguro proyectar líneas (solo suelo confirmado)."""
    safe_floor, blocked, safe_u8 = build_perception_masks(
        warped_mask,
        floor_erode_px=floor_erode_px,
        obstacle_dilate_px=obstacle_dilate_px,
        unknown_dilate_px=unknown_dilate_px,
    )
    _ = safe_floor, blocked
    safe = safe_u8 > 0
    if warped_fov_valid is not None:
        if strict_mask_clip:
            safe &= warped_fov_valid
        else:
            safe = safe | (~warped_fov_valid)
    return safe


def _blend_masked_color(roi_canvas: np.ndarray, mask: np.ndarray, color_bgr: Tuple[int, int, int], alpha: float) -> None:
    a_i = int(round(float(np.clip(alpha, 0.0, 1.0)) * 256.0))
    if a_i <= 0:
        return
    inv_a = 256 - a_i
    pixels = roi_canvas[mask].astype(np.uint16)
    col_u16 = np.asarray(color_bgr, dtype=np.uint16)
    blended = ((pixels * inv_a + col_u16 * a_i) >> 8).astype(np.uint8)
    roi_canvas[mask] = blended


def render_v02_augmented_frame(
    bgr: np.ndarray,
    lines: Sequence[AnchoredLine],
    tracking_valid: bool,
    H_g2n: Optional[np.ndarray],
    K: Optional[np.ndarray],
    D: Optional[np.ndarray],
    safe_render_mask: Optional[np.ndarray] = None,
    color_bgr: Tuple[int, int, int] = (40, 220, 40),
    opacity: float = 0.72,
    mirror: bool = False,
    show_hud: bool = True,
    z_near: float = 0.08,
    samples_per_edge: int = 6,
    frustum_bounds: Optional[Tuple[float, float, float, float]] = None,
    status_code: str = "active",
    status_detail: str = "",
    tracking_snap: Optional[TrackingSnapshot] = None,
    free_area_m2: float = 0.0,
    visible_boxes: Optional[list[Tuple[int, int, int, int]]] = None,
    visible_geometry: Optional[list[dict]] = None,
    discard_stats: Optional[Dict[str, int]] = None,
) -> Tuple[np.ndarray, int]:
    """Dibuja las líneas ancladas recortadas estrictamente al suelo seguro y aplica HUD."""
    canvas = bgr.copy()
    h, w = canvas.shape[:2]
    visible_count = 0
    base_alpha = float(np.clip(opacity, 0.0, 1.0))
    if discard_stats is not None:
        discard_stats["discarded_frustum"] = 0
        discard_stats["discarded_mask_clip"] = 0
        discard_stats["discarded_small_area"] = 0

    can_project = (
        tracking_valid
        and H_g2n is not None
        and K is not None
        and float(K[0, 0]) > 0.0
    )

    if (
        can_project and lines and base_alpha > 0.0
        and safe_render_mask is not None and safe_render_mask.shape == (h, w)
    ):
        safe_u8 = (
            safe_render_mask
            if safe_render_mask.dtype == np.uint8
            else (safe_render_mask.astype(np.uint8) * 255)
        )
        border_bgr = tuple(max(0, int(c * 0.60)) for c in color_bgr)
        limit = 16384

        for line in lines:
            if line.opacity <= 0.01:
                continue
            poly = project_ground_polygon(
                line.corners_xy(),
                H_g2n,
                K,
                D,
                width=w,
                height=h,
                z_near=z_near,
                samples_per_edge=samples_per_edge,
                frustum_bounds=frustum_bounds,
            )
            if poly is None or len(poly) < 3:
                if discard_stats is not None:
                    discard_stats["discarded_frustum"] += 1
                continue

            pts = np.clip(np.round(poly), -limit, limit).astype(np.int32).reshape(-1, 1, 2)
            xs = pts[:, 0, 0]
            ys = pts[:, 0, 1]
            x0 = max(0, int(np.min(xs)) - 1)
            y0 = max(0, int(np.min(ys)) - 1)
            x1 = min(w, int(np.max(xs)) + 2)
            y1 = min(h, int(np.max(ys)) + 2)
            if x1 <= x0 or y1 <= y0:
                if discard_stats is not None:
                    discard_stats["discarded_frustum"] += 1
                continue

            local_pts = pts.copy()
            local_pts[:, 0, 0] -= x0
            local_pts[:, 0, 1] -= y0

            roi_mask = np.zeros((y1 - y0, x1 - x0), dtype=np.uint8)
            cv2.fillPoly(roi_mask, [local_pts], 255)
            raw_px = cv2.countNonZero(roi_mask)
            if raw_px < 18:
                if discard_stats is not None:
                    discard_stats["discarded_small_area"] += 1
                continue

            roi_mask &= safe_u8[y0:y1, x0:x1]
            clipped_px = cv2.countNonZero(roi_mask)
            if clipped_px == 0:
                if discard_stats is not None:
                    discard_stats["discarded_mask_clip"] += 1
                continue

            # Anti-astillas: conservar únicamente la componente conectada más grande tras el recorte
            n_lbl, labels, stats, _ = cv2.connectedComponentsWithStats(roi_mask, connectivity=8)
            if n_lbl > 2:
                best_lbl = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
                roi_mask = np.where(labels == best_lbl, np.uint8(255), np.uint8(0))
                clipped_px = int(stats[best_lbl, cv2.CC_STAT_AREA])
                comp_h = int(stats[best_lbl, cv2.CC_STAT_HEIGHT])
            elif n_lbl == 2:
                comp_h = int(stats[1, cv2.CC_STAT_HEIGHT])
            else:
                comp_h = 0

            if clipped_px < 20 or comp_h < 2:
                if discard_stats is not None:
                    discard_stats["discarded_small_area"] += 1
                continue
            if clipped_px < int(0.30 * raw_px):
                if discard_stats is not None:
                    discard_stats["discarded_mask_clip"] += 1
                continue

            visible_count += 1
            if visible_boxes is not None:
                left, top, box_w, box_h = cv2.boundingRect(roi_mask)
                left += x0
                if mirror:
                    left = w - left - box_w
                visible_boxes.append((left, top + y0, box_w, box_h))
            if visible_geometry is not None:
                y_offset, x_offset = (-y0) % 4, (-x0) % 4
                ys_sample, xs_sample = np.nonzero(roi_mask[y_offset::4, x_offset::4])
                pixels = np.column_stack((x0 + x_offset + xs_sample * 4, y0 + y_offset + ys_sample * 4))
                uv, valid = project_ground_points_to_px(line.center_xy, H_g2n, K, D, z_near=z_near)
                center = None
                if valid[0]:
                    u, v = (int(value) for value in np.rint(uv[0]))
                    if x0 <= u < x1 and y0 <= v < y1 and roi_mask[v - y0, u - x0]:
                        center = uv[0].round(3).tolist()
                visible_geometry.append({
                    "id": line.line_id, "created_s": round(line.created_s, 6),
                    "center_px": center, "pixels": pixels.tolist(),
                })
            alpha = base_alpha * float(np.clip(line.opacity, 0.0, 1.0))
            roi_canvas = canvas[y0:y1, x0:x1]
            fill_mask = roi_mask > 0
            eroded = cv2.erode(roi_mask, _BORDER_KERNEL)
            border_mask = (roi_mask ^ eroded) > 0
            interior_mask = fill_mask & (~border_mask)

            if np.any(interior_mask):
                _blend_masked_color(roi_canvas, interior_mask, color_bgr, alpha)
            if np.any(border_mask):
                _blend_masked_color(roi_canvas, border_mask, border_bgr, alpha)

    if mirror:
        canvas = cv2.flip(canvas, 1)

    if show_hud:
        espejo_tag = " | ESPEJO: ON" if mirror else ""
        detail = status_detail or status_code
        if status_code == "active":
            title = f"ANDA V0.2.3: ACTIVO ({visible_count}/{len(lines)} visibles){espejo_tag}"
            title_color = (90, 240, 90)
        elif status_code in ("waiting_perception", "init"):
            title = f"ANDA V0.2.3: INICIALIZANDO ({detail}){espejo_tag}"
            title_color = (60, 210, 250)
        elif status_code == "no_safe_floor":
            title = f"ANDA V0.2.3: SIN SUELO SEGURO ({detail}){espejo_tag}"
            title_color = (60, 210, 250)
        else:
            title = f"ANDA V0.2.3: OCULTO ({detail}){espejo_tag}"
            title_color = (80, 90, 255)

        if tracking_snap is not None and tracking_snap.valid:
            avg_len = (
                float(np.mean([ln.length_m for ln in lines])) if lines else 0.0
            )
            sub = (
                f"Inliers:{tracking_snap.num_inliers}/{tracking_snap.num_tracked} "
                f"Err:{tracking_snap.reproj_err_px:.1f}px | Suelo:{free_area_m2:.2f}m2 | L~{avg_len:.2f}m"
            )
        else:
            sub = f"Suelo libre:{free_area_m2:.2f}m2 | Sin anclaje estable"
        _draw_hud_panel(canvas, [(title, title_color), (sub, (230, 230, 230))], origin=(10, 10))

    return canvas, visible_count


def render_tracking_debug_bgr(
    bgr: np.ndarray,
    snap: Optional[TrackingSnapshot],
    safe_render_mask: Optional[np.ndarray] = None,
) -> np.ndarray:
    """Visualiza puntos de flujo óptico, inliers/outliers y región de suelo segura."""
    canvas = bgr.copy()
    if safe_render_mask is not None and safe_render_mask.shape[:2] == canvas.shape[:2]:
        safe_bool = safe_render_mask if safe_render_mask.dtype == bool else (safe_render_mask > 0)
        tint = canvas.copy()
        tint[safe_bool] = (30, 140, 30)
        cv2.addWeighted(tint, 0.25, canvas, 0.75, 0.0, dst=canvas)

    if snap is not None and len(snap.tracked_px) > 0:
        has_prev = len(snap.prev_px) == len(snap.tracked_px)
        for idx, pt in enumerate(snap.tracked_px):
            x1, y1 = int(round(float(pt[0]))), int(round(float(pt[1])))
            is_in = bool(snap.inlier_mask[idx]) if idx < len(snap.inlier_mask) else True
            col = (50, 240, 60) if is_in else (40, 60, 240)
            if has_prev and is_in:
                p0 = snap.prev_px[idx]
                x0, y0 = int(round(float(p0[0]))), int(round(float(p0[1])))
                cv2.line(canvas, (x0, y0), (x1, y1), (240, 220, 60), 1, cv2.LINE_AA)
            cv2.circle(canvas, (x1, y1), 3, col, -1, cv2.LINE_AA)

    label = (
        f"Estado: {snap.state} ({snap.reason}) | Inliers: {snap.num_inliers} | KF: {snap.keyframe_count}"
        if snap is not None
        else "Esperando seguimiento..."
    )
    cv2.rectangle(canvas, (0, 0), (canvas.shape[1], 28), (20, 20, 20), -1)
    cv2.putText(canvas, label, (10, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (235, 235, 235), 1, cv2.LINE_AA)
    return canvas


def _world_to_pixel(
    x_m: float,
    y_m: float,
    origin_x: float,
    origin_y: float,
    span_m: float,
    size_px: int,
    top_offset_px: int,
) -> Tuple[int, int]:
    px = int(round((float(x_m) - origin_x) / span_m * size_px))
    py = top_offset_px + int(round((1.0 - (float(y_m) - origin_y) / span_m) * size_px))
    return px, py


def render_memory_map_bgr(
    memory: Optional[FloorMemoryGrid],
    lines: Sequence[AnchoredLine],
    cam_xy: Optional[np.ndarray],
    fwd_xy: Optional[np.ndarray],
    tracking_valid: bool,
    status_text: str,
    map_size_px: int = 480,
) -> np.ndarray:
    """Genera vista superior de la memoria espacial 2D y las líneas ancladas."""
    size = max(320, int(map_size_px))
    hud_h = 52
    canvas = np.full((hud_h + size, size, 3), (24, 24, 28), dtype=np.uint8)

    if memory is None:
        cv2.putText(canvas, "Esperando memoria espacial...", (20, hud_h + size // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (200, 200, 200), 1, cv2.LINE_AA)
        return canvas

    grid = memory.state_grid()
    cell_bgr = np.full((memory.size_cells, memory.size_cells, 3), (58, 58, 64), dtype=np.uint8)
    cell_bgr[grid == CELL_SAFE_FLOOR] = (55, 165, 65)

    blk = grid == CELL_BLOCKED
    cell_bgr[blk & (memory.last_class == CLASS_WALL)] = (210, 110, 45)
    cell_bgr[blk & (memory.last_class == CLASS_PERSON)] = (40, 205, 235)
    cell_bgr[blk & (memory.last_class != CLASS_WALL) & (memory.last_class != CLASS_PERSON)] = (50, 55, 215)

    top_up = np.flipud(cell_bgr)
    canvas[hud_h : hud_h + size, :] = cv2.resize(top_up, (size, size), interpolation=cv2.INTER_NEAREST)

    span_m = memory.size_cells * memory.resolution_m
    ox, oy = memory.origin_x, memory.origin_y

    # Rejilla cada 1.0 m
    start_x = np.ceil(ox)
    xm = float(start_x)
    while xm <= ox + span_m:
        px, _ = _world_to_pixel(xm, oy, ox, oy, span_m, size, hud_h)
        if 0 <= px < size:
            cv2.line(canvas, (px, hud_h), (px, hud_h + size - 1), (82, 82, 88), 1)
        xm += 1.0

    start_y = np.ceil(oy)
    ym = float(start_y)
    while ym <= oy + span_m:
        _, py = _world_to_pixel(ox, ym, ox, oy, span_m, size, hud_h)
        if hud_h <= py < hud_h + size:
            cv2.line(canvas, (0, py), (size - 1, py), (82, 82, 88), 1)
        ym += 1.0

    for line in lines:
        if line.opacity <= 0.01:
            continue
        corners = line.corners_xy()
        pts_px = np.array(
            [_world_to_pixel(p[0], p[1], ox, oy, span_m, size, hud_h) for p in corners],
            dtype=np.int32,
        ).reshape(-1, 1, 2)
        cv2.fillPoly(canvas, [pts_px], (45, 240, 45))
        cv2.polylines(canvas, [pts_px], True, (210, 255, 210), 1, cv2.LINE_AA)

    if cam_xy is not None:
        cpx, cpy = _world_to_pixel(cam_xy[0], cam_xy[1], ox, oy, span_m, size, hud_h)
        col = (70, 245, 70) if tracking_valid else (60, 70, 245)
        if 0 <= cpx < size and hud_h <= cpy < hud_h + size:
            cv2.circle(canvas, (cpx, cpy), 6, col, -1, cv2.LINE_AA)
            if fwd_xy is not None:
                tip = _world_to_pixel(
                    cam_xy[0] + fwd_xy[0] * 0.45,
                    cam_xy[1] + fwd_xy[1] * 0.45,
                    ox,
                    oy,
                    span_m,
                    size,
                    hud_h,
                )
                cv2.arrowedLine(canvas, (cpx, cpy), tip, col, 2, cv2.LINE_AA, tipLength=0.28)

    summ = memory.summary()
    cv2.putText(canvas, status_text, (10, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (90, 240, 90) if lines else (90, 210, 250), 1, cv2.LINE_AA)
    cv2.putText(
        canvas,
        f"Suelo:{summ['free_area_m2']:.2f}m2 | Bloq:{summ['blocked_cells']}c | Lineas:{len(lines)}",
        (10, 42),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.42,
        (225, 225, 225),
        1,
        cv2.LINE_AA,
    )
    return canvas


def _fit_panel(img_bgr: Optional[np.ndarray], w: int, h: int, title: str, placeholder: str) -> np.ndarray:
    panel = np.full((h, w, 3), (24, 24, 28), dtype=np.uint8)
    title_h = 26
    cv2.rectangle(panel, (0, 0), (w - 1, title_h), (36, 36, 40), -1)
    cv2.putText(panel, title, (10, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.47, (235, 235, 235), 1, cv2.LINE_AA)
    body_h = h - title_h
    if img_bgr is None or img_bgr.size == 0:
        cv2.putText(panel, placeholder, (14, title_h + body_h // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.47, (165, 165, 165), 1, cv2.LINE_AA)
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


def compose_v02_debug_view_rgb(
    seg_bgr: Optional[np.ndarray],
    tracking_bgr: Optional[np.ndarray],
    memory_map_bgr: Optional[np.ndarray],
    telemetry_lines: Sequence[Tuple[str, Tuple[int, int, int]]],
    quad_w: int = 480,
    quad_h: int = 360,
) -> np.ndarray:
    """Compone el mosaico 2x2 de depuración en rgb8 para ANDA V0.2."""
    tl = _fit_panel(seg_bgr, quad_w, quad_h, "1. Segmentacion SegFormer", "Esperando /anda/image_segmentation...")
    tr = _fit_panel(tracking_bgr, quad_w, quad_h, "2. Seguimiento Visual Suelo", "Esperando seguimiento visual...")
    bl = _fit_panel(memory_map_bgr, quad_w, quad_h, "3. Memoria Espacial + Lineas", "Esperando memoria espacial...")

    br = np.full((quad_h, quad_w, 3), (24, 24, 28), dtype=np.uint8)
    cv2.rectangle(br, (0, 0), (quad_w - 1, 26), (36, 36, 40), -1)
    cv2.putText(br, "4. Telemetria ANDA V0.2.3", (10, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.47, (235, 235, 235), 1, cv2.LINE_AA)
    y = 50
    for text, color in telemetry_lines:
        if y > quad_h - 10:
            break
        cv2.putText(br, text, (14, y), cv2.FONT_HERSHEY_SIMPLEX, 0.43, color, 1, cv2.LINE_AA)
        y += 24
    cv2.rectangle(br, (0, 0), (quad_w - 1, quad_h - 1), (85, 85, 85), 1)

    mosaic_bgr = np.vstack([np.hstack([tl, tr]), np.hstack([bl, br])])
    return cv2.cvtColor(mosaic_bgr, cv2.COLOR_BGR2RGB)

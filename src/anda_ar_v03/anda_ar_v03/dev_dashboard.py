"""Renderizado del Dev Viewer (RGB + segmentación + líneas proyectadas + BEV + telemetría)."""

from __future__ import annotations

import dataclasses
import math
import time
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np

try:
    from anda_ar_perception.taxonomy import CLASS_COLORS_BGR
except ImportError:
    CLASS_COLORS_BGR = None  # type: ignore[assignment]

from anda_ar_v03.audio_metronome import (
    MODALITY_AUDIO_ONLY,
    MODALITY_COMBINED,
    MODALITY_NONE,
    MODALITY_VISUAL_ONLY,
    AudioCueStatus,
    modality_label_es,
)
try:
    from anda_ar_v02.v02_renderer import render_memory_map_bgr
except ImportError:
    render_memory_map_bgr = None  # type: ignore[assignment]

try:
    from anda_ar_v03.gait_engine import EngineStatus, GaitEngine
except ImportError:
    EngineStatus = Any  # type: ignore[assignment,misc]
    GaitEngine = Any  # type: ignore[assignment,misc]
from anda_ar_v03.pose_buffer import (
    project_display_floor_footprint_world,
    project_display_fov_to_rgb,
    project_rgb_floor_footprint_world,
    project_world_points_to_rgb,
)
from anda_ar_v03.preview_layout import CAMERA_RECT, MOVEMENT_MAP_RECT
from anda_ar_v03.spatial_core import SpatialFloorCore, SpatialStatus


def compose_dev_dashboard(
    engine: GaitEngine,
    status: EngineStatus,
    show_segmentation: bool = True,
    recording: bool = False,
) -> np.ndarray:
    """Compone panel 1240x540 para desarrollo en la pantalla del Mac."""
    if render_memory_map_bgr is None or CLASS_COLORS_BGR is None:
        raise RuntimeError("compose_dev_dashboard requiere anda_ar_perception y anda_ar_v02 (modo ai_v030).")
    cam_w, cam_h = 768, 432
    panel_w, panel_h = 1240, 540
    canvas = np.zeros((panel_h, panel_w, 3), dtype=np.uint8)
    canvas[:] = (18, 20, 24)

    # 1. Vista cámara RGB + segmentación + líneas proyectadas
    if engine.latest_rgb_bgr is not None:
        rgb_view = cv2.resize(engine.latest_rgb_bgr, (cam_w, cam_h), interpolation=cv2.INTER_LINEAR)
    else:
        rgb_view = np.full((cam_h, cam_w, 3), 24, dtype=np.uint8)
        cv2.putText(
            rgb_view,
            "Esperando camara RGB frontal VITURE...",
            (130, cam_h // 2),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.75,
            (180, 180, 180),
            2,
        )

    if show_segmentation and engine.latest_seg is not None:
        seg_bgr_small = CLASS_COLORS_BGR[engine.latest_seg.mask]
        seg_bgr = cv2.resize(seg_bgr_small, (cam_w, cam_h), interpolation=cv2.INTER_NEAREST)
        rgb_view = cv2.addWeighted(rgb_view, 0.62, seg_bgr, 0.38, 0.0)

    # Proyectar líneas 3D ancladas reales sobre la vista RGB usando pose 6DoF sincronizada al frame RGB
    synced = (
        engine.pose_buffer.lookup(engine.latest_rgb_mono_ns, expected_gen=status.recenter_gen)
        if engine.latest_rgb_mono_ns > 0
        else None
    )
    latest_pose = engine.pose_buffer.latest
    pose_pos = synced[0] if synced is not None else (latest_pose.pos_ros if latest_pose is not None else None)
    pose_quat = synced[1] if synced is not None else (latest_pose.quat_ros_xyzw if latest_pose is not None else None)
    pose_ok = (synced is not None) or (latest_pose is not None and latest_pose.status == 0)
    if (
        pose_ok
        and pose_pos is not None
        and pose_quat is not None
        and status.z_floor_m is not None
        and status.lines_snapshot
    ):
        K_view, D_view = engine.calib.rgb_camera.intrinsics_for_size(cam_w, cam_h)
        t_gr = engine.calib.rgb_extrinsic.translation_m
        r_gr = engine.calib.rgb_extrinsic.rotation_matrix()
        z_fl = float(status.z_floor_m)

        for line in status.lines_snapshot:
            if line.opacity <= 0.02:
                continue
            c_xy = line.corners_xy()
            pts_w = np.column_stack([c_xy, np.full(4, z_fl, dtype=np.float64)])
            uv, front = project_world_points_to_rgb(
                pts_w, pose_pos, pose_quat, t_gr, r_gr, K_view, D_view
            )
            if not np.all(front) or not np.all(np.isfinite(uv)):
                continue
            poly = np.round(uv).astype(np.int32).reshape(-1, 1, 2)
            cv2.fillPoly(rgb_view, [poly], (40, 235, 70))
            cv2.polylines(rgb_view, [poly], True, (180, 255, 190), 1, cv2.LINE_AA)
            ctr = np.mean(uv, axis=0)
            if 0 <= ctr[0] < cam_w and 0 <= ctr[1] < cam_h:
                cv2.putText(
                    rgb_view,
                    f"#{line.line_id}",
                    (int(ctr[0]) - 10, int(ctr[1]) - 6),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.42,
                    (240, 255, 240),
                    1,
                    cv2.LINE_AA,
                )

    state_colors = {
        "ACTIVE": (40, 215, 75),
        "NO_SAFE_FLOOR": (0, 175, 255),
        "WAITING_PERCEPTION": (0, 210, 240),
        "TRACKING_LOST": (60, 60, 240),
    }
    badge_col = state_colors.get(status.state_code, (160, 160, 160))
    cv2.rectangle(rgb_view, (10, 10), (265, 40), (15, 15, 18), -1)
    cv2.rectangle(rgb_view, (10, 10), (265, 40), badge_col, 2)
    cv2.putText(
        rgb_view,
        f"{status.state_code} ({status.active_lines} lin)",
        (18, 31),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.58,
        badge_col,
        2,
        cv2.LINE_AA,
    )

    if recording:
        cv2.circle(rgb_view, (cam_w - 64, 24), 7, (40, 40, 245), -1)
        cv2.putText(rgb_view, "REC", (cam_w - 50, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (70, 70, 255), 2)

    canvas[12 : 12 + cam_h, 12 : 12 + cam_w] = rgb_view

    # Barra de advertencias de calibración bajo cámara (acotada al ancho izquierdo)
    warns = engine.calib.uncalibrated_warnings()
    if not warns:
        warn_txt = "Calibracion: OK"
        warn_col = (100, 220, 130)
    else:
        warn_txt = "Nominal (sin calibrar): " + ", ".join(warns)
        warn_col = (80, 200, 255)
    cv2.putText(
        canvas,
        warn_txt[:82],
        (14, cam_h + 40),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.44,
        warn_col,
        1,
        cv2.LINE_AA,
    )
    cv2.putText(
        canvas,
        "Atajos: [R]ecenter  [S]egmentacion  [H]UD  [V]Grabar  [+/-]Altura  [Q]Salir",
        (14, cam_h + 72),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.46,
        (200, 205, 215),
        1,
        cv2.LINE_AA,
    )

    # 2. Mapa métrico superior BEV (432x360 centrado en la columna derecha)
    bev_box = 360
    cam_xy = np.array([status.pos_ros[0], status.pos_ros[1]], dtype=np.float64)
    yaw_rad = math.radians(status.ypr_deg[0])
    head_xy = np.array([math.cos(yaw_rad), math.sin(yaw_rad)], dtype=np.float64)
    walk_deg = status.walk_heading_deg if status.walk_heading_deg is not None else status.ypr_deg[0]
    walk_rad = math.radians(walk_deg)
    walk_xy = np.array([math.cos(walk_rad), math.sin(walk_rad)], dtype=np.float64)

    bev_raw = render_memory_map_bgr(
        memory=engine.memory,
        lines=status.lines_snapshot,
        cam_xy=cam_xy,
        fwd_xy=head_xy,
        tracking_valid=(status.pose_status == 0),
        status_text=f"BEV | libre={status.floor_area_m2:.2f}m2 | blq={status.blocked_area_m2:.2f}m2",
        map_size_px=320,
    )
    bev = cv2.resize(bev_raw, (bev_box, bev_box), interpolation=cv2.INTER_LINEAR)
    span_m = engine.memory.size_cells * engine.memory.resolution_m
    if span_m > 1e-3:
        sx = bev_box / float(bev_raw.shape[1])
        sy = bev_box / float(bev_raw.shape[0])
        cpx = int(round(((cam_xy[0] - engine.memory.origin_x) / span_m * 320.0) * sx))
        cpy = int(round((52.0 + (1.0 - (cam_xy[1] - engine.memory.origin_y) / span_m) * 320.0) * sy))
        wpx = int(round(((cam_xy[0] + walk_xy[0] * 0.65 - engine.memory.origin_x) / span_m * 320.0) * sx))
        wpy = int(round((52.0 + (1.0 - (cam_xy[1] + walk_xy[1] * 0.65 - engine.memory.origin_y) / span_m) * 320.0) * sy))
        if 0 <= cpx < bev_box and 0 <= cpy < bev_box:
            cv2.arrowedLine(bev, (cpx, cpy), (wpx, wpy), (255, 255, 255), 2, cv2.LINE_AA, tipLength=0.25)

    bx = cam_w + 24
    canvas[12 : 12 + bev_box, bx + 36 : bx + 36 + bev_box] = bev

    # 3. Telemetría compacta derecha abajo (436 px de ancho disponibles)
    ty = 12 + bev_box + 22
    sync_str = f"{status.sync_error_ms:.1f}ms" if status.sync_error_ms is not None else "N/A"
    lines_txt = [
        f"6DoF: {'OK' if status.pose_status == 0 else 'INIT/LOST'} gen={status.recenter_gen} H={status.eye_height_m:.2f}m",
        f"XYZ(m): ({status.pos_ros[0]:+.2f}, {status.pos_ros[1]:+.2f}, {status.pos_ros[2]:+.2f})",
        f"YPR: {status.ypr_deg[0]:+.1f}/{status.ypr_deg[1]:+.1f}/{status.ypr_deg[2]:+.1f}  Marcha: {walk_deg:+.1f} ({'MOV' if status.is_walking else 'QUIETO'})",
        f"IA: {status.model_id} | {status.inference_ms:.1f}ms | {status.perception_hz:.1f}Hz | sync={sync_str}",
        f"Suelo libre: {status.floor_area_m2:.2f} m2 | Bloqueado: {status.blocked_area_m2:.2f} m2",
    ]
    for idx, line in enumerate(lines_txt):
        cv2.putText(
            canvas,
            line,
            (bx, ty + idx * 24),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.42,
            (225, 230, 235),
            1,
            cv2.LINE_AA,
        )
    return canvas


def compose_spatial_dashboard(
    core: SpatialFloorCore,
    status: SpatialStatus,
    recording: bool = False,
) -> np.ndarray:
    """Compone panel 1280x620 para ANDA V0.3.1 (núcleo espacial sin IA)."""
    cam_w, cam_h = 768, 432
    panel_w, panel_h = 1280, 620
    canvas = np.zeros((panel_h, panel_w, 3), dtype=np.uint8)
    canvas[:] = (16, 18, 22)

    # Franja superior de modo controlado
    cv2.rectangle(canvas, (0, 0), (panel_w, 30), (26, 36, 48), -1)
    cv2.putText(
        canvas,
        "ANDA V0.3.1 | MODO DEV CONTROLADO (SUELO PLANO CONOCIDO - SIN IA - NO USAR COMO ASISTENCIA REAL)",
        (14, 20),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.48,
        (110, 220, 255),
        1,
        cv2.LINE_AA,
    )

    # 1. Vista cámara RGB sincronizada + rejilla de baldosas + FOV gafas + líneas ancladas
    if core.latest_rgb_bgr is not None:
        rgb_view = cv2.resize(core.latest_rgb_bgr, (cam_w, cam_h), interpolation=cv2.INTER_LINEAR)
    else:
        rgb_view = np.full((cam_h, cam_w, 3), 24, dtype=np.uint8)
        cv2.putText(
            rgb_view,
            "Esperando camara RGB frontal VITURE...",
            (130, cam_h // 2),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.75,
            (180, 180, 180),
            2,
        )

    synced = (
        core.pose_buffer.lookup(core.latest_rgb_mono_ns, expected_gen=status.recenter_gen)
        if core.latest_rgb_mono_ns > 0
        else None
    )
    latest_pose = core.pose_buffer.latest
    pose_pos = synced[0] if synced is not None else (latest_pose.pos_ros if latest_pose is not None else None)
    pose_quat = synced[1] if synced is not None else (latest_pose.quat_ros_xyzw if latest_pose is not None else None)
    pose_ok = (synced is not None) or (latest_pose is not None and latest_pose.status == 0)
    sync_ms_val = synced[2] if synced is not None else None

    if pose_ok and pose_pos is not None and pose_quat is not None and status.z_floor_m is not None:
        K_view, D_view = core.calib.rgb_camera.intrinsics_for_size(cam_w, cam_h)
        t_gr = core.calib.rgb_extrinsic.translation_m
        r_gr = core.calib.rgb_extrinsic.rotation_matrix()
        z_fl = float(status.z_floor_m)

        # Rejilla del suelo para comparar alineación con baldosas
        if status.grid_lines_gl:
            pts_a = []
            pts_b = []
            for seg in status.grid_lines_gl:
                # GL (x_right, y_up, z_back) -> ROS (-z, -x, y)
                pts_a.append([-seg[2], -seg[0], seg[1]])
                pts_b.append([-seg[5], -seg[3], seg[4]])
            uv_a, fa = project_world_points_to_rgb(
                np.asarray(pts_a, dtype=np.float64), pose_pos, pose_quat, t_gr, r_gr, K_view, D_view
            )
            uv_b, fb = project_world_points_to_rgb(
                np.asarray(pts_b, dtype=np.float64), pose_pos, pose_quat, t_gr, r_gr, K_view, D_view
            )
            for i in range(len(pts_a)):
                if fa[i] and fb[i] and np.all(np.isfinite(uv_a[i])) and np.all(np.isfinite(uv_b[i])):
                    pa = (int(round(uv_a[i, 0])), int(round(uv_a[i, 1])))
                    pb = (int(round(uv_b[i, 0])), int(round(uv_b[i, 1])))
                    cv2.line(rgb_view, pa, pb, (190, 175, 40), 1, cv2.LINE_AA)

        # Contorno proyectado del FOV de las gafas VITURE sobre la cámara RGB
        fov_uv = project_display_fov_to_rgb(
            pose_pos, pose_quat, z_fl, core.calib.display_optics, t_gr, r_gr, K_view, D_view
        )
        if fov_uv is not None:
            fov_poly = np.round(fov_uv).astype(np.int32).reshape(-1, 1, 2)
            cv2.polylines(rgb_view, [fov_poly], True, (220, 195, 70), 1, cv2.LINE_AA)

        # Líneas transversales ancladas en el plano Z = z_floor_m
        for line in status.lines_snapshot:
            pts_w = line.corners_world()
            uv, front = project_world_points_to_rgb(
                pts_w, pose_pos, pose_quat, t_gr, r_gr, K_view, D_view
            )
            if not np.all(front) or not np.all(np.isfinite(uv)):
                continue
            poly = np.round(uv).astype(np.int32).reshape(-1, 1, 2)
            if line.in_glasses_fov:
                cv2.fillPoly(rgb_view, [poly], (35, 230, 75))
                cv2.polylines(rgb_view, [poly], True, (180, 255, 195), 1, cv2.LINE_AA)
            else:
                cv2.polylines(rgb_view, [poly], True, (40, 200, 220), 2, cv2.LINE_AA)
            ctr = np.mean(uv, axis=0)
            if 0 <= ctr[0] < cam_w and 0 <= ctr[1] < cam_h:
                cv2.putText(
                    rgb_view,
                    f"#{line.line_id} {line.dist_along_track_m:.2f}m",
                    (int(ctr[0]) - 26, int(ctr[1]) - 6),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.40,
                    (245, 255, 245) if line.in_glasses_fov else (180, 240, 255),
                    1,
                    cv2.LINE_AA,
                )

    state_colors = {
        "ACTIVE_VISIBLE": (40, 220, 80),
        "ACTIVE_OUT_OF_FOV": (0, 200, 255),
        "WAIT_FLOOR_CALIB": (0, 165, 255),
        "TRACKING_LOST": (60, 60, 245),
    }
    badge_col = state_colors.get(status.state_code, (180, 180, 180))
    cv2.rectangle(rgb_view, (10, 10), (350, 40), (14, 15, 18), -1)
    cv2.rectangle(rgb_view, (10, 10), (350, 40), badge_col, 2)
    cv2.putText(
        rgb_view,
        f"{status.state_code} ({status.glasses_visible_lines}/{status.world_lines})",
        (18, 30),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.54,
        badge_col,
        2,
        cv2.LINE_AA,
    )

    if recording:
        cv2.circle(rgb_view, (cam_w - 64, 24), 7, (40, 40, 245), -1)
        cv2.putText(rgb_view, "REC", (cam_w - 50, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (70, 70, 255), 2)

    y_cam0 = 38
    canvas[y_cam0 : y_cam0 + cam_h, 12 : 12 + cam_w] = rgb_view

    # Barra inferior izquierda: estado de calibración + últimos eventos + atajos
    warns = core.calib.uncalibrated_warnings()
    warn_txt = "Calib optica/RGB: OK" if not warns else "Nominal: " + ", ".join(warns)
    warn_col = (100, 220, 130) if not warns else (80, 200, 255)
    cv2.putText(
        canvas,
        f"Suelo={status.floor_calib_state} | {warn_txt}"[:94],
        (14, y_cam0 + cam_h + 24),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.43,
        warn_col,
        1,
        cv2.LINE_AA,
    )
    ev_tail = " | ".join(f"{e.t_s:.1f}s:{e.kind}" for e in status.recent_events[-3:]) if status.recent_events else "sin eventos"
    cv2.putText(
        canvas,
        f"Eventos: {ev_tail}"[:96],
        (14, y_cam0 + cam_h + 48),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.41,
        (185, 200, 210),
        1,
        cv2.LINE_AA,
    )
    cv2.putText(
        canvas,
        "Atajos: [C]Calib.Piso  [T]Toque  [G]Rejilla  [L]FijarRumbo  [R]Recentrar  [+/-]5cm  [[/]]1cm  [H]HUD  [V]Rec  [W]Guardar  [Q]Salir",
        (14, panel_h - 14),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.42,
        (215, 220, 230),
        1,
        cv2.LINE_AA,
    )

    # 2. Mapa métrico superior BEV (460x320) en columna derecha
    bx = cam_w + 24
    bev_w, bev_h = 468, 320
    bev = np.full((bev_h, bev_w, 3), 22, dtype=np.uint8)
    span_m = 6.0
    px_per_m = 44.0
    cx_bev = bev_w // 2
    cy_bev = bev_h // 2 + 12

    ux, uy = float(status.pos_ros[0]), float(status.pos_ros[1])

    def world_to_bev(wx: float, wy: float) -> Tuple[int, int]:
        # +X adelante -> arriba (-py), +Y izquierda -> izquierda (-px)
        dx = wx - ux
        dy = wy - uy
        px = int(round(cx_bev - dy * px_per_m))
        py = int(round(cy_bev - dx * px_per_m))
        return px, py

    # Grilla métrica cada 0.5m anclada al origen del mundo
    x_min = math.floor((ux - span_m * 0.5) * 2.0) * 0.5
    x_max = math.ceil((ux + span_m * 0.5) * 2.0) * 0.5
    y_min = math.floor((uy - span_m * 0.5) * 2.0) * 0.5
    y_max = math.ceil((uy + span_m * 0.5) * 2.0) * 0.5
    gx = x_min
    while gx <= x_max + 1e-6:
        p0 = world_to_bev(gx, y_min)
        p1 = world_to_bev(gx, y_max)
        col = (44, 48, 54) if abs(round(gx) - gx) > 0.05 else (58, 64, 72)
        cv2.line(bev, p0, p1, col, 1)
        gx += 0.5
    gy = y_min
    while gy <= y_max + 1e-6:
        p0 = world_to_bev(x_min, gy)
        p1 = world_to_bev(x_max, gy)
        col = (44, 48, 54) if abs(round(gy) - gy) > 0.05 else (58, 64, 72)
        cv2.line(bev, p0, p1, col, 1)
        gy += 0.5

    # Origen calibrado
    if core.calib_origin_xy is not None:
        ox, oy = world_to_bev(float(core.calib_origin_xy[0]), float(core.calib_origin_xy[1]))
        if 0 <= ox < bev_w and 28 <= oy < bev_h:
            cv2.circle(bev, (ox, oy), 4, (200, 140, 60), 1, cv2.LINE_AA)
            cv2.putText(bev, "O", (ox + 5, oy - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (200, 140, 60), 1)

    # Estela del usuario
    if len(core.trail_xy) >= 2:
        pts_tr = [world_to_bev(float(p[0]), float(p[1])) for p in core.trail_xy]
        cv2.polylines(bev, [np.asarray(pts_tr, dtype=np.int32)], False, (120, 170, 210), 1, cv2.LINE_AA)

    # Líneas ancladas en el plano
    for ln in status.lines_snapshot:
        c_xy = ln.corners_xy()
        poly = np.asarray([world_to_bev(float(p[0]), float(p[1])) for p in c_xy], dtype=np.int32).reshape(-1, 1, 2)
        col = (40, 225, 80) if ln.in_glasses_fov else (40, 160, 190)
        cv2.fillPoly(bev, [poly], col)
        pc = world_to_bev(float(ln.center_xy[0]), float(ln.center_xy[1]))
        if 4 <= pc[0] < bev_w - 30 and 30 <= pc[1] < bev_h - 6:
            y_off = -5 if (ln.line_id % 2 == 0) else 12
            cv2.putText(bev, f"#{ln.line_id}", (pc[0] - 10, pc[1] + y_off), cv2.FONT_HERSHEY_SIMPLEX, 0.32, (235, 245, 235), 1, cv2.LINE_AA)

    # Flechas en BEV: PISTA (blanco), CABEZA (cian), MOVIMIENTO (amarillo)
    cv2.circle(bev, (cx_bev, cy_bev), 5, (255, 255, 255), -1)
    tr_rad = math.radians(status.track_heading_deg)
    pt_tr = world_to_bev(ux + 0.90 * math.cos(tr_rad), uy + 0.90 * math.sin(tr_rad))
    cv2.arrowedLine(bev, (cx_bev, cy_bev), pt_tr, (230, 230, 230), 1, cv2.LINE_AA, tipLength=0.20)

    hd_rad = math.radians(status.head_yaw_deg)
    pt_hd = world_to_bev(ux + 0.72 * math.cos(hd_rad), uy + 0.72 * math.sin(hd_rad))
    cv2.arrowedLine(bev, (cx_bev, cy_bev), pt_hd, (255, 215, 40), 2, cv2.LINE_AA, tipLength=0.25)

    if status.move_heading_deg is not None:
        mv_rad = math.radians(status.move_heading_deg)
        pt_mv = world_to_bev(ux + 0.85 * math.cos(mv_rad), uy + 0.85 * math.sin(mv_rad))
        cv2.arrowedLine(bev, (cx_bev, cy_bev), pt_mv, (40, 225, 255), 2, cv2.LINE_AA, tipLength=0.25)

    # Barra superior del BEV
    cv2.rectangle(bev, (0, 0), (bev_w, 26), (16, 18, 22), -1)
    cv2.putText(
        bev,
        "BEV (0.5m) | Cian=Cabeza  Amarillo=Mov  Blanco=Pista",
        (8, 17),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.40,
        (215, 225, 235),
        1,
        cv2.LINE_AA,
    )
    cv2.rectangle(bev, (0, 0), (bev_w - 1, bev_h - 1), (55, 62, 72), 1)
    canvas[y_cam0 : y_cam0 + bev_h, bx : bx + bev_w] = bev

    # 3. Telemetría geométrica detallada debajo del BEV
    ty = y_cam0 + bev_h + 22
    h_cur = f"{status.current_height_above_floor_m:.2f}m" if status.current_height_above_floor_m is not None else "N/A"
    z_fl_str = f"{status.z_floor_m:+.2f}m" if status.z_floor_m is not None else "UNSET"
    mv_str = f"{status.move_heading_deg:+.1f}" if status.move_heading_deg is not None else "QUIETO"
    hm_str = f"{status.head_vs_move_deg:+.1f}" if status.head_vs_move_deg is not None else "N/A"
    sync_str = f"{sync_ms_val:.1f}ms" if sync_ms_val is not None else "N/A"

    tele = [
        (f"Motivo: {status.visibility_reason}", badge_col),
        (f"6DoF: {'OK' if status.pose_status == 0 else 'LOST'} gen={status.recenter_gen} | dist={status.total_distance_m:.2f}m | sync={sync_str}", (225, 230, 235)),
        (f"XYZ(m): ({status.pos_ros[0]:+.2f}, {status.pos_ros[1]:+.2f}, {status.pos_ros[2]:+.2f}) | z_floor={z_fl_str}", (225, 230, 235)),
        (f"Altura cfg={status.eye_height_m:.2f}m | actual={h_cur} | modo={status.heading_mode}", (225, 230, 235)),
        (f"YPR cabeza: {status.ypr_deg[0]:+.1f} / {status.ypr_deg[1]:+.1f} / {status.ypr_deg[2]:+.1f} deg", (225, 230, 235)),
        (f"Mov={mv_str} ({status.speed_mps:.2f}m/s) | Cab-Mov={hm_str} | Pista={status.head_vs_track_deg:+.1f}", (225, 230, 235)),
        (f"Lineas: gafas={status.glasses_visible_lines} rgb={status.rgb_visible_lines} mundo={status.world_lines} | Rejilla={'ON' if status.show_tile_grid else 'OFF'}", (225, 230, 235)),
    ]
    for idx, (txt, col) in enumerate(tele):
        cv2.putText(
            canvas,
            txt[:60],
            (bx, ty + idx * 24),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.39,
            col,
            1,
            cv2.LINE_AA,
        )
    return canvas


PREVIEW_PARAM_SPECS: List[Tuple[str, str, float]] = [
    ("spacing", "[1] Sep", 0.02),
    ("width", "[2] Ancho", 0.05),
    ("thickness", "[3] Grosor", 0.25),
    ("max_lines", "[4] MaxLin", 1.0),
    ("gaze_angle", "[5] Mirada", 2.0),
    ("eye_height", "[6] Altura", 0.02),
    ("pitch_offset", "[7] PitchOpt", 0.5),
    ("hfov", "[8] HFOV", 0.5),
]

PREVIEW_ACTION_SPECS: List[Tuple[str, Dict[str, Any]]] = [
    ("[C] Calib.Suelo", {"cmd": "calibrate_floor"}),
    ("[T] Toque", {"cmd": "calibrate_touch"}),
    ("[L] Modo Rumbo", {"cmd": "cycle_heading_mode"}),
    ("[D] Solo Abajo", {"cmd": "toggle_down_gaze"}),
    ("[R] Recentrar", {"cmd": "recenter"}),
    ("[W] Guardar", {"cmd": "save_calibration"}),
    ("[Q] Salir", {"cmd": "quit"}),
]


def get_preview_button_rects() -> List[Tuple[Tuple[int, int, int, int], Dict[str, Any], str]]:
    """Devuelve lista de ((x0, y0, x1, y1), cmd_payload, label) para clics en el visor Mac V0.3.2."""
    rects: List[Tuple[Tuple[int, int, int, int], Dict[str, Any], str]] = []
    card_w, card_h, gap = 150, 68, 7
    x_start, y_cards = 14, 526
    for idx, (param, label, step) in enumerate(PREVIEW_PARAM_SPECS):
        x0 = x_start + idx * (card_w + gap)
        y0 = y_cards
        rects.append(((x0, y0, x0 + card_w, y0 + 40), {"cmd": "select_param", "param": param}, label))
        rects.append(((x0 + 6, y0 + 42, x0 + 70, y0 + 64), {"cmd": "adjust_param", "param": param, "delta": -step}, "-"))
        rects.append(((x0 + 80, y0 + 42, x0 + 144, y0 + 64), {"cmd": "adjust_param", "param": param, "delta": step}, "+"))

    btn_w, btn_h, btn_gap = 172, 36, 8
    y_btn = 606
    for idx, (label, payload) in enumerate(PREVIEW_ACTION_SPECS):
        bx0 = 14 + idx * (btn_w + btn_gap)
        rects.append(((bx0, y_btn, bx0 + btn_w, y_btn + btn_h), dict(payload), label))
    return rects


def compose_preview_dashboard(
    core: SpatialFloorCore,
    status: SpatialStatus,
    recording: bool = False,
    selected_param: str = "spacing",
    save_toast: str = "",
    highlight_projection_area: bool = False,
) -> np.ndarray:
    """Compone panel interactivo 1280x680 para ANDA V0.3.2 Preview en la pantalla del Mac."""
    cam_x, y_cam0, cam_w, cam_h = CAMERA_RECT
    panel_w, panel_h = 1280, 680
    canvas = np.empty((panel_h, panel_w, 3), dtype=np.uint8)
    cv2.rectangle(canvas, (0, 0), (panel_w, panel_h), (16, 18, 22), -1)

    # Franja superior
    cv2.rectangle(canvas, (0, 0), (panel_w, 34), (24, 34, 46), -1)
    cv2.putText(
        canvas,
        "ANDA V0.3.2 PREVIEW | ECO 60Hz | GAFAS: SOLO LINEAS VERDES | SUELO PLANO",
        (14, 22),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.47,
        (115, 225, 255),
        1,
        cv2.LINE_AA,
    )

    mode_map = {
        "move_aligned": ("MODO: ESTABLE", (45, 210, 95)),
        "hybrid_preview": ("MODO: EXPERIMENTAL", (40, 195, 255)),
        "locked": ("MODO: BLOQUEADO", (70, 145, 255)),
    }
    mode_txt, mode_col = mode_map.get(status.heading_mode, (status.heading_mode, (200, 200, 200)))
    cv2.rectangle(canvas, (panel_w - 230, 5), (panel_w - 12, 29), (16, 20, 26), -1)
    cv2.rectangle(canvas, (panel_w - 230, 5), (panel_w - 12, 29), mode_col, 1)
    cv2.putText(canvas, mode_txt, (panel_w - 220, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.45, mode_col, 1, cv2.LINE_AA)

    if save_toast:
        cv2.rectangle(canvas, (panel_w - 490, 5), (panel_w - 240, 29), (26, 75, 42), -1)
        cv2.putText(canvas, save_toast[:28], (panel_w - 480, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.43, (170, 255, 190), 1, cv2.LINE_AA)

    # 1. Vista cámara RGB
    if core.latest_rgb_bgr is not None:
        rgb_view = cv2.resize(core.latest_rgb_bgr, (cam_w, cam_h), interpolation=cv2.INTER_LINEAR)
    else:
        rgb_view = np.full((cam_h, cam_w, 3), 24, dtype=np.uint8)
        cv2.putText(
            rgb_view,
            "Esperando camara RGB frontal VITURE...",
            (130, cam_h // 2),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.75,
            (180, 180, 180),
            2,
        )

    synced = (
        core.pose_buffer.lookup(core.latest_rgb_mono_ns, expected_gen=status.recenter_gen)
        if core.latest_rgb_mono_ns > 0
        else None
    )
    latest_pose = core.pose_buffer.latest
    pose_pos = synced[0] if synced is not None else (latest_pose.pos_ros if latest_pose is not None else None)
    pose_quat = synced[1] if synced is not None else (latest_pose.quat_ros_xyzw if latest_pose is not None else None)
    pose_ok = (synced is not None) or (latest_pose is not None and latest_pose.status == 0)
    sync_ms_val = synced[2] if synced is not None else None

    if pose_ok and pose_pos is not None and pose_quat is not None and status.z_floor_m is not None:
        K_view, D_view = core.calib.rgb_camera.intrinsics_for_size(cam_w, cam_h)
        t_gr = core.calib.rgb_extrinsic.translation_m
        r_gr = core.calib.rgb_extrinsic.rotation_matrix()
        z_fl = float(status.z_floor_m)

        fov_uv = project_display_fov_to_rgb(
            pose_pos, pose_quat, z_fl, core.calib.display_optics, t_gr, r_gr, K_view, D_view
        )
        if fov_uv is not None:
            fov_poly = np.round(fov_uv).astype(np.int32).reshape(-1, 1, 2)
            if highlight_projection_area:
                mask_in = np.zeros((cam_h, cam_w), dtype=np.uint8)
                cv2.fillPoly(mask_in, [fov_poly], 255)
                dimmed = cv2.convertScaleAbs(rgb_view, alpha=0.68)
                cv2.copyTo(rgb_view, mask_in, dimmed)
                rgb_view = dimmed
                cv2.polylines(rgb_view, [fov_poly], True, (220, 205, 70), 2, cv2.LINE_AA)
                p_b0 = (int(round(fov_uv[0, 0])), int(round(fov_uv[0, 1])))
                p_b1 = (int(round(fov_uv[1, 0])), int(round(fov_uv[1, 1])))
                cv2.line(rgb_view, p_b0, p_b1, (40, 175, 255), 3, cv2.LINE_AA)

                cv2.putText(
                    rgb_view,
                    "CAMARA RGB (72 deg)",
                    (12, 56),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.42,
                    (180, 198, 215),
                    1,
                    cv2.LINE_AA,
                )
                top_x = int(np.clip(min(fov_uv[2, 0], fov_uv[3, 0]) + 6, 12, cam_w - 250))
                top_y = int(np.clip(min(fov_uv[2, 1], fov_uv[3, 1]) + 16, 62, cam_h - 40))
                cv2.putText(
                    rgb_view,
                    "AREA PROYECTABLE OLED (44.5 deg)",
                    (top_x, top_y),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.42,
                    (15, 18, 22),
                    3,
                    cv2.LINE_AA,
                )
                cv2.putText(
                    rgb_view,
                    "AREA PROYECTABLE OLED (44.5 deg)",
                    (top_x, top_y),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.42,
                    (235, 220, 95),
                    1,
                    cv2.LINE_AA,
                )
                bot_x = int(np.clip(0.5 * (p_b0[0] + p_b1[0]) - 64, 12, cam_w - 150))
                bot_y = int(np.clip(0.5 * (p_b0[1] + p_b1[1]) + 15, 78, cam_h - 8))
                cv2.putText(
                    rgb_view,
                    "LIMITE INF. OLED",
                    (bot_x, bot_y),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.40,
                    (15, 18, 22),
                    3,
                    cv2.LINE_AA,
                )
                cv2.putText(
                    rgb_view,
                    "LIMITE INF. OLED",
                    (bot_x, bot_y),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.40,
                    (70, 195, 255),
                    1,
                    cv2.LINE_AA,
                )
            else:
                cv2.polylines(rgb_view, [fov_poly], True, (200, 185, 65), 1, cv2.LINE_AA)

        first_active_id: Optional[int] = None
        if highlight_projection_area:
            act_vis = [
                l
                for l in status.lines_snapshot
                if (not l.is_retiring) and l.in_glasses_fov and status.state_code != "ACTIVE_GAZE_HIDDEN" and l.opacity > 0.05
            ]
            if act_vis:
                first_active_id = min(act_vis, key=lambda l: l.dist_along_track_m).line_id

        for line in status.lines_snapshot:
            if status.state_code != "ACTIVE_GAZE_HIDDEN" and line.opacity <= 0.02:
                continue
            if line.local_opacity <= 0.02:
                continue
            pts_w = line.corners_world()
            uv, front = project_world_points_to_rgb(
                pts_w, pose_pos, pose_quat, t_gr, r_gr, K_view, D_view
            )
            if not np.all(front) or not np.all(np.isfinite(uv)):
                continue
            poly = np.round(uv).astype(np.int32).reshape(-1, 1, 2)
            if line.in_glasses_fov and status.state_code != "ACTIVE_GAZE_HIDDEN":
                alpha = float(np.clip(line.opacity, 0.0, 1.0))
                if alpha >= 0.99:
                    cv2.fillPoly(rgb_view, [poly], (35, 230, 75))
                    cv2.polylines(rgb_view, [poly], True, (185, 255, 195), 1, cv2.LINE_AA)
                else:
                    x0 = max(0, int(np.min(poly[:, 0, 0])) - 2)
                    y0 = max(0, int(np.min(poly[:, 0, 1])) - 2)
                    x1 = min(cam_w, int(np.max(poly[:, 0, 0])) + 3)
                    y1 = min(cam_h, int(np.max(poly[:, 0, 1])) + 3)
                    if x1 > x0 and y1 > y0:
                        patch = rgb_view[y0:y1, x0:x1].copy()
                        poly_loc = poly.copy()
                        poly_loc[:, 0, 0] -= x0
                        poly_loc[:, 0, 1] -= y0
                        cv2.fillPoly(patch, [poly_loc], (35, 230, 75))
                        cv2.polylines(patch, [poly_loc], True, (185, 255, 195), 1, cv2.LINE_AA)
                        cv2.addWeighted(patch, alpha, rgb_view[y0:y1, x0:x1], 1.0 - alpha, 0.0, dst=rgb_view[y0:y1, x0:x1])
            else:
                alpha_out = float(np.clip(line.local_opacity, 0.0, 1.0))
                if alpha_out >= 0.99:
                    cv2.polylines(rgb_view, [poly], True, (40, 200, 225), 2, cv2.LINE_AA)
                else:
                    x0 = max(0, int(np.min(poly[:, 0, 0])) - 3)
                    y0 = max(0, int(np.min(poly[:, 0, 1])) - 3)
                    x1 = min(cam_w, int(np.max(poly[:, 0, 0])) + 4)
                    y1 = min(cam_h, int(np.max(poly[:, 0, 1])) + 4)
                    if x1 > x0 and y1 > y0:
                        patch = rgb_view[y0:y1, x0:x1].copy()
                        poly_loc = poly.copy()
                        poly_loc[:, 0, 0] -= x0
                        poly_loc[:, 0, 1] -= y0
                        cv2.polylines(patch, [poly_loc], True, (40, 200, 225), 2, cv2.LINE_AA)
                        cv2.addWeighted(patch, alpha_out, rgb_view[y0:y1, x0:x1], 1.0 - alpha_out, 0.0, dst=rgb_view[y0:y1, x0:x1])
            if line.local_opacity >= 0.25:
                ctr = np.mean(uv, axis=0)
                if 0 <= ctr[0] < cam_w and 0 <= ctr[1] < cam_h:
                    lbl = (
                        f"1a:{line.dist_along_track_m:.2f}m"
                        if (first_active_id is not None and line.line_id == first_active_id)
                        else f"#{line.line_id}"
                    )
                    cv2.putText(
                        rgb_view,
                        lbl,
                        (int(ctr[0]) - 10, int(ctr[1]) - 5),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.38 if (first_active_id is not None and line.line_id == first_active_id) else 0.36,
                        (255, 245, 160) if (first_active_id is not None and line.line_id == first_active_id) else ((240, 255, 240) if line.in_glasses_fov else (180, 240, 255)),
                        1,
                        cv2.LINE_AA,
                    )

    state_colors = {
        "ACTIVE_VISIBLE": (40, 220, 80),
        "ACTIVE_OUT_OF_FOV": (0, 200, 255),
        "ACTIVE_GAZE_HIDDEN": (210, 180, 50),
        "WAIT_FLOOR_CALIB": (0, 165, 255),
        "TRACKING_LOST": (60, 60, 245),
    }
    badge_col = state_colors.get(status.state_code, (180, 180, 180))
    cv2.rectangle(rgb_view, (10, 10), (410, 40), (14, 15, 18), -1)
    cv2.rectangle(rgb_view, (10, 10), (410, 40), badge_col, 2)
    badge_txt = (
        f"OCULTO AL FRENTE ({status.world_lines} ancladas)"
        if status.state_code == "ACTIVE_GAZE_HIDDEN"
        else f"{status.state_code} ({status.glasses_visible_lines}/{status.world_lines})"
    )
    cv2.putText(rgb_view, badge_txt, (18, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.50, badge_col, 2, cv2.LINE_AA)

    mot_colors = {
        "WALKING": (50, 225, 95),
        "PAUSE": (165, 180, 195),
        "HEAD_SCAN": (45, 210, 250),
        "HANDLING": (210, 90, 245),
    }
    mot_col = mot_colors.get(status.motion_state, (190, 190, 190))
    cv2.rectangle(rgb_view, (cam_w - 145, 10), (cam_w - 10, 38), (14, 15, 18), -1)
    cv2.rectangle(rgb_view, (cam_w - 145, 10), (cam_w - 10, 38), mot_col, 1)
    cv2.putText(rgb_view, status.motion_state, (cam_w - 135, 29), cv2.FONT_HERSHEY_SIMPLEX, 0.48, mot_col, 1, cv2.LINE_AA)

    if recording:
        cv2.circle(rgb_view, (cam_w - 196, 24), 7, (40, 40, 245), -1)
        cv2.putText(rgb_view, "REC", (cam_w - 183, 29), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (70, 70, 255), 2)

    canvas[y_cam0 : y_cam0 + cam_h, cam_x : cam_x + cam_w] = rgb_view

    # Info bajo cámara
    warns = core.calib.uncalibrated_warnings()
    warn_txt = "Calib: OK" if not warns else "Nominal: " + ", ".join(warns)
    warn_col = (100, 220, 130) if not warns else (80, 200, 255)
    cv2.putText(
        canvas,
        f"Suelo={status.floor_calib_state} | Pitch={status.ypr_deg[1]:+.1f} deg (umbral={status.down_gaze_enter_deg:.0f}) | {warn_txt}"[:98],
        (14, y_cam0 + cam_h + 22),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.41,
        warn_col,
        1,
        cv2.LINE_AA,
    )
    ev_tail = " | ".join(f"{e.t_s:.1f}s:{e.kind}" for e in status.recent_events[-3:]) if status.recent_events else "sin eventos"
    cv2.putText(
        canvas,
        f"Eventos: {ev_tail}"[:98],
        (14, y_cam0 + cam_h + 44),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.40,
        (185, 200, 210),
        1,
        cv2.LINE_AA,
    )

    # 2. Mapa BEV derecha arriba
    bx, bev_y, bev_w, bev_h = MOVEMENT_MAP_RECT
    bev = np.full((bev_h, bev_w, 3), 22, dtype=np.uint8)
    span_m = 6.0
    px_per_m = 42.0
    cx_bev = bev_w // 2
    cy_bev = bev_h // 2 + 12
    ux, uy = float(status.pos_ros[0]), float(status.pos_ros[1])

    def world_to_bev(wx: float, wy: float) -> Tuple[int, int]:
        dx = wx - ux
        dy = wy - uy
        return int(round(cx_bev - dy * px_per_m)), int(round(cy_bev - dx * px_per_m))

    x_min = math.floor((ux - span_m * 0.5) * 2.0) * 0.5
    x_max = math.ceil((ux + span_m * 0.5) * 2.0) * 0.5
    y_min = math.floor((uy - span_m * 0.5) * 2.0) * 0.5
    y_max = math.ceil((uy + span_m * 0.5) * 2.0) * 0.5
    gx = x_min
    while gx <= x_max + 1e-6:
        col = (44, 48, 54) if abs(round(gx) - gx) > 0.05 else (58, 64, 72)
        cv2.line(bev, world_to_bev(gx, y_min), world_to_bev(gx, y_max), col, 1)
        gx += 0.5
    gy = y_min
    while gy <= y_max + 1e-6:
        col = (44, 48, 54) if abs(round(gy) - gy) > 0.05 else (58, 64, 72)
        cv2.line(bev, world_to_bev(x_min, gy), world_to_bev(x_max, gy), col, 1)
        gy += 0.5

    if core.calib_origin_xy is not None:
        ox, oy = world_to_bev(float(core.calib_origin_xy[0]), float(core.calib_origin_xy[1]))
        if 0 <= ox < bev_w and 28 <= oy < bev_h:
            cv2.circle(bev, (ox, oy), 4, (200, 140, 60), 1, cv2.LINE_AA)

    if len(core.trail_xy) >= 2:
        pts_tr = [world_to_bev(float(p[0]), float(p[1])) for p in core.trail_xy]
        cv2.polylines(bev, [np.asarray(pts_tr, dtype=np.int32)], False, (120, 170, 210), 1, cv2.LINE_AA)

    if highlight_projection_area and pose_ok and pose_pos is not None and pose_quat is not None and status.z_floor_m is not None:
        K_bev, _ = core.calib.rgb_camera.intrinsics_for_size(cam_w, cam_h)
        t_gr_b = core.calib.rgb_extrinsic.translation_m
        r_gr_b = core.calib.rgb_extrinsic.rotation_matrix()
        rgb_fp = project_rgb_floor_footprint_world(
            pose_pos, pose_quat, float(status.z_floor_m), t_gr_b, r_gr_b, K_bev, cam_w, cam_h, max_dist_m=5.5
        )
        if rgb_fp is not None:
            rgb_bev_poly = np.asarray([world_to_bev(float(p[0]), float(p[1])) for p in rgb_fp], dtype=np.int32).reshape(-1, 1, 2)
            cv2.polylines(bev, [rgb_bev_poly], True, (110, 130, 155), 1, cv2.LINE_AA)

        disp_fp = project_display_floor_footprint_world(
            pose_pos, pose_quat, float(status.z_floor_m), core.calib.display_optics, max_dist_m=5.5
        )
        if disp_fp is not None:
            disp_pts = [world_to_bev(float(p[0]), float(p[1])) for p in disp_fp]
            disp_bev_poly = np.asarray(disp_pts, dtype=np.int32).reshape(-1, 1, 2)
            bev_ov = bev.copy()
            cv2.fillPoly(bev_ov, [disp_bev_poly], (70, 75, 42))
            cv2.addWeighted(bev_ov, 0.25, bev, 0.75, 0.0, dst=bev)
            cv2.polylines(bev, [disp_bev_poly], True, (210, 195, 70), 1, cv2.LINE_AA)
            cv2.line(bev, disp_pts[0], disp_pts[1], (40, 175, 255), 2, cv2.LINE_AA)

    for ln in status.lines_snapshot:
        if ln.local_opacity <= 0.02:
            continue
        c_xy = ln.corners_xy()
        poly = np.asarray([world_to_bev(float(p[0]), float(p[1])) for p in c_xy], dtype=np.int32).reshape(-1, 1, 2)
        col = (40, 225, 80) if (ln.in_glasses_fov and status.state_code != "ACTIVE_GAZE_HIDDEN") else (40, 165, 195)
        alpha_bev = float(np.clip(ln.local_opacity, 0.0, 1.0))
        if alpha_bev >= 0.99:
            cv2.fillPoly(bev, [poly], col)
        else:
            x0 = max(0, int(np.min(poly[:, 0, 0])) - 1)
            y0 = max(0, int(np.min(poly[:, 0, 1])) - 1)
            x1 = min(bev_w, int(np.max(poly[:, 0, 0])) + 2)
            y1 = min(bev_h, int(np.max(poly[:, 0, 1])) + 2)
            if x1 > x0 and y1 > y0:
                patch = bev[y0:y1, x0:x1].copy()
                poly_loc = poly.copy()
                poly_loc[:, 0, 0] -= x0
                poly_loc[:, 0, 1] -= y0
                cv2.fillPoly(patch, [poly_loc], col)
                cv2.addWeighted(patch, alpha_bev, bev[y0:y1, x0:x1], 1.0 - alpha_bev, 0.0, dst=bev[y0:y1, x0:x1])

    cv2.circle(bev, (cx_bev, cy_bev), 5, (255, 255, 255), -1)
    tr_rad = math.radians(status.track_heading_deg)
    cv2.arrowedLine(bev, (cx_bev, cy_bev), world_to_bev(ux + 0.90 * math.cos(tr_rad), uy + 0.90 * math.sin(tr_rad)), (230, 230, 230), 1, cv2.LINE_AA, tipLength=0.20)
    hd_rad = math.radians(status.head_yaw_deg)
    cv2.arrowedLine(bev, (cx_bev, cy_bev), world_to_bev(ux + 0.72 * math.cos(hd_rad), uy + 0.72 * math.sin(hd_rad)), (255, 215, 40), 2, cv2.LINE_AA, tipLength=0.25)
    if status.move_heading_deg is not None:
        mv_rad = math.radians(status.move_heading_deg)
        cv2.arrowedLine(bev, (cx_bev, cy_bev), world_to_bev(ux + 0.85 * math.cos(mv_rad), uy + 0.85 * math.sin(mv_rad)), (40, 225, 255), 2, cv2.LINE_AA, tipLength=0.25)

    cv2.rectangle(bev, (0, 0), (bev_w, 24), (16, 18, 22), -1)
    bev_title = (
        "BEV | Gris=RGB(72d) Oro=OLED(44.5d) Ambar=Lim.Inf"
        if highlight_projection_area
        else "BEV (0.5m) | Cian=Cabeza  Amarillo=Mov  Blanco=Pista"
    )
    cv2.putText(bev, bev_title, (8, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.39, (215, 225, 235), 1, cv2.LINE_AA)
    cv2.rectangle(bev, (0, 0), (bev_w - 1, bev_h - 1), (55, 62, 72), 1)
    canvas[bev_y : bev_y + bev_h, bx : bx + bev_w] = bev

    # 3. Telemetría derecha medio
    ty = bev_y + bev_h + 22
    h_cur = f"{status.current_height_above_floor_m:.2f}m" if status.current_height_above_floor_m is not None else "N/A"
    sync_str = f"{sync_ms_val:.1f}ms" if sync_ms_val is not None else "N/A"
    if highlight_projection_area or status.near_proximity_enabled:
        d1_str = f"{status.first_visible_dist_m:.2f}m" if status.first_visible_dist_m is not None else "N/A"
        lim_str = f"{status.oled_near_bound_m:+.2f}m" if status.oled_near_bound_m is not None else "N/A"
        wm_str = f"{status.wasted_near_m:.2f}m" if status.wasted_near_m is not None else "N/A"
        wp_str = f"{status.wasted_near_oled_pct:.0f}%" if status.wasted_near_oled_pct is not None else "N/A"
        line6 = (
            f"1aRef={d1_str} | LimOLED={lim_str} | Desap={wm_str} ({wp_str}) | Prox={'ON' if status.near_proximity_enabled else 'OFF'}",
            (235, 225, 130),
        )
    else:
        line6 = (
            f"Optica: pitch_off={core.calib.display_optics.pitch_offset_deg:+.1f} deg | hfov={core.calib.display_optics.hfov_deg:.1f} deg",
            (215, 225, 235),
        )
    tele = [
        (f"Motivo: {status.visibility_reason}", badge_col),
        (f"6DoF={'OK' if status.pose_status == 0 else 'LOST'} gen={status.recenter_gen} | dist={status.total_distance_m:.2f}m | v_comp={status.v_comp_mps:.2f}m/s", (225, 230, 235)),
        (f"Altura H={status.eye_height_m:.2f}m (actual={h_cur}) | sync={sync_str} | az={status.az_rms:.2f}", (225, 230, 235)),
        (f"YPR={status.ypr_deg[0]:+.1f}/{status.ypr_deg[1]:+.1f}/{status.ypr_deg[2]:+.1f} | Cab-Pista={status.head_vs_track_deg:+.1f} deg", (225, 230, 235)),
        (
            f"Gafas={status.glasses_visible_lines}/{status.world_lines} Ret={status.retiring_lines} | SoloAbajo={'ON' if status.gaze_gate_enabled else 'OFF'} | Op={status.gaze_opacity:.2f}"
            if status.progressive_transition
            else f"Gafas={status.glasses_visible_lines}/{status.world_lines} | SoloAbajo={'ON' if status.gaze_gate_enabled else 'OFF'} | Opac={status.gaze_opacity:.2f}",
            (225, 230, 235),
        ),
        line6,
    ]
    for idx, (txt, col) in enumerate(tele):
        cv2.putText(canvas, txt[:62], (bx, ty + idx * 23), cv2.FONT_HERSHEY_SIMPLEX, 0.39, col, 1, cv2.LINE_AA)

    # Barra de anticipación de giro (y = ty + 6*23 - 6)
    ay = ty + 6 * 23 - 10
    if status.heading_mode == "hybrid_preview":
        cv2.putText(canvas, "Anticipacion:", (bx, ay + 11), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (180, 225, 255), 1, cv2.LINE_AA)
        bar_x0, bar_x1 = bx + 98, bx + bev_w - 6
        cv2.rectangle(canvas, (bar_x0, ay), (bar_x1, ay + 14), (42, 48, 56), -1)
        fill_w = int(round((bar_x1 - bar_x0) * max(0.0, min(1.0, status.anticipate_progress))))
        if fill_w > 0:
            cv2.rectangle(canvas, (bar_x0, ay), (bar_x0 + fill_w, ay + 14), (40, 200, 255), -1)
        cv2.rectangle(canvas, (bar_x0, ay), (bar_x1, ay + 14), (80, 95, 110), 1)
    else:
        cv2.putText(canvas, "Pulsa [L] para alternar Estable / Experimental / Bloq.", (bx, ay + 11), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (170, 185, 200), 1, cv2.LINE_AA)

    # 4. Panel inferior interactivo (8 tarjetas de parámetros + botones de acción)
    val_map = {
        "spacing": f"{status.step_spacing_m * 100.0:.0f} cm",
        "width": f"{status.line_length_m * 100.0:.0f} cm",
        "thickness": f"{status.thickness_cm:.1f} cm",
        "max_lines": f"{status.max_lines}",
        "gaze_angle": f"{status.down_gaze_enter_deg:.0f} deg",
        "eye_height": f"{status.eye_height_m:.2f} m",
        "pitch_offset": f"{core.calib.display_optics.pitch_offset_deg:+.1f} d",
        "hfov": f"{core.calib.display_optics.hfov_deg:.1f} d",
    }

    card_w, card_h, gap = 150, 68, 7
    x_start, y_cards = 14, 526
    for idx, (param, label, _) in enumerate(PREVIEW_PARAM_SPECS):
        x0 = x_start + idx * (card_w + gap)
        y0 = y_cards
        is_sel = param == selected_param
        bg = (30, 38, 48) if is_sel else (24, 27, 33)
        bd = (70, 215, 255) if is_sel else (58, 64, 74)
        cv2.rectangle(canvas, (x0, y0), (x0 + card_w, y0 + card_h), bg, -1)
        cv2.rectangle(canvas, (x0, y0), (x0 + card_w, y0 + card_h), bd, 2 if is_sel else 1)
        cv2.putText(canvas, label, (x0 + 8, y0 + 17), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (185, 205, 220), 1, cv2.LINE_AA)
        cv2.putText(canvas, val_map.get(param, ""), (x0 + 8, y0 + 36), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (240, 250, 240), 1, cv2.LINE_AA)

        # Botones [-] y [+]
        cv2.rectangle(canvas, (x0 + 6, y0 + 42), (x0 + 70, y0 + 64), (44, 50, 58), -1)
        cv2.rectangle(canvas, (x0 + 6, y0 + 42), (x0 + 70, y0 + 64), (82, 92, 106), 1)
        cv2.putText(canvas, "-", (x0 + 32, y0 + 58), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (230, 235, 240), 2, cv2.LINE_AA)

        cv2.rectangle(canvas, (x0 + 80, y0 + 42), (x0 + 144, y0 + 64), (44, 50, 58), -1)
        cv2.rectangle(canvas, (x0 + 80, y0 + 42), (x0 + 144, y0 + 64), (82, 92, 106), 1)
        cv2.putText(canvas, "+", (x0 + 106, y0 + 58), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (230, 235, 240), 2, cv2.LINE_AA)

    btn_w, btn_h, btn_gap = 172, 36, 8
    y_btn = 606
    for idx, (label, payload) in enumerate(PREVIEW_ACTION_SPECS):
        bx0 = 14 + idx * (btn_w + btn_gap)
        cmd = payload.get("cmd", "")
        if cmd == "save_calibration":
            bcol, bdr = (28, 64, 38), (75, 210, 110)
        elif cmd == "quit":
            bcol, bdr = (68, 30, 32), (215, 85, 85)
        elif cmd == "toggle_down_gaze" and status.gaze_gate_enabled:
            bcol, bdr = (28, 56, 72), (75, 195, 235)
        else:
            bcol, bdr = (30, 34, 42), (76, 86, 98)
        cv2.rectangle(canvas, (bx0, y_btn), (bx0 + btn_w, y_btn + btn_h), bcol, -1)
        cv2.rectangle(canvas, (bx0, y_btn), (bx0 + btn_w, y_btn + btn_h), bdr, 1)
        cv2.putText(canvas, label, (bx0 + 14, y_btn + 23), cv2.FONT_HERSHEY_SIMPLEX, 0.43, (235, 240, 245), 1, cv2.LINE_AA)

    cv2.putText(
        canvas,
        "Atajos: [1-8] Elegir param  [,/. o <-/->] Ajustar  [+/-] 5cm  [[/]] 1cm  [C] Calib  [L] Modo  [D] Mirada  [W] Guardar  [Q] Salir",
        (14, panel_h - 14),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.41,
        (205, 212, 222),
        1,
        cv2.LINE_AA,
    )
    return canvas


V033_PARAM_SPECS: List[Tuple[str, str, float]] = [
    ("spacing", "[1] Sep", 0.02),
    ("width", "[2] Ancho", 0.05),
    ("thickness", "[3] Grosor", 0.25),
    ("max_lines", "[4] Cant", 1.0),
    ("min_dist", "[5] DistMin", 0.02),
    ("gaze_enter", "[6] Incl.ON", 1.0),
    ("gaze_exit", "[7] Incl.OFF", 1.0),
    ("eye_height", "[8] AlturaP", 0.02),
    ("pitch_offset", "[9] PitchOpt", 0.5),
    ("hfov", "[0] HFOV", 0.5),
]

V033_ACTION_SPECS: List[Tuple[str, Dict[str, Any]]] = [
    ("[L] Modo", {"cmd": "cycle_heading_mode"}),
    ("[P] Prox", {"cmd": "toggle_near_proximity"}),
    ("[D] Mirada", {"cmd": "toggle_down_gaze"}),
    ("[F] Filtro", {"cmd": "toggle_motion_filter_mode"}),
    ("[V] Grabar", {"cmd": "toggle_record"}),
    ("[M] Incid.", {"cmd": "mark_incident"}),
    ("[W] Guardar", {"cmd": "save_calibration"}),
    ("[Q] Salir", {"cmd": "quit"}),
]


def get_v033_button_rects() -> List[Tuple[Tuple[int, int, int, int], Dict[str, Any], str]]:
    """Devuelve lista de ((x0, y0, x1, y1), cmd_payload, label) para clics en el visor Mac V0.3.3."""
    rects: List[Tuple[Tuple[int, int, int, int], Dict[str, Any], str]] = []
    card_w, card_h, gap = 244, 62, 8
    x_start, y_row0, y_row_step = 14, 536, 68
    for idx, (param, label, step) in enumerate(V033_PARAM_SPECS):
        row = idx // 5
        col = idx % 5
        x0 = x_start + col * (card_w + gap)
        y0 = y_row0 + row * y_row_step
        rects.append(((x0, y0, x0 + card_w, y0 + 36), {"cmd": "select_param", "param": param}, label))
        rects.append(((x0 + 8, y0 + 38, x0 + 114, y0 + 58), {"cmd": "adjust_param", "param": param, "delta": -step}, "-"))
        rects.append(((x0 + 130, y0 + 38, x0 + 236, y0 + 58), {"cmd": "adjust_param", "param": param, "delta": step}, "+"))

    btn_w, btn_h, btn_gap = 150, 36, 8
    y_btn = 680
    for idx, (label, payload) in enumerate(V033_ACTION_SPECS):
        bx0 = 14 + idx * (btn_w + btn_gap)
        rects.append(((bx0, y_btn, bx0 + btn_w, y_btn + btn_h), dict(payload), label))
    return rects


def compose_v033_dashboard(
    core: SpatialFloorCore,
    status: SpatialStatus,
    recording: bool = False,
    selected_param: str = "spacing",
    save_toast: str = "",
    highlight_projection_area: bool = True,
    incident_count: int = 0,
) -> np.ndarray:
    """Compone panel interactivo 1280x760 para ANDA V0.3.3 Preview en la pantalla del Mac."""
    base = compose_preview_dashboard(
        core,
        status,
        recording=recording,
        selected_param=selected_param,
        save_toast="",
        highlight_projection_area=highlight_projection_area,
    )
    panel_w, panel_h = 1280, 760
    canvas = np.empty((panel_h, panel_w, 3), dtype=np.uint8)
    cv2.rectangle(canvas, (0, 522), (panel_w, panel_h), (16, 18, 22), -1)
    # Copiar sección superior (cabecera, cámara RGB, BEV y telemetría) hasta y=522
    canvas[:522, :] = base[:522, :]

    # Reemplazar cabecera para reflejar V0.3.3
    cv2.rectangle(canvas, (0, 0), (panel_w, 34), (24, 34, 46), -1)
    cv2.putText(
        canvas,
        "ANDA V0.3.3 PREVIEW | ECO 60Hz OLED | PROGRESIVO + PROXIMIDAD + REGISTRO",
        (14, 22),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.46,
        (115, 225, 255),
        1,
        cv2.LINE_AA,
    )
    mode_map = {
        "move_aligned": ("MODO: ESTABLE", (45, 210, 95)),
        "hybrid_preview": ("MODO: HIBRIDO", (40, 195, 255)),
        "locked": ("MODO: BLOQUEADO", (70, 145, 255)),
    }
    mode_txt, mode_col = mode_map.get(status.heading_mode, (status.heading_mode, (200, 200, 200)))
    cv2.rectangle(canvas, (panel_w - 220, 5), (panel_w - 12, 29), (16, 20, 26), -1)
    cv2.rectangle(canvas, (panel_w - 220, 5), (panel_w - 12, 29), mode_col, 1)
    cv2.putText(canvas, mode_txt, (panel_w - 210, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.45, mode_col, 1, cv2.LINE_AA)

    hs = str(getattr(status, "tracker_health", "HEALTHY"))
    guard_on = bool(getattr(status, "tracker_guard_on", True))
    if not guard_on:
        h_txt, h_col = "SALUD: OFF [J]", (150, 150, 160)
    elif hs == "HEALTHY":
        h_txt, h_col = "SALUD: OK [J]", (95, 215, 120)
    else:
        h_txt, h_col = "SALUD: " + ("PERDIDO" if hs == "LOST" else "DEGRADADO"), (70, 90, 245)
    hx1, hx0 = panel_w - 214 - 212 - 14, panel_w - 214 - 212 - 14 - 170
    cv2.rectangle(canvas, (hx0, 5), (hx1, 29), (16, 20, 26), -1)
    cv2.rectangle(canvas, (hx0, 5), (hx1, 29), h_col, 1)
    cv2.putText(canvas, h_txt, (hx0 + 8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.44, h_col, 1, cv2.LINE_AA)

    if save_toast:
        is_inc = "INCIDENCIA" in save_toast.upper()
        t_bg = (30, 56, 86) if is_inc else (26, 75, 42)
        t_fg = (120, 220, 255) if is_inc else (170, 255, 190)
        cv2.rectangle(canvas, (panel_w - 500, 5), (panel_w - 230, 29), t_bg, -1)
        cv2.putText(canvas, save_toast[:30], (panel_w - 490, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.42, t_fg, 1, cv2.LINE_AA)

    # Franja extra bajo cámara/telemetría para frecuencia del filtro causal e incidencias
    cv2.rectangle(canvas, (14, 496), (panel_w - 14, 524), (20, 24, 30), -1)
    filt_tag = "ADAPT" if status.motion_filter_rate_mode == "adaptive" else (
        "FIJO" if status.motion_filter_rate_mode == "fixed" else "LEG60"
    )
    eff_hz = status.effective_motion_hz if status.effective_motion_hz > 1.0 else status.motion_biquad_fs_hz
    info_line = (
        f"Filtro={eff_hz:.1f}Hz/{filt_tag} (biquad={status.motion_biquad_fs_hz:.1f}Hz)  |  "
        f"Incidencias={incident_count}  |  Grabacion={'ACTIVA (M/ESP para marcar)' if recording else 'OFF (V para grabar)'}"
    )
    cv2.putText(canvas, info_line, (22, 515), cv2.FONT_HERSHEY_SIMPLEX, 0.41, (195, 220, 235), 1, cv2.LINE_AA)

    # 2 filas x 5 tarjetas de parámetros
    min_d_val = status.near_min_dist_m if status.near_proximity_enabled else status.start_dist_m
    val_map = {
        "spacing": f"{status.step_spacing_m * 100.0:.0f} cm",
        "width": f"{status.line_length_m * 100.0:.0f} cm",
        "thickness": f"{status.thickness_cm:.1f} cm",
        "max_lines": f"{status.max_lines}",
        "min_dist": f"{min_d_val * 100.0:.0f} cm",
        "gaze_enter": f"{status.down_gaze_enter_deg:.0f} deg",
        "gaze_exit": f"{status.down_gaze_exit_deg:.0f} deg",
        "eye_height": f"{status.eye_height_m:.2f} m",
        "pitch_offset": f"{core.calib.display_optics.pitch_offset_deg:+.1f} d",
        "hfov": f"{core.calib.display_optics.hfov_deg:.1f} d",
    }

    card_w, card_h, gap = 244, 62, 8
    x_start, y_row0, y_row_step = 14, 536, 68
    for idx, (param, label, _) in enumerate(V033_PARAM_SPECS):
        row = idx // 5
        col = idx % 5
        x0 = x_start + col * (card_w + gap)
        y0 = y_row0 + row * y_row_step
        is_sel = param == selected_param
        bg = (30, 38, 48) if is_sel else (24, 27, 33)
        bd = (70, 215, 255) if is_sel else (58, 64, 74)
        cv2.rectangle(canvas, (x0, y0), (x0 + card_w, y0 + card_h), bg, -1)
        cv2.rectangle(canvas, (x0, y0), (x0 + card_w, y0 + card_h), bd, 2 if is_sel else 1)
        cv2.putText(canvas, label, (x0 + 10, y0 + 23), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (185, 205, 220), 1, cv2.LINE_AA)
        cv2.putText(canvas, val_map.get(param, ""), (x0 + 132, y0 + 24), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (240, 250, 240), 1, cv2.LINE_AA)

        cv2.rectangle(canvas, (x0 + 8, y0 + 38), (x0 + 114, y0 + 58), (44, 50, 58), -1)
        cv2.rectangle(canvas, (x0 + 8, y0 + 38), (x0 + 114, y0 + 58), (82, 92, 106), 1)
        cv2.putText(canvas, "-", (x0 + 55, y0 + 53), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (230, 235, 240), 2, cv2.LINE_AA)

        cv2.rectangle(canvas, (x0 + 130, y0 + 38), (x0 + 236, y0 + 58), (44, 50, 58), -1)
        cv2.rectangle(canvas, (x0 + 130, y0 + 38), (x0 + 236, y0 + 58), (82, 92, 106), 1)
        cv2.putText(canvas, "+", (x0 + 177, y0 + 53), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (230, 235, 240), 2, cv2.LINE_AA)

    btn_w, btn_h, btn_gap = 150, 36, 8
    y_btn = 680
    dyn_labels = {
        "cycle_heading_mode": "[L] Hibrido" if status.heading_mode == "hybrid_preview" else (
            "[L] Estable" if status.heading_mode == "move_aligned" else "[L] Bloq."
        ),
        "toggle_near_proximity": f"[P] Prox: {'ON' if status.near_proximity_enabled else 'OFF'}",
        "toggle_down_gaze": f"[D] Mirada: {'ON' if status.gaze_gate_enabled else 'OFF'}",
        "toggle_motion_filter_mode": f"[F] Filt: {filt_tag}",
        "toggle_record": "[V] REC ON" if recording else "[V] Grabar",
        "mark_incident": f"[M] Incid ({incident_count})",
    }
    for idx, (label, payload) in enumerate(V033_ACTION_SPECS):
        bx0 = 14 + idx * (btn_w + btn_gap)
        cmd = payload.get("cmd", "")
        txt = dyn_labels.get(cmd, label)
        if cmd == "save_calibration":
            bcol, bdr = (28, 64, 38), (75, 210, 110)
        elif cmd == "quit":
            bcol, bdr = (68, 30, 32), (215, 85, 85)
        elif cmd == "toggle_record" and recording:
            bcol, bdr = (80, 28, 34), (245, 80, 90)
        elif cmd == "mark_incident":
            bcol, bdr = (36, 54, 78), (95, 190, 255)
        elif (cmd == "toggle_near_proximity" and status.near_proximity_enabled) or (
            cmd == "toggle_down_gaze" and status.gaze_gate_enabled
        ) or (cmd == "toggle_motion_filter_mode" and status.motion_filter_rate_mode == "adaptive"):
            bcol, bdr = (28, 56, 72), (75, 195, 235)
        else:
            bcol, bdr = (30, 34, 42), (76, 86, 98)
        cv2.rectangle(canvas, (bx0, y_btn), (bx0 + btn_w, y_btn + btn_h), bcol, -1)
        cv2.rectangle(canvas, (bx0, y_btn), (bx0 + btn_w, y_btn + btn_h), bdr, 1)
        cv2.putText(canvas, txt, (bx0 + 10, y_btn + 23), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (235, 240, 245), 1, cv2.LINE_AA)

    cv2.putText(
        canvas,
        "Atajos: [1-9,0] Param  [,/. o <-/->] Ajuste  [B] Est/Hib  [L] Modo  [P] Prox  [D] Mirada  [F] Filtro  [V] Rec  [M/ESP] Incid  [W] Guardar  [K] Copia  [C/T/R] Calib  [Q] Salir",
        (14, panel_h - 14),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.37,
        (205, 212, 222),
        1,
        cv2.LINE_AA,
    )
    return canvas


V034_AUDIO_Y_OFFSET = 60

V034_AUDIO_CONTROLS: List[Tuple[Tuple[int, int, int, int], Dict[str, Any], str]] = [
    ((14, 534, 124, 578), {"cmd": "toggle_visual"}, "[I] Visual"),
    ((130, 534, 240, 578), {"cmd": "toggle_audio"}, "[A] Audio"),
    ((246, 534, 364, 578), {"cmd": "cycle_cue_mode"}, "[U] Modo"),
    ((370, 534, 438, 578), {"cmd": "recalibrate_baseline"}, "[Y] Base"),
    ((444, 534, 492, 578), {"cmd": "set_bpm_preset", "index": 0}, "80"),
    ((498, 534, 546, 578), {"cmd": "set_bpm_preset", "index": 1}, "100"),
    ((552, 534, 600, 578), {"cmd": "set_bpm_preset", "index": 2}, "120"),
    ((606, 534, 706, 578), {"cmd": "cycle_bpm_preset"}, "[N] BPM"),
    ((712, 534, 754, 578), {"cmd": "adjust_volume", "delta": -0.10}, "[Z] -"),
    ((822, 534, 864, 578), {"cmd": "adjust_volume", "delta": 0.10}, "[X] +"),
]


def get_v034_button_rects() -> List[Tuple[Tuple[int, int, int, int], Dict[str, Any], str]]:
    """Devuelve zonas clicables para el panel interactivo ANDA V0.3.4 (1280x820)."""
    rects: List[Tuple[Tuple[int, int, int, int], Dict[str, Any], str]] = [
        (box, dict(payload), label) for box, payload, label in V034_AUDIO_CONTROLS
    ]
    for (x0, y0, x1, y1), payload, label in get_v033_button_rects():
        rects.append(((x0, y0 + V034_AUDIO_Y_OFFSET, x1, y1 + V034_AUDIO_Y_OFFSET), dict(payload), label))
    return rects


def compose_v034_dashboard(
    core: SpatialFloorCore,
    status: SpatialStatus,
    audio_status: Optional[AudioCueStatus] = None,
    recording: bool = False,
    selected_param: str = "spacing",
    save_toast: str = "",
    highlight_projection_area: bool = True,
    incident_count: int = 0,
    now_mono_ns: Optional[int] = None,
) -> np.ndarray:
    """Compone panel interactivo 1280x820 para ANDA V0.3.4 Preview (visual + auditivo independiente)."""
    ast = audio_status or AudioCueStatus(
        visual_enabled=True,
        audio_enabled=False,
        modality=MODALITY_VISUAL_ONLY,
        bpm=100.0,
        bpm_level="medium",
        bpm_presets=(80.0, 100.0, 120.0),
        volume=0.70,
        device_name="Sin inicializar",
        device_uid="",
        device_transport="",
        device_matched_viture=False,
        device_mode="",
        sample_rate=48000.0,
        output_latency_ms=0.0,
        beat_count=0,
        last_beat_mono_ns=0,
        last_beat_error_ms=0.0,
        backend_ready=False,
        estimated_cadence_spm=status.estimated_cadence_spm,
    )

    st_vis = (
        status
        if ast.visual_enabled
        else dataclasses.replace(status, lines_snapshot=[])
    )
    base = compose_v033_dashboard(
        core,
        st_vis,
        recording=recording,
        selected_param=selected_param,
        save_toast="",
        highlight_projection_area=highlight_projection_area and ast.visual_enabled,
        incident_count=incident_count,
    )

    panel_w, panel_h = 1280, 820
    canvas = np.empty((panel_h, panel_w, 3), dtype=np.uint8)
    cv2.rectangle(canvas, (0, 0), (panel_w, panel_h), (16, 18, 22), -1)

    # Sección superior (cámara RGB, BEV, telemetría, franja de filtro) hasta y=526
    canvas[:526, :] = base[:526, :]
    # Tarjetas y botones V0.3.3 desplazados +60 px (y=536..740 -> 596..800)
    canvas[596:790, :] = base[536:730, :]

    # Cabecera V0.3.4 con modalidad activa
    cv2.rectangle(canvas, (0, 0), (panel_w, 34), (24, 34, 46), -1)
    cv2.putText(
        canvas,
        "ANDA V0.3.4 PREVIEW | VISUAL + METRONOMO AUDITIVO | RECORDER A/V",
        (14, 22),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.45,
        (115, 225, 255),
        1,
        cv2.LINE_AA,
    )

    mod_palette = {
        MODALITY_COMBINED: ((24, 72, 40), (70, 225, 110)),
        MODALITY_VISUAL_ONLY: ((26, 56, 74), (75, 200, 235)),
        MODALITY_AUDIO_ONLY: ((32, 54, 86), (60, 190, 255)),
        MODALITY_NONE: ((42, 44, 52), (165, 170, 180)),
    }
    mod_bg, mod_fg = mod_palette.get(ast.modality, ((32, 36, 44), (220, 225, 230)))
    cv2.rectangle(canvas, (838, 5), (1058, 29), mod_bg, -1)
    cv2.rectangle(canvas, (838, 5), (1058, 29), mod_fg, 1)
    cv2.putText(
        canvas,
        f"MOD: {modality_label_es(ast.modality)}",
        (846, 22),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.42,
        mod_fg,
        1,
        cv2.LINE_AA,
    )

    mode_map = {
        "move_aligned": ("MODO: ESTABLE", (45, 210, 95)),
        "hybrid_preview": ("MODO: HIBRIDO", (40, 195, 255)),
        "locked": ("MODO: BLOQUEADO", (70, 145, 255)),
    }
    mode_txt, mode_col = mode_map.get(status.heading_mode, (status.heading_mode, (200, 200, 200)))
    cv2.rectangle(canvas, (panel_w - 214, 5), (panel_w - 12, 29), (16, 20, 26), -1)
    cv2.rectangle(canvas, (panel_w - 214, 5), (panel_w - 12, 29), mode_col, 1)
    cv2.putText(canvas, mode_txt, (panel_w - 204, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.44, mode_col, 1, cv2.LINE_AA)
    est_new = status.heading_estimator == "gait_cycle"
    est_txt = "RUMBO: NUEVO [E]" if est_new else "RUMBO: ORIGINAL [E]"
    est_col = (255, 190, 70) if est_new else (190, 190, 200)
    cv2.rectangle(canvas, (panel_w - 214 - 212, 5), (panel_w - 226, 29), (16, 20, 26), -1)
    cv2.rectangle(canvas, (panel_w - 214 - 212, 5), (panel_w - 226, 29), est_col, 1)
    cv2.putText(canvas, est_txt, (panel_w - 214 - 204, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.44, est_col, 1, cv2.LINE_AA)

    if save_toast:
        is_inc = "INCIDENCIA" in save_toast.upper()
        t_bg = (30, 56, 86) if is_inc else (26, 75, 42)
        t_fg = (120, 220, 255) if is_inc else (170, 255, 190)
        cv2.rectangle(canvas, (560, 5), (830, 29), t_bg, -1)
        cv2.putText(canvas, save_toast[:28], (568, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.41, t_fg, 1, cv2.LINE_AA)

    # Si visual está desactivado, reflejarlo claramente sobre la vista RGB (x=12..780, y=42..474)
    if not ast.visual_enabled:
        cv2.rectangle(canvas, (22, 52), (422, 82), (24, 26, 34), -1)
        cv2.rectangle(canvas, (22, 52), (422, 82), (60, 190, 255), 2)
        cv2.putText(
            canvas,
            f"VISUAL OFF - {modality_label_es(ast.modality)}",
            (30, 72),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.48,
            (95, 210, 255),
            1,
            cv2.LINE_AA,
        )

    # Indicador LED de pulso auditivo en vivo (útil para inspección visual de sincronía A/V)
    t_now_ns = int(time.monotonic_ns() if now_mono_ns is None else now_mono_ns)
    beat_flash = (
        ast.audio_enabled
        and ast.last_beat_mono_ns > 0
        and 0 <= (t_now_ns - ast.last_beat_mono_ns) <= 120_000_000
    )
    led_x, led_y = 758, 86
    if ast.audio_enabled:
        led_fill = (60, 235, 120) if beat_flash else (32, 62, 42)
        led_edge = (180, 255, 200) if beat_flash else (65, 130, 85)
        cv2.rectangle(canvas, (626, 72), (772, 100), (16, 20, 26), -1)
        cv2.rectangle(canvas, (626, 72), (772, 100), led_edge, 1)
        cv2.circle(canvas, (led_x, led_y), 8, led_fill, -1)
        cv2.putText(
            canvas,
            f"{ast.bpm:.0f} BPM",
            (634, 91),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.46,
            (190, 255, 205) if beat_flash else (150, 205, 165),
            1,
            cv2.LINE_AA,
        )
    else:
        cv2.rectangle(canvas, (626, 72), (772, 100), (16, 20, 26), -1)
        cv2.rectangle(canvas, (626, 72), (772, 100), (70, 76, 86), 1)
        cv2.putText(canvas, "AUDIO OFF", (646, 91), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (150, 160, 172), 1, cv2.LINE_AA)

    # Franja dedicada de asistencia auditiva y modalidades (y=528..586)
    cv2.rectangle(canvas, (14, 528), (panel_w - 14, 584), (21, 25, 32), -1)
    cv2.rectangle(canvas, (14, 528), (panel_w - 14, 584), (50, 58, 70), 1)

    # [I] Visual ON/OFF
    v_bg = (24, 66, 44) if ast.visual_enabled else (46, 34, 34)
    v_bd = (75, 220, 120) if ast.visual_enabled else (175, 95, 95)
    cv2.rectangle(canvas, (14, 534), (124, 578), v_bg, -1)
    cv2.rectangle(canvas, (14, 534), (124, 578), v_bd, 1)
    cv2.putText(
        canvas,
        f"[I] Vis:{'ON' if ast.visual_enabled else 'OFF'}",
        (21, 561),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.41,
        (235, 248, 240),
        1,
        cv2.LINE_AA,
    )

    # [A] Audio ON/OFF
    a_bg = (26, 62, 78) if ast.audio_enabled else (42, 44, 52)
    a_bd = (75, 205, 240) if ast.audio_enabled else (105, 112, 125)
    cv2.rectangle(canvas, (130, 534), (240, 578), a_bg, -1)
    cv2.rectangle(canvas, (130, 534), (240, 578), a_bd, 1)
    cv2.putText(
        canvas,
        f"[A] Aud:{'ON' if ast.audio_enabled else 'OFF'}",
        (137, 561),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.41,
        (235, 245, 250),
        1,
        cv2.LINE_AA,
    )

    # [U] Modo adaptativo / auto_fixed / fixed
    cue_mode = str(ast.cue_mode or "fixed")
    ad_state = str(ast.adaptive_state or "MANUAL")
    if cue_mode == "adaptive":
        m_bg, m_bd, m_tag = (28, 66, 52), (80, 225, 165), "ADAPT"
    elif cue_mode == "auto_fixed":
        m_bg, m_bd, m_tag = (34, 58, 84), (95, 195, 245), "AUTO-F"
    else:
        m_bg, m_bd, m_tag = (42, 46, 56), (130, 142, 160), "MANUAL"
    cv2.rectangle(canvas, (246, 534), (364, 578), m_bg, -1)
    cv2.rectangle(canvas, (246, 534), (364, 578), m_bd, 1)
    cv2.putText(canvas, f"[U] {m_tag}", (254, 553), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (238, 248, 245), 1, cv2.LINE_AA)
    cv2.putText(canvas, f"st={ad_state[:6]}", (256, 571), cv2.FONT_HERSHEY_SIMPLEX, 0.34, m_bd, 1, cv2.LINE_AA)

    # [Y] Recalibrar cadencia basal
    cv2.rectangle(canvas, (370, 534), (438, 578), (44, 48, 58), -1)
    cv2.rectangle(canvas, (370, 534), (438, 578), (110, 150, 185), 1)
    cv2.putText(canvas, "[Y]", (390, 553), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (225, 238, 248), 1, cv2.LINE_AA)
    cv2.putText(canvas, "Base", (384, 571), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (175, 205, 225), 1, cv2.LINE_AA)

    # 3 presets BPM (Lento / Intermedio / Rápido -> override manual)
    preset_boxes = [(444, 534, 492, 578), (498, 534, 546, 578), (552, 534, 600, 578)]
    preset_tags = ("L", "M", "R")
    for idx, (bx0, by0, bx1, by1) in enumerate(preset_boxes):
        p_val = float(ast.bpm_presets[idx]) if idx < len(ast.bpm_presets) else (80.0, 100.0, 120.0)[idx]
        is_act = abs(ast.bpm - p_val) <= 0.5 and cue_mode == "fixed"
        p_bg = (30, 74, 48) if is_act else (30, 35, 43)
        p_bd = (85, 230, 130) if is_act else (72, 82, 96)
        cv2.rectangle(canvas, (bx0, by0), (bx1, by1), p_bg, -1)
        cv2.rectangle(canvas, (bx0, by0), (bx1, by1), p_bd, 2 if is_act else 1)
        cv2.putText(canvas, f"{p_val:.0f}", (bx0 + 8, by0 + 22), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (240, 250, 242), 1, cv2.LINE_AA)
        cv2.putText(canvas, preset_tags[idx], (bx0 + 18, by0 + 38), cv2.FONT_HERSHEY_SIMPLEX, 0.33, (175, 200, 185), 1, cv2.LINE_AA)

    # [N] Ciclar BPM
    cv2.rectangle(canvas, (606, 534), (706, 578), (30, 36, 46), -1)
    cv2.rectangle(canvas, (606, 534), (706, 578), (82, 135, 170), 1)
    cv2.putText(canvas, f"[N] {ast.bpm:.1f}", (614, 554), cv2.FONT_HERSHEY_SIMPLEX, 0.41, (225, 240, 250), 1, cv2.LINE_AA)
    cv2.putText(canvas, f"BPM {ast.bpm_level[:4]}", (618, 571), cv2.FONT_HERSHEY_SIMPLEX, 0.34, (165, 195, 215), 1, cv2.LINE_AA)

    # Volumen [Z] - / Vol / [X] +
    cv2.rectangle(canvas, (712, 534), (754, 578), (38, 44, 52), -1)
    cv2.rectangle(canvas, (712, 534), (754, 578), (84, 96, 112), 1)
    cv2.putText(canvas, "[Z]-", (716, 561), cv2.FONT_HERSHEY_SIMPLEX, 0.39, (230, 238, 245), 1, cv2.LINE_AA)

    vol_pct = int(round(ast.volume * 100.0))
    cv2.putText(canvas, f"V{vol_pct:3d}%", (760, 561), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (235, 245, 240), 1, cv2.LINE_AA)

    cv2.rectangle(canvas, (822, 534), (864, 578), (38, 44, 52), -1)
    cv2.rectangle(canvas, (822, 534), (864, 578), (84, 96, 112), 1)
    cv2.putText(canvas, "[X]+", (826, 561), cv2.FONT_HERSHEY_SIMPLEX, 0.39, (230, 238, 245), 1, cv2.LINE_AA)

    # Telemetria de marcha, base/tope <=10% y salida de audio
    dev_short = (ast.device_name or "N/A")[:20]
    if not ast.backend_ready:
        dev_txt = f"Aud:OFF ({ast.backend_error[:12]})"
        dev_col = (90, 125, 235)
    elif ast.device_matched_viture:
        dev_txt = f"VITURE ({dev_short})"
        dev_col = (95, 230, 130)
    else:
        dev_txt = f"{dev_short} ({ast.device_mode})"
        dev_col = (95, 205, 245)

    cad_val = ast.estimated_cadence_spm if audio_status is not None else status.estimated_cadence_spm
    cad_str = f"{cad_val:.1f}({ast.cadence_confidence:.2f})" if cad_val is not None else "--"
    sl_str = f"{ast.step_length_m:.2f}m" if ast.step_length_m is not None else "--"
    err_str = f"{ast.last_beat_error_ms:+.2f}ms" if ast.beat_count > 0 else "--"

    if ast.baseline_cadence_spm is not None and ast.cap_bpm is not None:
        base_str = f"Base={ast.baseline_cadence_spm:.1f} Cap={ast.cap_bpm:.1f}(+{ast.nudge_pct:.0f}%<={ast.max_gain_pct:.0f}%)"
    elif cue_mode in ("adaptive", "auto_fixed"):
        pct_cal = int(round(max(0.0, min(1.0, ast.calibration_progress)) * 100.0))
        base_str = f"Base=Calib {pct_cal:3d}% (+{ast.nudge_pct:.0f}%<={ast.max_gain_pct:.0f}%)"
    else:
        base_str = f"Modo manual | Pulsos={ast.beat_count}"

    cv2.putText(
        canvas,
        f"Cad={cad_str} Pasos={ast.step_count} Lp={sl_str}",
        (876, 545),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.37,
        (225, 238, 246),
        1,
        cv2.LINE_AA,
    )
    cv2.putText(
        canvas,
        base_str[:46],
        (876, 562),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.36,
        (145, 225, 185) if ast.baseline_cadence_spm is not None else (185, 205, 220),
        1,
        cv2.LINE_AA,
    )
    cv2.putText(
        canvas,
        f"{dev_txt[:22]} | P={ast.beat_count} err={err_str}",
        (876, 578),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.35,
        dev_col,
        1,
        cv2.LINE_AA,
    )

    cv2.putText(
        canvas,
        "Atajos: [I] Vis  [A] Aud  [U] Modo  [Y] Base  [N] BPM  [Z/X] Vol  [1-9,0] Param  [,/.] Ajuste  [B/L] Rumbo  [P] Prox  [D] Mirada  [F] Filtro  [V] Rec  [M/ESP] Incid  [W/K] Guardar  [Q] Salir",
        (14, panel_h - 14),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.33,
        (205, 212, 222),
        1,
        cv2.LINE_AA,
    )
    return canvas

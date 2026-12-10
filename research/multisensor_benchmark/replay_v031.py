"""Offline V0.3.1 spatial core replay and diagnostic MP4 renderer for multisensor SQLite sessions."""

from __future__ import annotations

from collections import Counter, defaultdict, deque
import csv
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import subprocess
import sys
import time
from typing import Any, Deque, Dict, List, Optional, Tuple

import cv2
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT / "src" / "anda_ar_v03") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src" / "anda_ar_v03"))

from anda_ar_v03.calibration import AndaCalibrationConfig, load_calibration_config  # noqa: E402
from anda_ar_v03.pose_buffer import (  # noqa: E402
    project_display_fov_to_rgb,
    project_world_points_to_rgb,
)
from anda_ar_v03.spatial_core import SpatialFloorCore, SpatialStatus  # noqa: E402

from research.multisensor_benchmark.loader import (  # noqa: E402
    DEFAULT_DATASET_ROOT,
    DEFAULT_RESULTS_ROOT,
    SESSIONS,
    MultisensorSession,
)

FFMPEG_BIN = Path("/Volumes/HumanDev/anda_env/ros2_ws/.pixi/envs/default/bin/ffmpeg")
DEFAULT_CALIB_YAML = REPO_ROOT / "config" / "v030" / "viture_calibration.yaml"

FRAME_W = 1440
FRAME_H = 800


@dataclass
class ReplayMetrics:
    session_name: str
    duration_s: float
    calib_at_s: Optional[float]
    pose_total: int
    pose_stable: int
    pose_stable_pct: float
    rgb_total: int
    rgb_gaps_gt_80ms: int
    rgb_gaps_gt_250ms: int
    rgb_max_gap_ms: float
    stereo_total: int
    stereo_incomplete: int
    sync_median_ms: float
    sync_p95_ms: float
    sync_max_ms: float
    total_distance_m: float
    unique_line_ids: int
    max_software_world_drift_mm: float
    max_software_angle_drift_deg: float
    pitch_min_deg: float
    pitch_max_deg: float
    height_min_m: Optional[float]
    height_max_m: Optional[float]
    looking_down_frames: int
    looking_down_glasses_visible_pct: float
    looking_down_rgb_visible_pct: float
    state_counts_rgb: Dict[str, int]
    disappearance_reasons_rgb: Dict[str, int]
    tracking_loss_intervals: List[Dict[str, Any]]
    event_counts: Dict[str, int]


def _classify_reason(st: SpatialStatus) -> str:
    if st.state_code == "TRACKING_LOST":
        return "TRACKING_LOST"
    if st.state_code == "WAIT_FLOOR_CALIB":
        return "WAIT_FLOOR_CALIB"
    if st.glasses_visible_lines > 0:
        return "VISIBLE"
    if st.ypr_deg[1] < 15.0:
        return "LOOKING_UP"
    if abs(st.head_vs_track_deg) > 22.0:
        return "LOOKING_AWAY"
    return "OUT_OF_FOV_OTHER"


def _draw_compass_and_pitch(
    canvas: np.ndarray,
    x0: int,
    y0: int,
    w: int,
    h: int,
    status: SpatialStatus,
) -> None:
    cv2.rectangle(canvas, (x0, y0), (x0 + w, y0 + h), (22, 26, 33), -1)
    cv2.rectangle(canvas, (x0, y0), (x0 + w, y0 + h), (52, 60, 72), 1)
    cv2.putText(canvas, "Orientacion Cabeza vs Mov / Pista", (x0 + 8, y0 + 17), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (205, 215, 225), 1, cv2.LINE_AA)

    # Compass dial on left
    cx, cy = x0 + 74, y0 + 76
    rad = 42
    cv2.circle(canvas, (cx, cy), rad, (55, 65, 78), 1, cv2.LINE_AA)
    cv2.line(canvas, (cx - rad, cy), (cx + rad, cy), (40, 48, 58), 1)
    cv2.line(canvas, (cx, cy - rad), (cx, cy + rad), (40, 48, 58), 1)

    def _draw_vec(deg: float, length: float, col: Tuple[int, int, int], thick: int) -> None:
        # 0 deg = North/up (-y), +90 deg (left in ROS) = left (-x)
        r = math.radians(deg)
        px = int(round(cx - length * math.sin(r)))
        py = int(round(cy - length * math.cos(r)))
        cv2.arrowedLine(canvas, (cx, cy), (px, py), col, thick, cv2.LINE_AA, tipLength=0.28)

    _draw_vec(status.track_heading_deg, rad - 5, (230, 230, 230), 1)
    _draw_vec(status.head_yaw_deg, rad - 9, (255, 215, 40), 2)
    if status.move_heading_deg is not None:
        _draw_vec(status.move_heading_deg, rad - 7, (40, 225, 255), 2)

    # Pitch bar & numeric readout on right
    bx0 = x0 + 136
    cv2.putText(canvas, f"Pitch: {status.ypr_deg[1]:+5.1f} deg (+abajo)", (bx0, y0 + 44), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (225, 235, 245), 1, cv2.LINE_AA)
    bar_x0, bar_x1, bar_y = bx0, x0 + w - 16, y0 + 58
    cv2.rectangle(canvas, (bar_x0, bar_y), (bar_x1, bar_y + 12), (38, 44, 54), -1)
    # 15 deg threshold marker (looking down threshold)
    p_clamped = max(-20.0, min(95.0, float(status.ypr_deg[1])))
    frac = (p_clamped + 20.0) / 115.0
    t_frac = (15.0 + 20.0) / 115.0
    tx = int(round(bar_x0 + t_frac * (bar_x1 - bar_x0)))
    px = int(round(bar_x0 + frac * (bar_x1 - bar_x0)))
    bar_col = (50, 210, 95) if status.ypr_deg[1] >= 15.0 else (0, 185, 255)
    cv2.rectangle(canvas, (bar_x0, bar_y), (px, bar_y + 12), bar_col, -1)
    cv2.line(canvas, (tx, bar_y - 3), (tx, bar_y + 15), (240, 240, 240), 1)

    hm = f"{status.head_vs_move_deg:+.1f} deg" if status.head_vs_move_deg is not None else "QUIETO"
    cv2.putText(canvas, f"Roll:  {status.ypr_deg[2]:+5.1f} deg", (bx0, y0 + 92), cv2.FONT_HERSHEY_SIMPLEX, 0.39, (200, 210, 220), 1, cv2.LINE_AA)
    cv2.putText(canvas, f"Cab-Mov: {hm}", (bx0, y0 + 112), cv2.FONT_HERSHEY_SIMPLEX, 0.39, (120, 230, 255), 1, cv2.LINE_AA)


def _draw_signal_strip(
    canvas: np.ndarray,
    x0: int,
    y0: int,
    w: int,
    h: int,
    t_now: float,
    history: Deque[Tuple[float, float, float, float, str, bool]],
) -> None:
    """Draws 8-second rolling strip: Pitch, Speed, IMU |a|-g, and State Ribbon."""
    cv2.rectangle(canvas, (x0, y0), (x0 + w, y0 + h), (22, 26, 33), -1)
    cv2.rectangle(canvas, (x0, y0), (x0 + w, y0 + h), (52, 60, 72), 1)
    cv2.putText(canvas, "Ventana 8s: Pitch | Vel 6DoF | IMU |a|-g | Estado", (x0 + 8, y0 + 18), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (205, 215, 225), 1, cv2.LINE_AA)

    win_s = 8.0
    t_min = t_now - win_s
    gx0, gx1 = x0 + 10, x0 + w - 10
    gw = gx1 - gx0

    bands = [
        ("Pitch (deg)", y0 + 28, 72, -10.0, 95.0, (255, 215, 40)),
        ("Vel 6DoF (m/s)", y0 + 108, 72, 0.0, 1.8, (40, 225, 255)),
        ("IMU |a|-g (m/s2)", y0 + 188, 72, -6.0, 10.0, (190, 130, 255)),
    ]

    pts_list = [h_item for h_item in history if h_item[0] >= t_min]

    for idx_b, (lbl, by0, bh, vmin, vmax, col) in enumerate(bands):
        cv2.rectangle(canvas, (gx0, by0), (gx1, by0 + bh), (16, 19, 24), -1)
        cv2.rectangle(canvas, (gx0, by0), (gx1, by0 + bh), (42, 48, 58), 1)
        cv2.putText(canvas, lbl, (gx0 + 5, by0 + 13), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (180, 190, 200), 1, cv2.LINE_AA)
        if idx_b == 0:
            # 15 deg reference
            ry = int(round(by0 + bh - ((15.0 - vmin) / (vmax - vmin)) * bh))
            cv2.line(canvas, (gx0, ry), (gx1, ry), (75, 85, 95), 1)
        elif idx_b == 2:
            ry = int(round(by0 + bh - ((0.0 - vmin) / (vmax - vmin)) * bh))
            cv2.line(canvas, (gx0, ry), (gx1, ry), (75, 85, 95), 1)

        if len(pts_list) >= 2:
            poly = []
            for ts, pitch, spd, acc_dyn, _, _ in pts_list:
                val = pitch if idx_b == 0 else (spd if idx_b == 1 else acc_dyn)
                sx = int(round(gx0 + ((ts - t_min) / win_s) * gw))
                norm_v = max(0.0, min(1.0, (val - vmin) / (vmax - vmin)))
                sy = int(round(by0 + bh - 2 - norm_v * (bh - 4)))
                poly.append((sx, sy))
            cv2.polylines(canvas, [np.asarray(poly, dtype=np.int32)], False, col, 1, cv2.LINE_AA)

    # State ribbon at bottom
    ry0, rh = y0 + 270, 24
    cv2.rectangle(canvas, (gx0, ry0), (gx1, ry0 + rh), (16, 19, 24), -1)
    state_cols = {
        "ACTIVE_VISIBLE": (45, 200, 80),
        "ACTIVE_OUT_OF_FOV": (210, 180, 40),
        "WAIT_FLOOR_CALIB": (0, 165, 255),
        "TRACKING_LOST": (55, 55, 235),
    }
    for i in range(len(pts_list)):
        ts, _, _, _, scode, rgb_gap = pts_list[i]
        sx0 = int(round(gx0 + ((ts - t_min) / win_s) * gw))
        ts_next = pts_list[i + 1][0] if i + 1 < len(pts_list) else t_now
        sx1 = max(sx0 + 1, int(round(gx0 + ((ts_next - t_min) / win_s) * gw)))
        c = (0, 140, 255) if (rgb_gap and scode != "TRACKING_LOST") else state_cols.get(scode, (120, 120, 120))
        cv2.rectangle(canvas, (sx0, ry0 + 2), (min(gx1, sx1), ry0 + rh - 2), c, -1)
    cv2.rectangle(canvas, (gx0, ry0), (gx1, ry0 + rh), (55, 62, 72), 1)
    cv2.putText(canvas, "Verde=Vis  Cian=FueraFOV  Ambar=GapRGB  Rojo=Lost", (gx0 + 4, ry0 + 36), cv2.FONT_HERSHEY_SIMPLEX, 0.34, (175, 185, 195), 1, cv2.LINE_AA)


def _compose_frame(
    session_name: str,
    t_now: float,
    duration_s: float,
    speed_label: str,
    core: SpatialFloorCore,
    status: SpatialStatus,
    full_trail_xy: List[np.ndarray],
    rgb_bgr_full: Optional[np.ndarray],
    rgb_age_ms: Optional[float],
    pose_age_ms: Optional[float],
    sync_ms: Optional[float],
    stereo_l: Optional[np.ndarray],
    stereo_r: Optional[np.ndarray],
    stereo_mask: Optional[int],
    stereo_age_ms: Optional[float],
    imu_acc_mag: float,
    imu_gyr_mag: float,
    history: Deque[Tuple[float, float, float, float, str, bool]],
) -> np.ndarray:
    canvas = np.full((FRAME_H, FRAME_W, 3), (15, 18, 23), dtype=np.uint8)

    # Top header
    cv2.rectangle(canvas, (0, 0), (FRAME_W, 32), (25, 34, 46), -1)
    hdr = f"ANDA V0.3.1 (spatial_dev) | {session_name} | t = {t_now:06.3f}s / {duration_s:06.3f}s | {speed_label}"
    cv2.putText(canvas, hdr, (14, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.54, (130, 225, 255), 1, cv2.LINE_AA)

    # 1. RGB View (768x432 at x=12, y=40)
    cam_w, cam_h = 768, 432
    rgb_gap = (rgb_age_ms is None) or (rgb_age_ms > 80.0)
    if rgb_bgr_full is not None:
        rgb_view = cv2.resize(rgb_bgr_full, (cam_w, cam_h), interpolation=cv2.INTER_LINEAR)
        if rgb_gap:
            rgb_view = (rgb_view.astype(np.float32) * 0.62).astype(np.uint8)
    else:
        rgb_view = np.full((cam_h, cam_w, 3), 24, dtype=np.uint8)
        cv2.putText(rgb_view, "SIN DATOS RGB INICIALES", (210, cam_h // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.72, (0, 180, 255), 2, cv2.LINE_AA)

    synced = (
        core.pose_buffer.lookup(core.latest_rgb_mono_ns, expected_gen=status.recenter_gen)
        if core.latest_rgb_mono_ns > 0
        else None
    )
    latest_pose = core.pose_buffer.latest
    pose_pos = synced[0] if synced is not None else (latest_pose.pos_ros if latest_pose is not None else None)
    pose_quat = synced[1] if synced is not None else (latest_pose.quat_ros_xyzw if latest_pose is not None else None)
    pose_ok = (status.state_code != "TRACKING_LOST") and (
        (synced is not None) or (latest_pose is not None and latest_pose.status == 0)
    )

    if pose_ok and pose_pos is not None and pose_quat is not None and status.z_floor_m is not None:
        K_view, D_view = core.calib.rgb_camera.intrinsics_for_size(cam_w, cam_h)
        t_gr = core.calib.rgb_extrinsic.translation_m
        r_gr = core.calib.rgb_extrinsic.rotation_matrix()
        z_fl = float(status.z_floor_m)

        fov_uv = project_display_fov_to_rgb(pose_pos, pose_quat, z_fl, core.calib.display_optics, t_gr, r_gr, K_view, D_view)
        if fov_uv is not None:
            fov_poly = np.round(fov_uv).astype(np.int32).reshape(-1, 1, 2)
            cv2.polylines(rgb_view, [fov_poly], True, (80, 200, 240), 1, cv2.LINE_AA)

        for line in status.lines_snapshot:
            uv, front = project_world_points_to_rgb(line.corners_world(), pose_pos, pose_quat, t_gr, r_gr, K_view, D_view)
            if not np.all(front) or not np.all(np.isfinite(uv)):
                continue
            poly = np.round(uv).astype(np.int32).reshape(-1, 1, 2)
            if line.in_glasses_fov:
                cv2.fillPoly(rgb_view, [poly], (35, 225, 75))
                cv2.polylines(rgb_view, [poly], True, (185, 255, 200), 1, cv2.LINE_AA)
            else:
                cv2.polylines(rgb_view, [poly], True, (220, 200, 40), 2, cv2.LINE_AA)
            ctr = np.mean(uv, axis=0)
            if 0 <= ctr[0] < cam_w and 0 <= ctr[1] < cam_h:
                cv2.putText(
                    rgb_view,
                    f"#{line.line_id} {line.dist_along_track_m:.2f}m",
                    (int(ctr[0]) - 28, int(ctr[1]) - 6),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.40,
                    (245, 255, 245) if line.in_glasses_fov else (235, 245, 180),
                    1,
                    cv2.LINE_AA,
                )

    state_colors = {
        "ACTIVE_VISIBLE": (45, 220, 85),
        "ACTIVE_OUT_OF_FOV": (0, 200, 255),
        "WAIT_FLOOR_CALIB": (0, 165, 255),
        "TRACKING_LOST": (60, 60, 245),
    }
    badge_col = state_colors.get(status.state_code, (180, 180, 180))
    cv2.rectangle(rgb_view, (8, 8), (350, 38), (14, 15, 18), -1)
    cv2.rectangle(rgb_view, (8, 8), (350, 38), badge_col, 2)
    cv2.putText(rgb_view, f"{status.state_code} ({status.glasses_visible_lines}/{status.world_lines})", (16, 29), cv2.FONT_HERSHEY_SIMPLEX, 0.52, badge_col, 2, cv2.LINE_AA)

    if rgb_gap:
        gap_txt = "SIN FRAME RGB" if rgb_age_ms is None else f"GAP RGB +{rgb_age_ms:.0f} ms"
        cv2.rectangle(rgb_view, (cam_w - 250, 8), (cam_w - 8, 38), (20, 24, 30), -1)
        cv2.rectangle(rgb_view, (cam_w - 250, 8), (cam_w - 8, 38), (0, 165, 255), 2)
        cv2.putText(rgb_view, gap_txt, (cam_w - 238, 29), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (0, 190, 255), 2, cv2.LINE_AA)

    if status.state_code == "TRACKING_LOST":
        cv2.rectangle(rgb_view, (170, cam_h // 2 - 24), (cam_w - 170, cam_h // 2 + 24), (20, 15, 18), -1)
        cv2.rectangle(rgb_view, (170, cam_h // 2 - 24), (cam_w - 170, cam_h // 2 + 24), (60, 60, 245), 2)
        cv2.putText(rgb_view, f"REFERENCIAS OCULTAS: {status.visibility_reason}", (185, cam_h // 2 + 6), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (90, 90, 255), 2, cv2.LINE_AA)

    canvas[40 : 40 + cam_h, 12 : 12 + cam_w] = rgb_view

    # 2. Bottom-left: Stereo L0/R0 + Pitch/Compass + 8s Signal Strip
    sy0 = 480
    cv2.rectangle(canvas, (12, sy0), (392, sy0 + 168), (22, 26, 33), -1)
    cv2.rectangle(canvas, (12, sy0), (392, sy0 + 168), (52, 60, 72), 1)
    st_gap = (stereo_age_ms is None) or (stereo_age_ms > 80.0) or (stereo_mask != 3)
    st_hdr = (
        f"Estereo L0|R0 mask={stereo_mask} age={stereo_age_ms:.0f}ms"
        if stereo_age_ms is not None
        else "Estereo L0|R0: esperando..."
    )
    cv2.putText(canvas, st_hdr, (20, sy0 + 17), cv2.FONT_HERSHEY_SIMPLEX, 0.39, (0, 180, 255) if st_gap else (205, 215, 225), 1, cv2.LINE_AA)
    tw, th = 180, 135
    if stereo_l is not None:
        tl = cv2.cvtColor(cv2.resize(stereo_l, (tw, th)), cv2.COLOR_GRAY2BGR)
        canvas[sy0 + 25 : sy0 + 25 + th, 18 : 18 + tw] = tl
    if stereo_r is not None:
        tr = cv2.cvtColor(cv2.resize(stereo_r, (tw, th)), cv2.COLOR_GRAY2BGR)
        canvas[sy0 + 25 : sy0 + 25 + th, 204 : 204 + tw] = tr
    elif stereo_l is not None:
        cv2.putText(canvas, "R0 AUSENTE", (236, sy0 + 95), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (60, 60, 245), 2)

    _draw_compass_and_pitch(canvas, 12, sy0 + 174, 380, 134, status)
    _draw_signal_strip(canvas, 400, sy0, 380, 308, t_now, history)

    # 3. Top-right: BEV Map (636x408 at x=792, y=40)
    bx, by = 792, 40
    bev_w, bev_h = 636, 408
    bev = np.full((bev_h, bev_w, 3), 22, dtype=np.uint8)
    px_per_m = 54.0
    cx_bev = bev_w // 2
    cy_bev = bev_h // 2 + 12
    ux, uy = float(status.pos_ros[0]), float(status.pos_ros[1])

    def w2b(wx: float, wy: float) -> Tuple[int, int]:
        return int(round(cx_bev - (wy - uy) * px_per_m)), int(round(cy_bev - (wx - ux) * px_per_m))

    span_x = (bev_h / px_per_m) * 0.55
    span_y = (bev_w / px_per_m) * 0.55
    gx = math.floor((ux - span_x) * 2.0) * 0.5
    while gx <= ux + span_x + 1e-6:
        p0, p1 = w2b(gx, uy - span_y), w2b(gx, uy + span_y)
        col = (44, 50, 58) if abs(round(gx) - gx) > 0.05 else (60, 68, 78)
        cv2.line(bev, p0, p1, col, 1)
        gx += 0.5
    gy = math.floor((uy - span_y) * 2.0) * 0.5
    while gy <= uy + span_y + 1e-6:
        p0, p1 = w2b(ux - span_x, gy), w2b(ux + span_x, gy)
        col = (44, 50, 58) if abs(round(gy) - gy) > 0.05 else (60, 68, 78)
        cv2.line(bev, p0, p1, col, 1)
        gy += 0.5

    if core.calib_origin_xy is not None:
        ox, oy = w2b(float(core.calib_origin_xy[0]), float(core.calib_origin_xy[1]))
        if 4 <= ox < bev_w - 16 and 28 <= oy < bev_h - 4:
            cv2.circle(bev, (ox, oy), 5, (200, 140, 60), 1, cv2.LINE_AA)
            cv2.putText(bev, "O", (ox + 6, oy - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (200, 140, 60), 1)

    if len(full_trail_xy) >= 2:
        pts_tr = [w2b(float(p[0]), float(p[1])) for p in full_trail_xy]
        cv2.polylines(bev, [np.asarray(pts_tr, dtype=np.int32)], False, (125, 175, 220), 2, cv2.LINE_AA)

    for ln in status.lines_snapshot:
        poly = np.asarray([w2b(float(p[0]), float(p[1])) for p in ln.corners_xy()], dtype=np.int32).reshape(-1, 1, 2)
        col = (40, 225, 80) if ln.in_glasses_fov else (40, 160, 190)
        cv2.fillPoly(bev, [poly], col)
        pc = w2b(float(ln.center_xy[0]), float(ln.center_xy[1]))
        if 4 <= pc[0] < bev_w - 30 and 30 <= pc[1] < bev_h - 6:
            cv2.putText(bev, f"#{ln.line_id}", (pc[0] - 10, pc[1] + (-5 if ln.line_id % 2 == 0 else 12)), cv2.FONT_HERSHEY_SIMPLEX, 0.34, (235, 245, 235), 1, cv2.LINE_AA)

    cv2.circle(bev, (cx_bev, cy_bev), 5, (255, 255, 255), -1)
    tr_r = math.radians(status.track_heading_deg)
    cv2.arrowedLine(bev, (cx_bev, cy_bev), w2b(ux + 1.05 * math.cos(tr_r), uy + 1.05 * math.sin(tr_r)), (230, 230, 230), 1, cv2.LINE_AA, tipLength=0.18)
    hd_r = math.radians(status.head_yaw_deg)
    cv2.arrowedLine(bev, (cx_bev, cy_bev), w2b(ux + 0.80 * math.cos(hd_r), uy + 0.80 * math.sin(hd_r)), (255, 215, 40), 2, cv2.LINE_AA, tipLength=0.22)
    if status.move_heading_deg is not None:
        mv_r = math.radians(status.move_heading_deg)
        cv2.arrowedLine(bev, (cx_bev, cy_bev), w2b(ux + 0.95 * math.cos(mv_r), uy + 0.95 * math.sin(mv_r)), (40, 225, 255), 2, cv2.LINE_AA, tipLength=0.22)

    cv2.rectangle(bev, (0, 0), (bev_w, 26), (16, 18, 22), -1)
    cv2.putText(bev, "BEV Mundo (0.5m) | Cian=Cabeza  Amarillo=Mov  Blanco=Pista", (10, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (215, 225, 235), 1, cv2.LINE_AA)
    cv2.rectangle(bev, (0, 0), (bev_w - 1, bev_h - 1), (55, 62, 72), 1)
    canvas[by : by + bev_h, bx : bx + bev_w] = bev

    # 4. Bottom-right: Telemetry & Causes (636x332 at x=792, y=456)
    tx0, ty0, tw_p, th_p = 792, 456, 636, 332
    cv2.rectangle(canvas, (tx0, ty0), (tx0 + tw_p, ty0 + th_p), (22, 26, 33), -1)
    cv2.rectangle(canvas, (tx0, ty0), (tx0 + tw_p, ty0 + th_p), (55, 62, 72), 1)

    h_cur = f"{status.current_height_above_floor_m:.2f}m" if status.current_height_above_floor_m is not None else "N/A"
    z_fl = f"{status.z_floor_m:+.2f}m" if status.z_floor_m is not None else "UNSET"
    mv_s = f"{status.move_heading_deg:+.1f}deg" if status.move_heading_deg is not None else "QUIETO"
    hm_s = f"{status.head_vs_move_deg:+.1f}deg" if status.head_vs_move_deg is not None else "N/A"
    sync_s = f"{sync_ms:.1f}ms" if sync_ms is not None else "N/A"
    rgb_a = f"{rgb_age_ms:.0f}ms" if rgb_age_ms is not None else "N/A"
    pose_a = f"{pose_age_ms:.0f}ms" if pose_age_ms is not None else "N/A"

    lines_txt = [
        (f"Motivo Visibilidad: {status.visibility_reason}", badge_col),
        (f"6DoF: {'OK' if status.pose_status == 0 else 'LOST'} | dist={status.total_distance_m:.2f}m | sync={sync_s} | age(pose={pose_a}, rgb={rgb_a})", (225, 232, 240)),
        (f"XYZ(m): ({status.pos_ros[0]:+.2f}, {status.pos_ros[1]:+.2f}, {status.pos_ros[2]:+.2f}) | z_floor={z_fl} | h_cur={h_cur}", (225, 232, 240)),
        (f"Cabeza YPR: {status.ypr_deg[0]:+.1f} / {status.ypr_deg[1]:+.1f} / {status.ypr_deg[2]:+.1f} deg | HeadYaw={status.head_yaw_deg:+.1f}", (225, 232, 240)),
        (f"Mov={mv_s} ({status.speed_mps:.2f}m/s) | Cab-Mov={hm_s} | Cab-Pista={status.head_vs_track_deg:+.1f}deg", (225, 232, 240)),
        (f"Lineas: gafas={status.glasses_visible_lines}  rgb={status.rgb_visible_lines}  mundo={status.world_lines}  modo={status.heading_mode}", (225, 232, 240)),
        (f"IMU: |a|={imu_acc_mag:5.2f} m/s2  |w|={imu_gyr_mag:5.2f} rad/s | Suelo={status.floor_calib_state} (calib nominal)", (195, 210, 225)),
    ]
    for idx, (txt, col) in enumerate(lines_txt):
        cv2.putText(canvas, txt[:74], (tx0 + 12, ty0 + 26 + idx * 25), cv2.FONT_HERSHEY_SIMPLEX, 0.43, col, 1, cv2.LINE_AA)

    # Chronological recent events
    ey = ty0 + 212
    cv2.line(canvas, (tx0 + 10, ey - 10), (tx0 + tw_p - 10, ey - 10), (50, 58, 70), 1)
    cv2.putText(canvas, "Eventos recientes del nucleo espacial:", (tx0 + 12, ey + 6), cv2.FONT_HERSHEY_SIMPLEX, 0.41, (160, 175, 190), 1, cv2.LINE_AA)
    evs = status.recent_events[-4:]
    if not evs:
        cv2.putText(canvas, "  (sin eventos aun)", (tx0 + 12, ey + 28), cv2.FONT_HERSHEY_SIMPLEX, 0.39, (140, 150, 165), 1, cv2.LINE_AA)
    else:
        for i, ev in enumerate(evs):
            cv2.putText(canvas, f"  {ev.t_s:6.2f}s  {ev.kind}: {ev.detail}"[:74], (tx0 + 12, ey + 28 + i * 21), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (195, 210, 225), 1, cv2.LINE_AA)

    return canvas


def _open_ffmpeg_writer(out_mp4: Path, fps: int = 25) -> subprocess.Popen[bytes]:
    out_mp4.parent.mkdir(parents=True, exist_ok=True)
    cmd = [
        str(FFMPEG_BIN),
        "-y",
        "-loglevel",
        "error",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "bgr24",
        "-s",
        f"{FRAME_W}x{FRAME_H}",
        "-r",
        str(fps),
        "-i",
        "pipe:0",
        "-c:v",
        "libx264",
        "-preset",
        "fast",
        "-crf",
        "20",
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        str(out_mp4),
    ]
    return subprocess.Popen(cmd, stdin=subprocess.PIPE)


def run_v031_replay_and_render(
    session_name: str,
    dataset_root: Path = DEFAULT_DATASET_ROOT,
    results_root: Path = DEFAULT_RESULTS_ROOT,
    calib_yaml: Path = DEFAULT_CALIB_YAML,
    render_realtime: bool = True,
    slowmo_windows: Optional[List[Tuple[str, float, float]]] = None,
) -> ReplayMetrics:
    """Runs V0.3.1 SpatialFloorCore on a multisensor SQLite session and renders MP4s."""
    calib: AndaCalibrationConfig = load_calibration_config(calib_yaml)
    out_dir = results_root / session_name
    out_dir.mkdir(parents=True, exist_ok=True)

    with MultisensorSession(dataset_root / session_name) as sess:
        duration_s = float(sess.duration_s)
        pc = sess.load_pose_stream(5)
        imu = sess.load_imu()
        rgb_idx = sess.load_rgb_index()
        stereo_idx = sess.load_stereo_index()

        # Build sorted event stream of (t_s, priority, kind, idx)
        # Priority: 0=pose, 1=rgb, 2=stereo
        events: List[Tuple[float, int, str, int]] = []
        for i in range(len(pc.t_s)):
            if int(pc.result[i]) == 0 and not np.any(np.isnan(pc.pose_gl[i])):
                events.append((float(pc.t_s[i]), 0, "pose", i))
        for i, rm in enumerate(rgb_idx):
            events.append((float(rm.t_s), 1, "rgb", i))
        for i, sm in enumerate(stereo_idx):
            events.append((float(sm.t_s), 2, "stereo", i))
        events.sort(key=lambda x: (x[0], x[1]))

        # RGB gap & stereo completeness stats
        rgb_ts = [rm.t_s for rm in rgb_idx]
        rgb_dts_ms = np.diff(rgb_ts) * 1000.0 if len(rgb_ts) >= 2 else np.zeros(0)
        rgb_gaps_80 = int(np.sum(rgb_dts_ms > 80.0))
        rgb_gaps_250 = int(np.sum(rgb_dts_ms > 250.0))
        rgb_max_gap = float(np.max(rgb_dts_ms)) if len(rgb_dts_ms) else 0.0
        stereo_incomplete = sum(1 for sm in stereo_idx if (sm.mask & 3) != 3)

        # Tracking loss intervals from pose_current
        losses: List[Dict[str, Any]] = []
        loss_t0: Optional[float] = None
        for i in range(len(pc.t_s)):
            lost = int(pc.status[i]) != 0 or int(pc.result[i]) != 0
            if lost and loss_t0 is None:
                loss_t0 = float(pc.t_s[i])
            elif not lost and loss_t0 is not None:
                t1 = float(pc.t_s[i])
                losses.append({"t_start_s": round(loss_t0, 3), "t_end_s": round(t1, 3), "duration_s": round(t1 - loss_t0, 3)})
                loss_t0 = None
        if loss_t0 is not None and len(pc.t_s):
            t1 = float(pc.t_s[-1])
            losses.append({"t_start_s": round(loss_t0, 3), "t_end_s": round(t1, 3), "duration_s": round(t1 - loss_t0, 3)})

        # Pass 1: Pure V0.3.1 evaluation at exact RGB & pose timestamps (plus timeline CSV)
        core_eval = SpatialFloorCore(calib, auto_calibrate_on_lock=True, heading_mode="move_aligned", show_tile_grid=False)
        state_counts_rgb: Counter[str] = Counter()
        reason_counts_rgb: Counter[str] = Counter()
        line_centers: Dict[int, List[np.ndarray]] = defaultdict(list)
        line_angles: Dict[int, List[float]] = defaultdict(list)
        sync_errors: List[float] = []
        pitches: List[float] = []
        heights: List[float] = []
        looking_down_frames = 0
        looking_down_glasses_vis = 0
        looking_down_rgb_vis = 0
        ev_counts: Counter[str] = Counter()
        seen_ev_keys = set()
        calib_at_s: Optional[float] = None
        last_status: Optional[SpatialStatus] = None
        timeline_rows: List[List[Any]] = []

        pw, ph = int(calib.gait.process_width), int(calib.gait.process_height)
        for t_s, _, kind, idx in events:
            if kind == "pose":
                core_eval.ingest_gl_pose(pc.pose_gl[idx].tolist(), int(pc.host_ns[idx]), 1, int(pc.status[idx]), t_s)
                continue
            if kind == "rgb":
                rm = rgb_idx[idx]
                bgr = sess.decode_rgb(rm.sequence)
                if bgr is None:
                    continue
                proc = cv2.resize(bgr, (pw, ph), interpolation=cv2.INTER_AREA) if (bgr.shape[1] != pw or bgr.shape[0] != ph) else bgr
                core_eval.ingest_rgb_frame(proc, int(rm.host_ns))
                st = core_eval.step(t_s)
                last_status = st
                if calib_at_s is None and st.z_floor_m is not None:
                    calib_at_s = round(t_s, 3)

                synced = core_eval.pose_buffer.lookup(int(rm.host_ns), expected_gen=st.recenter_gen)
                if synced is not None:
                    sync_errors.append(float(synced[2]))

                for ln in st.lines_snapshot:
                    line_centers[ln.line_id].append(ln.center_xy.copy())
                    line_angles[ln.line_id].append(math.atan2(float(ln.tangent_xy[1]), float(ln.tangent_xy[0])))

                for ev in core_eval.events:
                    k = (round(ev.t_s, 6), ev.kind, ev.detail)
                    if k not in seen_ev_keys:
                        seen_ev_keys.add(k)
                        ev_counts[ev.kind] += 1

                reason = _classify_reason(st)
                state_counts_rgb[st.state_code] += 1
                reason_counts_rgb[reason] += 1
                if st.pose_status == 0:
                    pitches.append(float(st.ypr_deg[1]))
                    if st.current_height_above_floor_m is not None:
                        heights.append(float(st.current_height_above_floor_m))
                    if st.ypr_deg[1] >= 15.0:
                        looking_down_frames += 1
                        if st.glasses_visible_lines > 0:
                            looking_down_glasses_vis += 1
                        if st.rgb_visible_lines > 0:
                            looking_down_rgb_vis += 1

                timeline_rows.append([
                    round(t_s, 4),
                    st.state_code,
                    reason,
                    st.pose_status,
                    round(st.pos_ros[0], 4),
                    round(st.pos_ros[1], 4),
                    round(st.pos_ros[2], 4),
                    round(st.ypr_deg[0], 2),
                    round(st.ypr_deg[1], 2),
                    round(st.ypr_deg[2], 2),
                    round(st.head_yaw_deg, 2),
                    round(st.move_heading_deg, 2) if st.move_heading_deg is not None else "",
                    round(st.track_heading_deg, 2),
                    round(st.head_vs_move_deg, 2) if st.head_vs_move_deg is not None else "",
                    round(st.head_vs_track_deg, 2),
                    int(st.is_moving),
                    round(st.speed_mps, 3),
                    round(st.total_distance_m, 3),
                    st.glasses_visible_lines,
                    st.rgb_visible_lines,
                    st.world_lines,
                ])

        csv_path = out_dir / "v031_timeline.csv"
        with csv_path.open("w", newline="", encoding="utf-8") as fp:
            wr = csv.writer(fp)
            wr.writerow([
                "t_s", "state_code", "reason", "pose_status", "x_m", "y_m", "z_m",
                "yaw_deg", "pitch_deg", "roll_deg", "head_yaw_deg", "move_heading_deg",
                "track_heading_deg", "head_vs_move_deg", "head_vs_track_deg",
                "is_moving", "speed_mps", "total_distance_m",
                "glasses_visible_lines", "rgb_visible_lines", "world_lines",
            ])
            wr.writerows(timeline_rows)

        max_drift_mm = 0.0
        max_ang_deg = 0.0
        for lid, pts in line_centers.items():
            if len(pts) >= 2:
                arr = np.asarray(pts)
                d_mm = float(np.max(np.linalg.norm(arr - arr[0], axis=1))) * 1000.0
                max_drift_mm = max(max_drift_mm, d_mm)
                angs = np.unwrap(np.asarray(line_angles[lid]))
                max_ang_deg = max(max_ang_deg, math.degrees(float(np.max(np.abs(angs - angs[0])))))

        pose_ok_cnt = int(np.sum((pc.status == 0) & (pc.result == 0)))
        metrics = ReplayMetrics(
            session_name=session_name,
            duration_s=round(duration_s, 3),
            calib_at_s=calib_at_s,
            pose_total=len(pc.t_s),
            pose_stable=pose_ok_cnt,
            pose_stable_pct=round(100.0 * pose_ok_cnt / max(1, len(pc.t_s)), 2),
            rgb_total=len(rgb_idx),
            rgb_gaps_gt_80ms=rgb_gaps_80,
            rgb_gaps_gt_250ms=rgb_gaps_250,
            rgb_max_gap_ms=round(rgb_max_gap, 2),
            stereo_total=len(stereo_idx),
            stereo_incomplete=stereo_incomplete,
            sync_median_ms=round(float(np.median(sync_errors)), 2) if sync_errors else 0.0,
            sync_p95_ms=round(float(np.percentile(sync_errors, 95)), 2) if sync_errors else 0.0,
            sync_max_ms=round(float(np.max(sync_errors)), 2) if sync_errors else 0.0,
            total_distance_m=round(last_status.total_distance_m, 3) if last_status else 0.0,
            unique_line_ids=len(line_centers),
            max_software_world_drift_mm=round(max_drift_mm, 4),
            max_software_angle_drift_deg=round(max_ang_deg, 4),
            pitch_min_deg=round(min(pitches), 1) if pitches else 0.0,
            pitch_max_deg=round(max(pitches), 1) if pitches else 0.0,
            height_min_m=round(min(heights), 3) if heights else None,
            height_max_m=round(max(heights), 3) if heights else None,
            looking_down_frames=looking_down_frames,
            looking_down_glasses_visible_pct=round(100.0 * looking_down_glasses_vis / looking_down_frames, 1) if looking_down_frames else 0.0,
            looking_down_rgb_visible_pct=round(100.0 * looking_down_rgb_vis / looking_down_frames, 1) if looking_down_frames else 0.0,
            state_counts_rgb=dict(state_counts_rgb),
            disappearance_reasons_rgb=dict(reason_counts_rgb),
            tracking_loss_intervals=losses,
            event_counts=dict(ev_counts),
        )
        (out_dir / "v031_replay_metrics.json").write_text(
            json.dumps(asdict(metrics), indent=2, ensure_ascii=False) + "\n",
            encoding="utf-8",
        )

        # Helper to render a wall-clock time-preserving video (either 1.0x realtime or 0.25x slow-mo)
        def _render_video(out_mp4: Path, t_start: float, t_end: float, dt_step: float, speed_label: str) -> None:
            core_vid = SpatialFloorCore(calib, auto_calibrate_on_lock=True, heading_mode="move_aligned", show_tile_grid=False)
            full_trail: List[np.ndarray] = []
            last_trail_p: Optional[np.ndarray] = None
            history: Deque[Tuple[float, float, float, float, str, bool]] = deque(maxlen=900)

            ev_ptr = 0
            n_ev = len(events)
            imu_ptr = 0
            n_imu = len(imu.t_s)

            last_rgb_full: Optional[np.ndarray] = None
            last_rgb_t: Optional[float] = None
            last_pose_t: Optional[float] = None
            last_st_l: Optional[np.ndarray] = None
            last_st_r: Optional[np.ndarray] = None
            last_st_mask: Optional[int] = None
            last_st_t: Optional[float] = None
            last_acc_mag = 9.81
            last_gyr_mag = 0.0

            proc_ff = _open_ffmpeg_writer(out_mp4, fps=25)
            assert proc_ff.stdin is not None
            try:
                t_grid = 0.0
                n_frames = int(math.floor((t_end - 0.0) / dt_step)) + 1
                for k in range(n_frames):
                    t_grid = k * dt_step
                    if t_grid > duration_s + 1e-6:
                        break
                    # Advance sensor events up to t_grid
                    while ev_ptr < n_ev and events[ev_ptr][0] <= t_grid:
                        ets, _, ekind, eidx = events[ev_ptr]
                        ev_ptr += 1
                        if ekind == "pose":
                            core_vid.ingest_gl_pose(pc.pose_gl[eidx].tolist(), int(pc.host_ns[eidx]), 1, int(pc.status[eidx]), ets)
                            last_pose_t = ets
                            if int(pc.status[eidx]) == 0:
                                xy = pc.pos_ros[eidx, :2].copy()
                                if last_trail_p is None or float(np.linalg.norm(xy - last_trail_p)) >= 0.03:
                                    full_trail.append(xy)
                                    last_trail_p = xy
                        elif ekind == "rgb":
                            # Only decode RGB if we are near or inside the render window (fast skip for slow-mo!)
                            rm = rgb_idx[eidx]
                            last_rgb_t = ets
                            if t_grid >= t_start - 1.0:
                                dec = sess.decode_rgb(rm.sequence)
                                if dec is not None:
                                    last_rgb_full = dec
                                    proc = cv2.resize(dec, (pw, ph), interpolation=cv2.INTER_AREA) if (dec.shape[1] != pw or dec.shape[0] != ph) else dec
                                    core_vid.ingest_rgb_frame(proc, int(rm.host_ns))
                            else:
                                core_vid.latest_rgb_mono_ns = int(rm.host_ns)
                        elif ekind == "stereo":
                            sm = stereo_idx[eidx]
                            last_st_t = ets
                            last_st_mask = sm.mask
                            if t_grid >= t_start - 0.5:
                                st_planes = sess.decode_stereo(sm.sequence)
                                last_st_l = st_planes["left0"]
                                last_st_r = st_planes["right0"]

                    while imu_ptr < n_imu and imu.t_s[imu_ptr] <= t_grid:
                        last_acc_mag = float(np.linalg.norm(imu.acc[imu_ptr]))
                        last_gyr_mag = float(np.linalg.norm(imu.gyr[imu_ptr]))
                        imu_ptr += 1

                    st = core_vid.step(t_grid)
                    rgb_age_ms = (t_grid - last_rgb_t) * 1000.0 if last_rgb_t is not None else None
                    pose_age_ms = (t_grid - last_pose_t) * 1000.0 if last_pose_t is not None else None
                    stereo_age_ms = (t_grid - last_st_t) * 1000.0 if last_st_t is not None else None
                    rgb_gap = (rgb_age_ms is None) or (rgb_age_ms > 80.0)
                    history.append((t_grid, float(st.ypr_deg[1]), float(st.speed_mps), last_acc_mag - 9.81, st.state_code, rgb_gap))

                    if t_grid < t_start - 1e-6:
                        continue

                    synced = (
                        core_vid.pose_buffer.lookup(core_vid.latest_rgb_mono_ns, expected_gen=st.recenter_gen)
                        if core_vid.latest_rgb_mono_ns > 0
                        else None
                    )
                    sync_ms_val = float(synced[2]) if synced is not None else None

                    frame = _compose_frame(
                        session_name=session_name,
                        t_now=t_grid,
                        duration_s=duration_s,
                        speed_label=speed_label,
                        core=core_vid,
                        status=st,
                        full_trail_xy=full_trail,
                        rgb_bgr_full=last_rgb_full,
                        rgb_age_ms=rgb_age_ms,
                        pose_age_ms=pose_age_ms,
                        sync_ms=sync_ms_val,
                        stereo_l=last_st_l,
                        stereo_r=last_st_r,
                        stereo_mask=last_st_mask,
                        stereo_age_ms=stereo_age_ms,
                        imu_acc_mag=last_acc_mag,
                        imu_gyr_mag=last_gyr_mag,
                        history=history,
                    )
                    proc_ff.stdin.write(frame.tobytes())
            finally:
                proc_ff.stdin.close()
                rc = proc_ff.wait()
                if rc != 0:
                    raise RuntimeError(f"ffmpeg failed with exit code {rc} for {out_mp4}")

        short_id = session_name.split("_")[1] if "_" in session_name else session_name
        if render_realtime:
            t0_w = time.perf_counter()
            rt_mp4 = out_dir / f"P01_{short_id}_v031_realtime.mp4"
            _render_video(rt_mp4, 0.0, duration_s, 0.04, "1.0x TIEMPO REAL (25 fps)")
            print(f"  Rendered {rt_mp4.name} in {time.perf_counter() - t0_w:.1f}s")

        if slowmo_windows:
            for tag, w0, w1 in slowmo_windows:
                t0_w = time.perf_counter()
                sm_mp4 = out_dir / f"P01_{short_id}_slowmo_{tag}.mp4"
                _render_video(sm_mp4, max(0.0, w0), min(duration_s, w1), 0.01, "0.25x CAMARA LENTA (10ms/frame)")
                print(f"  Rendered {sm_mp4.name} [{w0:.1f}-{w1:.1f}s] in {time.perf_counter() - t0_w:.1f}s")

    return metrics

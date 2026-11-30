"""Pruebas unitarias para reconstrucción métrica del suelo, sincronización y mapa 2D."""

from __future__ import annotations

import math
from pathlib import Path

import cv2
import numpy as np
import yaml

from anda_ar_floor.floor_geometry import (
    build_ray_table,
    camera_forward_xy,
    project_camera_fov_on_ground,
    project_floor_pixels_to_ground,
)
from anda_ar_floor.floor_grid import MetricFloorGrid
from anda_ar_floor.map_renderer import (
    COLOR_CURRENT_FLOOR_BGR,
    COLOR_UNKNOWN_BGR,
    TopDownRenderState,
    render_top_down_map_rgb,
)
from anda_ar_floor.pose_sync import PoseSyncBuffer, pose_to_se3


def _load_webcam_calib():
    calib_path = Path(__file__).resolve().parents[3] / "calibration" / "webcam.yaml"
    with calib_path.open("r", encoding="utf-8") as fh:
        data = yaml.safe_load(fh)
    K = np.asarray(data["camera_matrix"]["data"], dtype=np.float64).reshape(3, 3)
    D = np.asarray(data["distortion_coefficients"]["data"], dtype=np.float64)
    w = int(data["image_width"])
    h = int(data["image_height"])
    return K, D, w, h


def _look_at_world_cam(cam_pos_xyz, target_xyz, up_world=(0.0, 0.0, 1.0)) -> np.ndarray:
    """Construye T_world_cam siguiendo convención óptica ROS (+X der, +Y abajo, +Z adelante)."""
    c = np.asarray(cam_pos_xyz, dtype=np.float64)
    tgt = np.asarray(target_xyz, dtype=np.float64)
    z_cam = tgt - c
    z_cam /= np.linalg.norm(z_cam)
    up = np.asarray(up_world, dtype=np.float64)
    x_cam = np.cross(z_cam, up)
    x_cam /= np.linalg.norm(x_cam)
    y_cam = np.cross(z_cam, x_cam)
    y_cam /= np.linalg.norm(y_cam)

    T = np.eye(4, dtype=np.float64)
    T[:3, 0] = x_cam
    T[:3, 1] = y_cam
    T[:3, 2] = z_cam
    T[:3, 3] = c
    return T


def _project_world_polygon_to_mask(
    poly_world_xyz: np.ndarray,
    T_world_cam: np.ndarray,
    K: np.ndarray,
    D: np.ndarray,
    width: int,
    height: int,
    class_id: int = 1,
) -> np.ndarray:
    T_cam_world = np.linalg.inv(T_world_cam)
    rvec, _ = cv2.Rodrigues(T_cam_world[:3, :3])
    tvec = T_cam_world[:3, 3].reshape(3, 1)
    img_pts, _ = cv2.projectPoints(poly_world_xyz.astype(np.float64), rvec, tvec, K, D)
    mask = np.zeros((height, width), dtype=np.uint8)
    cv2.fillPoly(mask, [np.round(img_pts.reshape(-1, 2)).astype(np.int32)], int(class_id))
    return mask


def test_ray_plane_accuracy_with_real_calibration():
    K, D, w, h = _load_webcam_calib()
    T_world_cam = _look_at_world_cam((0.0, -0.4, 1.35), (0.0, 1.4, 0.0))
    ray_table = build_ray_table(K, D, w, h, sample_stride=2, mask_is_undistorted=False)

    test_pts = np.array(
        [
            [-0.45, 0.90, 0.0],
            [0.35, 1.25, 0.0],
            [0.00, 1.75, 0.0],
            [-0.25, 2.20, 0.0],
        ],
        dtype=np.float64,
    )
    T_cam_world = np.linalg.inv(T_world_cam)
    rvec, _ = cv2.Rodrigues(T_cam_world[:3, :3])
    tvec = T_cam_world[:3, 3].reshape(3, 1)
    uv, _ = cv2.projectPoints(test_pts, rvec, tvec, K, D)
    uv = uv.reshape(-1, 2)

    for idx, (u, v) in enumerate(uv):
        ui = int(round(u))
        vi = int(round(v))
        assert 10 <= ui < w - 10 and 10 <= vi < h - 10
        mask = np.zeros((h, w), dtype=np.uint8)
        cv2.circle(mask, (ui, vi), 8, 1, -1)
        res = project_floor_pixels_to_ground(
            mask=mask,
            ray_table=ray_table,
            T_world_cam=T_world_cam,
            ground_plane_z=0.0,
            erode_px=0,
        )
        assert res.valid and res.projected_points > 0
        centroid = np.mean(res.points_xyz, axis=0)
        err = float(np.linalg.norm(centroid[:2] - test_pts[idx, :2]))
        assert err < 0.015


def test_multiview_spatial_invariance_across_camera_motion():
    K, D, w, h = _load_webcam_calib()
    ray_table = build_ray_table(K, D, w, h, sample_stride=2)

    # Rectángulo fijo de suelo en mundo: X in [-0.6, 0.6], Y in [0.8, 2.0].
    floor_poly = np.array(
        [[-0.6, 0.8, 0.0], [0.6, 0.8, 0.0], [0.6, 2.0, 0.0], [-0.6, 2.0, 0.0]],
        dtype=np.float64,
    )
    poses = [
        _look_at_world_cam((0.0, -0.35, 1.35), (0.0, 1.35, 0.0)),
        _look_at_world_cam((0.65, -0.10, 1.30), (0.05, 1.35, 0.0)),
        _look_at_world_cam((-0.55, 0.25, 1.40), (0.0, 1.40, 0.0)),
    ]

    view_masks = []
    combined_grid = MetricFloorGrid(width_m=6.0, height_m=6.0, resolution_m=0.05, origin_x=-3.0, origin_y=-2.0, min_confirm_hits=2)
    for T in poses:
        mask = _project_world_polygon_to_mask(floor_poly, T, K, D, w, h, class_id=1)
        res = project_floor_pixels_to_ground(mask, ray_table, T, erode_px=2)
        assert res.valid and res.projected_points > 200
        g_single = MetricFloorGrid(width_m=6.0, height_m=6.0, resolution_m=0.05, origin_x=-3.0, origin_y=-2.0, min_confirm_hits=1)
        g_single.update(res.points_xyz)
        view_masks.append(g_single.confirmed_floor_mask())
        combined_grid.update(res.points_xyz)

    # Las 3 vistas deben coincidir en la misma región mundial sin deriva.
    intersection = view_masks[0] & view_masks[1] & view_masks[2]
    union = view_masks[0] | view_masks[1] | view_masks[2]
    iou = float(np.count_nonzero(intersection)) / float(np.count_nonzero(union))
    assert iou > 0.85

    confirmed = combined_grid.confirmed_floor_mask()
    ys, xs = np.where(confirmed)
    cx = combined_grid.origin_x + (float(np.mean(xs)) + 0.5) * combined_grid.resolution_m
    cy = combined_grid.origin_y + (float(np.mean(ys)) + 0.5) * combined_grid.resolution_m
    assert abs(cx - 0.0) < 0.05
    assert abs(cy - 1.4) < 0.05


def test_elevated_classes_not_projected_and_unknown_remains_minus_one():
    K, D, w, h = _load_webcam_calib()
    ray_table = build_ray_table(K, D, w, h, sample_stride=2)
    T = _look_at_world_cam((0.0, -0.3, 1.35), (0.0, 1.4, 0.0))

    # Máscara con solo pared (2), obstáculo (3), persona (4) y desconocido (0): 0 puntos de suelo.
    non_floor = np.zeros((h, w), dtype=np.uint8)
    non_floor[0:150, :] = 2
    non_floor[150:320, 100:320] = 3
    non_floor[150:320, 350:500] = 4
    res_none = project_floor_pixels_to_ground(non_floor, ray_table, T, erode_px=4)
    assert res_none.valid
    assert res_none.projected_points == 0

    # Con borde de obstáculo adyacente al suelo, la erosión limpia los píxeles fronterizos.
    mixed = np.full((h, w), 1, dtype=np.uint8)
    mixed[200:340, 220:420] = 3
    res_no_erode = project_floor_pixels_to_ground(mixed, ray_table, T, erode_px=0)
    res_eroded = project_floor_pixels_to_ground(mixed, ray_table, T, erode_px=6)
    assert res_eroded.eroded_floor_pixels < res_no_erode.eroded_floor_pixels

    grid = MetricFloorGrid(width_m=2.0, height_m=2.0, resolution_m=0.1, origin_x=-1.0, origin_y=-1.0, min_confirm_hits=2)
    occ = grid.to_occupancy_grid_data()
    assert all(v == -1 for v in occ)


def test_geometry_guards_upward_grazing_range_and_height():
    K, D, w, h = _load_webcam_calib()
    ray_table = build_ray_table(K, D, w, h, sample_stride=4)
    full_floor = np.full((h, w), 1, dtype=np.uint8)

    # Cámara bajo el suelo -> rechazo.
    T_low = _look_at_world_cam((0.0, 0.0, 0.02), (0.0, 1.0, 0.0))
    res_low = project_floor_pixels_to_ground(full_floor, ray_table, T_low, min_camera_height_m=0.08)
    assert not res_low.valid and res_low.reason == "camera_below_ground"

    # Cámara mirando hacia arriba -> sin intersección en suelo.
    T_up = _look_at_world_cam((0.0, 0.0, 1.2), (0.0, 1.0, 2.5))
    res_up = project_floor_pixels_to_ground(full_floor, ray_table, T_up, min_grazing_angle_deg=6.0)
    assert res_up.valid and res_up.projected_points == 0

    # Cámara inclinada al frente con límite de rango: acepta suelo cercano y recorta el lejano.
    T_tilt = _look_at_world_cam((0.0, 0.0, 1.2), (0.0, 2.5, 0.4))
    res_lim = project_floor_pixels_to_ground(full_floor, ray_table, T_tilt, max_range_m=2.5, erode_px=0)
    assert res_lim.valid and res_lim.projected_points > 0 and res_lim.rejected_range > 0
    cam_pos = T_tilt[:3, 3]
    dists = np.linalg.norm(res_lim.points_xyz - cam_pos, axis=1)
    assert float(dists.max()) <= 2.501


def test_temporal_sync_delayed_mask_dropped_aruco_and_viture_interpolation():
    buf = PoseSyncBuffer(max_entries=120)

    # Flujo ArUco a 30 Hz (dt = 33.33 ms) con desplazamiento en X.
    t0 = 1_000_000_000_000
    dt_30hz = 33_333_333
    for i in range(15):
        if i == 10:
            continue  # Simula un fotograma ArUco perdido (hueco de 66.7 ms).
        x = 0.05 * i
        T = pose_to_se3((x, -0.5, 1.3), (0.0, 0.0, 0.0, 1.0))
        buf.add_pose(t0 + i * dt_30hz, 10.0 + i * 0.0333, T, "marker_0")

    # 1) Máscara del frame 5 llegada 140 ms después debe empatar EXACTAMENTE con frame 5 (x=0.25), no con frame 14.
    match_exact = buf.lookup(t0 + 5 * dt_30hz, max_sync_diff_ms=20.0, max_interp_gap_ms=50.0, max_mask_lag_ms=600.0)
    assert match_exact.matched and match_exact.mode == "exact"
    assert abs(float(match_exact.T_world_cam[0, 3]) - 0.25) < 1e-6
    assert match_exact.sync_error_ms == 0.0

    # 2) Máscara del frame 10 (perdido por ArUco) debe RECHAZARSE (ni interpolar hueco >50ms ni usar vecino >20ms).
    match_drop = buf.lookup(t0 + 10 * dt_30hz, max_sync_diff_ms=20.0, max_interp_gap_ms=50.0, max_mask_lag_ms=600.0)
    assert not match_drop.matched and match_drop.reason == "no_synced_pose"

    # 3) Máscara muy antigua (> max_mask_lag_ms) se rechaza como obsoleta.
    match_stale = buf.lookup(t0, max_sync_diff_ms=20.0, max_interp_gap_ms=50.0, max_mask_lag_ms=200.0)
    assert not match_stale.matched and match_stale.reason == "stale_mask"

    # 4) Flujo asíncrono tipo VITURE a 100 Hz (dt = 10 ms): interpola suavemente en SE(3).
    viture_buf = PoseSyncBuffer(max_entries=120)
    for i in range(10):
        T = pose_to_se3((0.1 * i, 0.0, 1.4), (0.0, 0.0, 0.0, 1.0))
        viture_buf.add_pose(t0 + i * 10_000_000, 20.0 + i * 0.01, T, "viture_world")
    interp = viture_buf.lookup(t0 + 35_000_000, max_sync_diff_ms=20.0, max_interp_gap_ms=50.0)
    assert interp.matched and interp.mode == "interpolated"
    assert abs(float(interp.T_world_cam[0, 3]) - 0.35) < 1e-6


def test_top_down_renderer_outputs_valid_rgb_and_preserves_map_on_tracking_loss():
    K, D, w, h = _load_webcam_calib()
    T = _look_at_world_cam((0.0, -0.35, 1.35), (0.0, 1.3, 0.0))
    fwd_xy, yaw_deg = camera_forward_xy(T)
    fov = project_camera_fov_on_ground(K, D, w, h, T)

    grid = MetricFloorGrid(width_m=6.0, height_m=6.0, resolution_m=0.05, origin_x=-3.0, origin_y=-2.0, min_confirm_hits=1)
    pts = np.array([[0.0, 1.2, 0.0], [0.05, 1.2, 0.0], [0.0, 1.25, 0.0]], dtype=np.float32)
    grid.update(pts)
    grid.record_camera_position(0.0, -0.35)

    state_ok = TopDownRenderState(
        tracking_valid=True,
        tracking_reason="ok",
        world_frame="marker_0",
        camera_xyz=(0.0, -0.35, 1.35),
        camera_forward_xy=fwd_xy,
        camera_yaw_deg=yaw_deg,
        fov_polygon_xy=fov,
        sync_mode="exact",
        sync_reason="ok",
        sync_error_ms=0.0,
        mask_lag_ms=130.0,
    )
    img_ok = render_top_down_map_rgb(grid, state_ok, map_size_px=400)
    assert img_ok.dtype == np.uint8 and img_ok.shape[1] == 400 and img_ok.shape[2] == 3

    # Al perder tracking, no borramos celdas confirmadas y renderizamos estado perdido sin error.
    grid.clear_last_seen()
    state_lost = TopDownRenderState(
        tracking_valid=False,
        tracking_reason="tracking_lost",
        world_frame="marker_0",
        camera_xyz=(0.0, -0.35, 1.35),
        camera_forward_xy=fwd_xy,
        camera_yaw_deg=yaw_deg,
        fov_polygon_xy=None,
        sync_mode="rejected",
        sync_reason="no_synced_pose",
        sync_error_ms=None,
        mask_lag_ms=None,
    )
    img_lost = render_top_down_map_rgb(grid, state_lost, map_size_px=400)
    assert img_lost.shape == img_ok.shape
    assert grid.confirmed_cell_count() > 0

    # El color de suelo actual (RGB) y desconocido (RGB) deben estar presentes en img_ok.
    curr_rgb = np.array(COLOR_CURRENT_FLOOR_BGR[::-1], dtype=np.uint8)
    unk_rgb = np.array(COLOR_UNKNOWN_BGR[::-1], dtype=np.uint8)
    assert np.any(np.all(img_ok == curr_rgb, axis=-1))
    assert np.any(np.all(img_ok == unk_rgb, axis=-1))

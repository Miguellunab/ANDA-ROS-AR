"""Pruebas unitarias para mapa dinámico de ocupación, contactos y oclusión."""

from __future__ import annotations

from pathlib import Path

import cv2
import numpy as np
import yaml

from anda_ar_floor.floor_geometry import build_ray_table, camera_forward_xy, project_camera_fov_on_ground
from anda_ar_occupancy.observations import (
    CLASS_FLOOR,
    CLASS_OBSTACLE,
    CLASS_PERSON,
    CLASS_UNKNOWN,
    CLASS_WALL,
    OccupancyObservation,
    STATE_FREE,
    STATE_OBSTACLE_CONTACT,
    STATE_OCCLUDED,
    STATE_PERSON_CONTACT,
    STATE_UNKNOWN,
    STATE_WALL_CONTACT,
)
from anda_ar_occupancy.occupancy_geometry import (
    extract_ground_contacts,
    extract_monocular_observation,
)
from anda_ar_occupancy.occupancy_grid import DynamicOccupancyGrid
from anda_ar_occupancy.occupancy_renderer import (
    COLOR_FREE_CURRENT_BGR,
    COLOR_OBSTACLE_CONTACT_BGR,
    COLOR_OCCLUDED_BGR,
    COLOR_PERSON_CONTACT_BGR,
    COLOR_UNKNOWN_BGR,
    COLOR_WALL_CONTACT_BGR,
    OccupancyRenderState,
    render_occupancy_map_rgb,
)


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


def _paint_world_polygon(
    mask: np.ndarray,
    poly_world_xyz: np.ndarray,
    T_world_cam: np.ndarray,
    K: np.ndarray,
    D: np.ndarray,
    class_id: int,
) -> None:
    T_cam_world = np.linalg.inv(T_world_cam)
    rvec, _ = cv2.Rodrigues(T_cam_world[:3, :3])
    tvec = T_cam_world[:3, 3].reshape(3, 1)
    img_pts, _ = cv2.projectPoints(poly_world_xyz.astype(np.float64), rvec, tvec, K, D)
    cv2.fillPoly(mask, [np.round(img_pts.reshape(-1, 2)).astype(np.int32)], int(class_id))


def _paint_world_box_front(
    mask: np.ndarray,
    x_min: float,
    x_max: float,
    y_plane: float,
    z_min: float,
    z_max: float,
    T_world_cam: np.ndarray,
    K: np.ndarray,
    D: np.ndarray,
    class_id: int,
) -> None:
    poly = np.array(
        [
            [x_min, y_plane, z_min],
            [x_max, y_plane, z_min],
            [x_max, y_plane, z_max],
            [x_min, y_plane, z_max],
        ],
        dtype=np.float64,
    )
    _paint_world_polygon(mask, poly, T_world_cam, K, D, class_id)


def test_ground_contacts_precision_and_no_elevated_hallucination():
    K, D, w, h = _load_webcam_calib()
    ray_table = build_ray_table(K, D, w, h, sample_stride=2, mask_is_undistorted=False)
    T = _look_at_world_cam((0.0, -0.45, 1.35), (0.0, 1.45, 0.0))

    mask = np.zeros((h, w), dtype=np.uint8)
    floor_poly = np.array(
        [[-1.2, 0.6, 0.0], [1.2, 0.6, 0.0], [1.2, 2.4, 0.0], [-1.2, 2.4, 0.0]],
        dtype=np.float64,
    )
    _paint_world_polygon(mask, floor_poly, T, K, D, CLASS_FLOOR)

    # Pared real en Y = 2.05 m tocando el suelo.
    _paint_world_box_front(mask, -0.9, 0.9, 2.05, 0.0, 1.2, T, K, D, CLASS_WALL)
    # Cuadro/obstáculo colgado sobre la pared (z=0.55..0.95) -> NO toca suelo, no debe proyectarse.
    _paint_world_box_front(mask, -0.25, 0.25, 2.05, 0.55, 0.95, T, K, D, CLASS_OBSTACLE)

    # Silla/obstáculo en suelo en X=[-0.55, -0.25], Y=1.35 m, altura 0.7 m.
    _paint_world_box_front(mask, -0.55, -0.25, 1.35, 0.0, 0.70, T, K, D, CLASS_OBSTACLE)

    # Persona en suelo en X=[0.20, 0.50], Y=1.45 m, altura 1.55 m.
    _paint_world_box_front(mask, 0.20, 0.50, 1.45, 0.0, 1.55, T, K, D, CLASS_PERSON)

    # Simular banda realista de baja confianza (unknown, 4 px) entre objetos y suelo.
    edges = np.zeros((h, w), dtype=np.uint8)
    for cls_id in (CLASS_WALL, CLASS_OBSTACLE, CLASS_PERSON):
        reg = (mask == cls_id).astype(np.uint8)
        dil = cv2.dilate(reg, np.ones((5, 5), dtype=np.uint8))
        edges |= (dil > 0) & (mask == CLASS_FLOOR)
    mask[edges] = CLASS_UNKNOWN

    # Objeto cortado en el borde inferior de la imagen: no debe generar contacto falso.
    mask[h - 35 : h, 260:380] = CLASS_OBSTACLE

    res = extract_ground_contacts(mask, ray_table, T, ground_plane_z=0.0)
    assert res.valid and res.reason == "ok"
    assert len(res.wall_contact_xyz) > 0
    assert len(res.obstacle_contact_xyz) > 0
    assert len(res.person_contact_xyz) > 0

    # Verificar precisión métrica de los contactos sobre sus verdaderas líneas de base.
    assert abs(float(np.median(res.wall_contact_xyz[:, 1])) - 2.05) < 0.06
    assert abs(float(np.median(res.obstacle_contact_xyz[:, 1])) - 1.35) < 0.06
    assert np.all(res.obstacle_contact_xyz[:, 0] < -0.10)  # No incluye objeto colgado ni borde inferior.
    assert abs(float(np.median(res.person_contact_xyz[:, 1])) - 1.45) < 0.06
    assert 0.15 < float(np.median(res.person_contact_xyz[:, 0])) < 0.55

    # Cámara volcada 90° de lado -> no extrae contactos falsos.
    T_rolled = T.copy()
    R_roll90 = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    T_rolled[:3, :3] = T[:3, :3] @ R_roll90
    res_roll = extract_ground_contacts(mask, ray_table, T_rolled, ground_plane_z=0.0)
    assert res_roll.valid and res_roll.reason == "camera_roll_too_large"
    assert len(res_roll.obstacle_contact_xyz) == 0 and len(res_roll.person_contact_xyz) == 0


def test_dynamic_floor_invalidation_and_recovery_when_person_enters_and_leaves():
    K, D, w, h = _load_webcam_calib()
    ray_table = build_ray_table(K, D, w, h, sample_stride=2, mask_is_undistorted=False)
    T = _look_at_world_cam((0.0, -0.5, 1.35), (0.0, 1.45, 0.0))
    grid = DynamicOccupancyGrid(width_m=6.0, height_m=6.0, resolution_m=0.05, origin_x=-3.0, origin_y=-2.0)

    floor_poly = np.array(
        [[-0.9, 0.7, 0.0], [0.9, 0.7, 0.0], [0.9, 2.3, 0.0], [-0.9, 2.3, 0.0]],
        dtype=np.float64,
    )
    clear_mask = np.zeros((h, w), dtype=np.uint8)
    _paint_world_polygon(clear_mask, floor_poly, T, K, D, CLASS_FLOOR)

    # Etapa 1: observar suelo despejado durante 3 frames.
    for i in range(3):
        ok, _, obs, _ = extract_monocular_observation(
            stamp_ns=1_000_000_000 + i * 150_000_000,
            arrival_mono=10.0 + i * 0.15,
            mask=clear_mask,
            ray_table=ray_table,
            K=K,
            D=D,
            T_world_cam=T,
            cell_centers_xy=grid.cell_centers_xy,
            active_mask=grid.active_cells_mask(),
        )
        assert ok and obs is not None
        grid.update(obs)

    # Verificar que detrás del punto donde entrará la persona (x=0, y=1.65) el suelo es libre.
    row_behind = int(round((1.65 - grid.origin_y) / grid.resolution_m))
    col_center = int(round((0.0 - grid.origin_x) / grid.resolution_m))
    col_side = int(round((-0.65 - grid.origin_x) / grid.resolution_m))
    row_never_seen = int(round((2.65 - grid.origin_y) / grid.resolution_m))
    assert grid.state_grid[row_behind, col_center] == STATE_FREE
    assert grid.state_grid[row_behind, col_side] == STATE_FREE
    assert grid.state_grid[row_never_seen, col_center] == STATE_UNKNOWN

    # Etapa 2: entra una persona en X=[-0.22, 0.22], Y=1.10 m, altura 1.6 m.
    occ_mask = clear_mask.copy()
    _paint_world_box_front(occ_mask, -0.22, 0.22, 1.10, 0.0, 1.60, T, K, D, CLASS_PERSON)
    for i in range(2):
        ok, _, obs, _ = extract_monocular_observation(
            stamp_ns=2_000_000_000 + i * 150_000_000,
            arrival_mono=11.0 + i * 0.15,
            mask=occ_mask,
            ray_table=ray_table,
            K=K,
            D=D,
            T_world_cam=T,
            cell_centers_xy=grid.cell_centers_xy,
            active_mask=grid.active_cells_mask(),
        )
        assert ok and obs is not None
        grid.update(obs)

    assert grid.state_counts()[STATE_PERSON_CONTACT] > 0
    assert grid.state_grid[row_behind, col_center] == STATE_OCCLUDED
    assert grid.state_grid[row_behind, col_side] == STATE_FREE
    assert grid.state_grid[row_never_seen, col_center] == STATE_UNKNOWN
    assert grid.floor_invalidated_total > 0

    # Etapa 3: la persona se retira y vuelve a verse suelo limpio.
    for i in range(3):
        ok, _, obs, _ = extract_monocular_observation(
            stamp_ns=3_000_000_000 + i * 150_000_000,
            arrival_mono=12.0 + i * 0.15,
            mask=clear_mask,
            ray_table=ray_table,
            K=K,
            D=D,
            T_world_cam=T,
            cell_centers_xy=grid.cell_centers_xy,
            active_mask=grid.active_cells_mask(),
        )
        assert ok and obs is not None
        grid.update(obs)

    assert grid.state_grid[row_behind, col_center] == STATE_FREE
    assert grid.state_counts()[STATE_PERSON_CONTACT] == 0
    assert grid.floor_recovered_total > 0


def test_multiview_disambiguation_clears_occlusion_behind_static_chair():
    K, D, w, h = _load_webcam_calib()
    ray_table = build_ray_table(K, D, w, h, sample_stride=2)
    grid = DynamicOccupancyGrid(width_m=6.0, height_m=6.0, resolution_m=0.05, origin_x=-3.0, origin_y=-2.0)

    floor_poly = np.array(
        [[-1.1, 0.6, 0.0], [1.1, 0.6, 0.0], [1.1, 2.4, 0.0], [-1.1, 2.4, 0.0]],
        dtype=np.float64,
    )
    T1 = _look_at_world_cam((0.0, -0.5, 1.35), (0.0, 1.45, 0.0))
    T2 = _look_at_world_cam((1.05, 0.85, 1.35), (0.0, 1.45, 0.0))

    # Primero se conoce el suelo despejado desde T1.
    m_clear = np.zeros((h, w), dtype=np.uint8)
    _paint_world_polygon(m_clear, floor_poly, T1, K, D, CLASS_FLOOR)
    for i in range(3):
        _, _, obs, _ = extract_monocular_observation(
            i, 1.0 + i * 0.1, m_clear, ray_table, K, D, T1, grid.cell_centers_xy, grid.active_cells_mask()
        )
        grid.update(obs)

    # Luego aparece una silla estática en X=[-0.20, 0.20], Y=1.15, altura 0.85 m vista desde T1.
    m_chair_t1 = m_clear.copy()
    _paint_world_box_front(m_chair_t1, -0.20, 0.20, 1.15, 0.0, 0.85, T1, K, D, CLASS_OBSTACLE)
    for i in range(2):
        _, _, obs, _ = extract_monocular_observation(
            10 + i, 2.0 + i * 0.1, m_chair_t1, ray_table, K, D, T1, grid.cell_centers_xy, grid.active_cells_mask()
        )
        grid.update(obs)

    row_behind = int(round((1.75 - grid.origin_y) / grid.resolution_m))
    col_behind = int(round((0.0 - grid.origin_x) / grid.resolution_m))
    assert grid.state_grid[row_behind, col_behind] == STATE_OCCLUDED
    assert grid.state_counts()[STATE_OBSTACLE_CONTACT] > 0

    # Vista lateral T2 ve el suelo detrás de la silla (y la base lateral en Y=1.15..1.25).
    m_chair_t2 = np.zeros((h, w), dtype=np.uint8)
    _paint_world_polygon(m_chair_t2, floor_poly, T2, K, D, CLASS_FLOOR)
    chair_side = np.array(
        [[0.20, 1.05, 0.0], [0.20, 1.25, 0.0], [0.20, 1.25, 0.85], [0.20, 1.05, 0.85]],
        dtype=np.float64,
    )
    _paint_world_polygon(m_chair_t2, chair_side, T2, K, D, CLASS_OBSTACLE)
    for i in range(3):
        _, _, obs, _ = extract_monocular_observation(
            20 + i, 3.0 + i * 0.1, m_chair_t2, ray_table, K, D, T2, grid.cell_centers_xy, grid.active_cells_mask()
        )
        grid.update(obs)

    assert grid.state_grid[row_behind, col_behind] == STATE_FREE
    assert grid.state_counts()[STATE_OBSTACLE_CONTACT] > 0


def test_single_frame_noise_immunity_and_unknown_degradation():
    grid = DynamicOccupancyGrid(width_m=2.0, height_m=2.0, resolution_m=0.1, origin_x=-1.0, origin_y=-1.0)
    pt_free = np.array([[0.05, 0.05, 0.0]], dtype=np.float32)

    for i in range(3):
        grid.update(OccupancyObservation(stamp_ns=i, arrival_mono=1.0 + i * 0.1, floor_points_xyz=pt_free))

    row = int(round((0.05 - grid.origin_y) / grid.resolution_m))
    col = int(round((0.05 - grid.origin_x) / grid.resolution_m))
    assert grid.state_grid[row, col] == STATE_FREE

    # 1 frame ruidoso de contacto de persona + oclusión no debe disparar falso positivo.
    occ_grid = np.zeros((grid.rows, grid.cols), dtype=np.uint8)
    occ_grid[row, col] = CLASS_PERSON
    grid.update(
        OccupancyObservation(
            stamp_ns=10,
            arrival_mono=2.0,
            person_contact_xyz=pt_free,
            occluded_class_grid=occ_grid,
        )
    )
    assert grid.state_grid[row, col] == STATE_FREE

    # Devolver a suelo y luego aplicar frames consecutivos de CLASS_UNKNOWN -> pasa a OCCLUDED, nunca a obstáculo.
    grid.update(OccupancyObservation(stamp_ns=11, arrival_mono=2.1, floor_points_xyz=pt_free))
    unk_mask = np.zeros((grid.rows, grid.cols), dtype=bool)
    unk_mask[row, col] = True
    for i in range(4):
        grid.update(OccupancyObservation(stamp_ns=20 + i, arrival_mono=3.0 + i * 0.1, visible_unknown_mask=unk_mask))

    assert grid.state_grid[row, col] == STATE_OCCLUDED
    assert grid.state_counts()[STATE_OBSTACLE_CONTACT] == 0


def test_person_ttl_expiry_never_auto_frees_cells():
    grid = DynamicOccupancyGrid(
        width_m=2.0,
        height_m=2.0,
        resolution_m=0.1,
        origin_x=-1.0,
        origin_y=-1.0,
        person_ttl_s=3.0,
    )
    pt_was_floor = np.array([[0.05, 0.05, 0.0]], dtype=np.float32)
    pt_never_floor = np.array([[0.35, 0.35, 0.0]], dtype=np.float32)

    # Primero confirmamos suelo en pt_was_floor.
    for i in range(3):
        grid.update(OccupancyObservation(stamp_ns=i, arrival_mono=1.0 + i * 0.1, floor_points_xyz=pt_was_floor))

    # Luego detectamos persona en ambos puntos.
    both = np.vstack([pt_was_floor, pt_never_floor])
    for i in range(2):
        grid.update(OccupancyObservation(stamp_ns=10 + i, arrival_mono=2.0 + i * 0.1, person_contact_xyz=both))

    r1, c1 = int(np.floor((0.05 - grid.origin_y) / 0.1)), int(np.floor((0.05 - grid.origin_x) / 0.1))
    r2, c2 = int(np.floor((0.35 - grid.origin_y) / 0.1)), int(np.floor((0.35 - grid.origin_x) / 0.1))
    assert grid.state_grid[r1, c1] == STATE_PERSON_CONTACT
    assert grid.state_grid[r2, c2] == STATE_PERSON_CONTACT

    # Al vencer TTL sin volver a ver suelo, jamás vuelve automáticamente a FREE.
    changed = grid.decay_dynamic_contacts(6.0)
    assert changed
    assert grid.state_grid[r1, c1] == STATE_OCCLUDED
    assert grid.state_grid[r2, c2] == STATE_UNKNOWN
    assert grid.person_expired_total == 2


def test_future_depth_hook_and_occupancy_grid_value_contract():
    grid = DynamicOccupancyGrid(width_m=2.0, height_m=2.0, resolution_m=0.1, origin_x=-1.0, origin_y=-1.0)

    depth_free = np.array([[0.05, 0.05, 0.0], [0.15, 0.05, 0.0]], dtype=np.float32)
    depth_occ = np.array([[0.25, 0.25, 0.6]], dtype=np.float32)
    wall_pt = np.array([[0.45, 0.45, 0.0]], dtype=np.float32)
    per_pt = np.array([[-0.25, 0.25, 0.0]], dtype=np.float32)

    for i in range(2):
        grid.update(
            OccupancyObservation(
                stamp_ns=i,
                arrival_mono=1.0 + i * 0.1,
                source="depth_semantic",
                wall_contact_xyz=wall_pt,
                person_contact_xyz=per_pt,
                depth_occupied_xyz=depth_occ,
                depth_free_xyz=depth_free,
            )
        )

    occ_vals = set(grid.to_occupancy_grid_data())
    assert occ_vals <= {-1, 0, 50, 90, 95, 100}
    assert {0, 90, 95, 100, -1} <= occ_vals


def test_occupancy_renderer_outputs_all_states_and_preserves_map_on_tracking_loss():
    K, D, w, h = _load_webcam_calib()
    T = _look_at_world_cam((0.0, -0.45, 1.35), (0.0, 1.35, 0.0))
    fwd_xy, yaw_deg = camera_forward_xy(T)
    fov = project_camera_fov_on_ground(K, D, w, h, T)

    grid = DynamicOccupancyGrid(width_m=6.0, height_m=6.0, resolution_m=0.05, origin_x=-3.0, origin_y=-2.0)
    grid.state_grid[65, 60] = STATE_FREE
    grid.last_floor_mask[65, 60] = True
    grid.state_grid[67, 60] = STATE_OCCLUDED
    grid.state_grid[69, 60] = STATE_OBSTACLE_CONTACT
    grid.state_grid[71, 60] = STATE_PERSON_CONTACT
    grid.state_grid[73, 60] = STATE_WALL_CONTACT
    grid.record_camera_position(0.0, -0.45)

    state_ok = OccupancyRenderState(
        tracking_valid=True,
        tracking_reason="ok",
        world_frame="marker_0",
        camera_xyz=(0.0, -0.45, 1.35),
        camera_forward_xy=fwd_xy,
        camera_yaw_deg=yaw_deg,
        fov_polygon_xy=fov,
        sync_mode="exact",
        sync_reason="ok",
        sync_error_ms=0.0,
        mask_lag_ms=130.0,
    )
    img_ok = render_occupancy_map_rgb(grid, state_ok, map_size_px=400)
    assert img_ok.dtype == np.uint8 and img_ok.shape[1] == 400 and img_ok.shape[2] == 3

    for bgr in (
        COLOR_UNKNOWN_BGR,
        COLOR_FREE_CURRENT_BGR,
        COLOR_OCCLUDED_BGR,
        COLOR_OBSTACLE_CONTACT_BGR,
        COLOR_PERSON_CONTACT_BGR,
        COLOR_WALL_CONTACT_BGR,
    ):
        rgb = np.array(bgr[::-1], dtype=np.uint8)
        assert np.any(np.all(img_ok == rgb, axis=-1))

    grid.clear_last_seen()
    state_lost = OccupancyRenderState(
        tracking_valid=False,
        tracking_reason="tracking_lost",
        world_frame="marker_0",
        camera_xyz=(0.0, -0.45, 1.35),
        camera_forward_xy=fwd_xy,
        camera_yaw_deg=yaw_deg,
        fov_polygon_xy=None,
        sync_mode="rejected",
        sync_reason="no_synced_pose",
        sync_error_ms=None,
        mask_lag_ms=None,
    )
    img_lost = render_occupancy_map_rgb(grid, state_lost, map_size_px=400)
    assert img_lost.shape == img_ok.shape
    assert grid.state_counts()[STATE_FREE] == 1

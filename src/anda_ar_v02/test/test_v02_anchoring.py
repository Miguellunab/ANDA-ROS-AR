"""Pruebas unitarias y de anclaje visual sintético para ANDA V0.2 (sin ArUco)."""

from __future__ import annotations

import math
from pathlib import Path

import cv2
import numpy as np
import yaml

from anda_ar_perception.taxonomy import (
    CLASS_FLOOR,
    CLASS_OBSTACLE,
    CLASS_PERSON,
    CLASS_UNKNOWN,
    CLASS_WALL,
)
from anda_ar_v02.adaptive_planner import AdaptiveLinePlanner, PlannerConfig
from anda_ar_v02.floor_memory import CELL_BLOCKED, CELL_SAFE_FLOOR, FloorMemoryGrid
from anda_ar_v02.floor_tracker import FloorTracker
from anda_ar_v02.ground_geometry import (
    HomographyHistory,
    InitialCalibration,
    build_initial_homography,
    estimate_camera_ground_pose,
    estimate_initial_pitch_deg,
    extract_camera_angles_deg,
    map_norm_to_ground,
    project_ground_points_to_px,
    project_homography_to_se3,
    refine_planar_pose_se3,
    regularize_homography_height,
    regularize_homography_roll,
    undistort_points_norm,
    warp_mask_between_frames,
)
from anda_ar_v02.v02_renderer import (
    build_safe_render_mask,
    compose_v02_debug_view_rgb,
    render_memory_map_bgr,
    render_tracking_debug_bgr,
    render_v02_augmented_frame,
)


def _load_real_calibration():
    calib_path = Path(__file__).resolve().parents[3] / "calibration" / "webcam.yaml"
    data = yaml.safe_load(calib_path.read_text(encoding="utf-8"))
    K = np.asarray(data["camera_matrix"]["data"], dtype=np.float64).reshape(3, 3)
    D = np.asarray(data["distortion_coefficients"]["data"], dtype=np.float64)
    w = int(data["image_width"])
    h = int(data["image_height"])
    return K, D, w, h


def _make_floor_texture(tex_size: int = 1200) -> np.ndarray:
    rng = np.random.default_rng(42)
    tex = np.full((tex_size, tex_size, 3), 145, dtype=np.uint8)
    # Baldosas con variación tonal y vetas de alto contraste para LK y ORB
    tile = 80
    for r in range(0, tex_size, tile):
        for c in range(0, tex_size, tile):
            shade = int(rng.integers(105, 195))
            tex[r : r + tile - 3, c : c + tile - 3] = (shade, shade - 4, shade - 8)
            cv2.circle(tex, (c + tile // 2, r + tile // 2), 6, (int(rng.integers(50, 90)),) * 3, -1)
    noise = rng.integers(-24, 25, size=tex.shape, dtype=np.int16)
    tex = np.clip(tex.astype(np.int16) + noise, 0, 255).astype(np.uint8)
    for _ in range(180):
        x = int(rng.integers(20, tex_size - 20))
        y = int(rng.integers(20, tex_size - 20))
        rad = int(rng.integers(4, 14))
        col = int(rng.integers(35, 225))
        cv2.rectangle(tex, (x, y), (x + rad, y + rad), (col, col, col), -1)
    return tex


def _pose_homography(
    cam_xyz: np.ndarray,
    yaw_deg: float,
    pitch_deg: float,
    roll_deg: float = 0.0,
) -> tuple[np.ndarray, np.ndarray]:
    """Construye H_g2n exacta para una cámara en (x, y, z) con yaw/pitch/roll en marco suelo G."""
    # R_world_base desde H_initial (yaw=0 apunta hacia +Y_g)
    H0, _ = build_initial_homography(1.0, pitch_deg, roll_deg)
    # H0 tiene R_cg con t_cg = -R_cg @ [0,0,1]
    r3 = np.cross(H0[:, 0], H0[:, 1])
    R_pitch_roll = np.column_stack([H0[:, 0], H0[:, 1], r3])

    yr = math.radians(yaw_deg)
    cy, sy = math.cos(yr), math.sin(yr)
    # Yaw en el suelo G alrededor de +Z_g (yaw=0 -> +Y_g)
    R_yaw_g = np.array(
        [
            [cy, sy, 0.0],
            [-sy, cy, 0.0],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    R_cg = R_pitch_roll @ R_yaw_g
    t_cg = -R_cg @ np.asarray(cam_xyz, dtype=np.float64).reshape(3)
    H_g2n = np.column_stack([R_cg[:, 0], R_cg[:, 1], t_cg])
    H_n2g = np.linalg.inv(H_g2n)
    return H_g2n, H_n2g


def _render_synthetic_floor_frame(
    tex: np.ndarray,
    H_n2g: np.ndarray,
    K: np.ndarray,
    D: np.ndarray,
    w: int,
    h: int,
    px_per_m: float = 150.0,
) -> np.ndarray:
    us, vs = np.meshgrid(np.arange(w, dtype=np.float64), np.arange(h, dtype=np.float64))
    pts_px = np.column_stack([us.ravel(), vs.ravel()])
    pts_norm = undistort_points_norm(pts_px, K, D)
    g_xy, ok = map_norm_to_ground(pts_norm, H_n2g)

    half = tex.shape[0] * 0.5
    map_x = np.full((h, w), -1.0, dtype=np.float32)
    map_y = np.full((h, w), -1.0, dtype=np.float32)
    gx = (g_xy[:, 0] * px_per_m + half).reshape(h, w)
    gy = (g_xy[:, 1] * px_per_m + half * 0.3).reshape(h, w)
    ok_2d = ok.reshape(h, w)
    map_x[ok_2d] = gx[ok_2d].astype(np.float32)
    map_y[ok_2d] = gy[ok_2d].astype(np.float32)
    return cv2.remap(tex, map_x, map_y, interpolation=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)


def test_initial_calibration_geometry_and_pose_recovery():
    H_g2n, H_n2g = build_initial_homography(height_m=1.20, pitch_deg=30.0, roll_deg=0.0)
    cam_xy, cam_h, fwd_xy, yaw_deg = estimate_camera_ground_pose(H_g2n, H_n2g)
    assert np.allclose(cam_xy, [0.0, 0.0], atol=1e-5)
    assert abs(cam_h - 1.20) < 1e-4
    assert np.allclose(fwd_xy, [0.0, 1.0], atol=1e-4)
    assert abs(yaw_deg - 90.0) < 0.1

    # El centro óptico (0, 0) normalizado debe intersectar el suelo en Y = h / tan(30°)
    g_center, ok = map_norm_to_ground(np.array([[0.0, 0.0]]), H_n2g)
    assert bool(ok[0])
    assert abs(g_center[0, 0]) < 1e-6
    assert abs(g_center[0, 1] - (1.20 / math.tan(math.radians(30.0)))) < 1e-4


def test_synthetic_visual_anchoring_and_relocalization():
    K, D, w, h = _load_real_calibration()
    tex = _make_floor_texture(1400)
    tracker = FloorTracker(
        calibration=InitialCalibration(camera_height_m=1.20, camera_pitch_deg=30.0, camera_roll_deg=0.0),
        max_features=180,
        min_inliers=12,
    )
    full_floor_mask = np.full((h, w), CLASS_FLOOR, dtype=np.uint8)

    # Puntos físicos de prueba anclados en el suelo
    test_ground_pts = np.array(
        [
            [-0.35, 1.4],
            [0.35, 1.4],
            [0.0, 2.0],
            [-0.30, 2.5],
            [0.30, 2.5],
        ],
        dtype=np.float64,
    )

    # Trayectoria suave de 25 fotogramas: avance + desplazamiento lateral + giro yaw + cambio leve de pitch
    max_err_px = 0.0
    t0 = 10.0
    for i in range(25):
        frac = i / 24.0
        cam_xyz = np.array([0.24 * frac, 0.60 * frac, 1.20], dtype=np.float64)
        yaw = 14.0 * frac
        pitch = 30.0 + 4.0 * frac
        H_true_g2n, H_true_n2g = _pose_homography(cam_xyz, yaw, pitch)
        frame = _render_synthetic_floor_frame(tex, H_true_n2g, K, D, w, h)
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        snap = tracker.process_frame(
            gray,
            K,
            D,
            now_s=t0 + i * 0.033,
            semantic_mask_for_seed=full_floor_mask if i % 5 == 0 else None,
            warped_mask_for_filter=full_floor_mask if i > 0 else None,
        )
        assert snap.valid, f"Frame {i} falló tracking: {snap.reason}"
        assert snap.H_g2n is not None

        uv_true, ok_t = project_ground_points_to_px(test_ground_pts, H_true_g2n, K, D)
        uv_est, ok_e = project_ground_points_to_px(test_ground_pts, snap.H_g2n, K, D)
        assert np.all(ok_t & ok_e)
        err = float(np.mean(np.linalg.norm(uv_true - uv_est, axis=1)))
        max_err_px = max(max_err_px, err)

    assert max_err_px < 3.0, f"Error de anclaje demasiado alto: {max_err_px:.2f} px"

    # Pérdida inmediata por oclusión (imagen negra) -> líneas deben ocultarse
    black = np.zeros((h, w), dtype=np.uint8)
    lost_snap = tracker.process_frame(black, K, D, now_s=t0 + 1.0, semantic_mask_for_seed=None)
    assert not lost_snap.valid
    assert lost_snap.state == "LOST"

    # Regreso a una vista previamente visitada -> relocalización ORB conservando mundo
    _, H_ret_n2g = _pose_homography(np.array([0.05, 0.12, 1.20]), yaw_deg=3.0, pitch_deg=31.0)
    H_ret_true, _ = _pose_homography(np.array([0.05, 0.12, 1.20]), yaw_deg=3.0, pitch_deg=31.0)
    ret_frame = _render_synthetic_floor_frame(tex, H_ret_n2g, K, D, w, h)
    reloc_snap = tracker.process_frame(
        cv2.cvtColor(ret_frame, cv2.COLOR_BGR2GRAY),
        K,
        D,
        now_s=t0 + 1.15,
        semantic_mask_for_seed=full_floor_mask,
    )
    assert reloc_snap.valid
    assert reloc_snap.state == "RELOCALIZED"
    assert not reloc_snap.reset_world
    uv_true, _ = project_ground_points_to_px(test_ground_pts, H_ret_true, K, D)
    uv_est, _ = project_ground_points_to_px(test_ground_pts, reloc_snap.H_g2n, K, D)
    assert float(np.mean(np.linalg.norm(uv_true - uv_est, axis=1))) < 4.5


def test_memory_sync_adaptive_sizing_and_strict_mask_clipping():
    K, D, w, h = _load_real_calibration()
    H_g2n, H_n2g = build_initial_homography(1.20, 30.0)

    # Sincronización temporal de homografías con retraso de 150 ms
    hist = HomographyHistory(max_entries=30)
    for k in range(10):
        hist.add(stamp_ns=(k + 1) * 33_000_000, mono_s=1.0 + k * 0.033, H_g2n=H_g2n, H_n2g=H_n2g)
    assert hist.lookup(target_stamp_ns=5 * 33_000_000 + 8_000_000, max_diff_ms=40.0) is not None
    assert hist.lookup(target_stamp_ns=500_000_000, max_diff_ms=40.0) is None

    memory = FloorMemoryGrid()
    # Escenario A: pasillo estrecho (~0.50 m libre entre paredes/muebles)
    mask_narrow = np.full((h, w), CLASS_WALL, dtype=np.uint8)
    mask_narrow[180:h, 240:400] = CLASS_FLOOR
    # Persona invadiendo parte media
    mask_narrow[270:350, 295:345] = CLASS_PERSON
    # Zona desconocida abajo izquierda
    mask_narrow[380:h, 0:180] = CLASS_UNKNOWN

    for step in range(2):
        memory.update_from_semantic_mask(mask_narrow, H_g2n, K, D, now_s=1.0 + step * 0.15, floor_erode_px=4, obstacle_dilate_px=3)

    summ = memory.summary()
    assert summ["free_cells"] > 0
    assert summ["blocked_cells"] > 0

    planner = AdaptiveLinePlanner(
        PlannerConfig(
            target_length_m=0.80,
            min_length_m=0.25,
            max_length_m=1.10,
            target_thickness_cm=4.0,
            min_thickness_cm=3.0,
            max_thickness_cm=5.0,
            spacing_m=0.60,
            max_lines=6,
            fade_in_ms=0.0,
            adaptive_sizing=True,
        )
    )
    lines = planner.update(np.array([0.0, 0.0]), np.array([0.0, 1.0]), memory, now_s=1.5, structure_update=True)
    assert len(lines) >= 1
    for ln in lines:
        # En pasillo estrecho debe acortarse (< 0.80 m) y ajustar grosor entre 3 y 5 cm
        assert 0.25 <= ln.length_m < 0.80
        assert 0.03 <= ln.thickness_m <= 0.05

    # Verificar que en frames intermedios sin recalcular estructura se preservan los IDs
    ids_before = [ln.line_id for ln in lines]
    lines_fast = planner.update(np.array([0.0, 0.0]), np.array([0.0, 1.0]), memory, now_s=1.533, structure_update=False)
    assert [ln.line_id for ln in lines_fast] == ids_before

    # Verificar que el render con safe_render_mask dibuja 0 píxeles sobre pared/persona/desconocido
    warped_m, warped_fov = warp_mask_between_frames(mask_narrow, H_g2n, H_n2g, K, w, h)
    safe_mask = build_safe_render_mask(warped_m, warped_fov, floor_erode_px=4, obstacle_dilate_px=4, strict_mask_clip=True)

    bg_black = np.zeros((h, w, 3), dtype=np.uint8)
    aug, vis_cnt = render_v02_augmented_frame(
        bg_black,
        lines,
        tracking_valid=True,
        H_g2n=H_g2n,
        K=K,
        D=D,
        safe_render_mask=safe_mask,
        color_bgr=(40, 220, 40),
        opacity=0.8,
        mirror=False,
        show_hud=False,
    )
    assert vis_cnt >= 1
    drawn_px = np.any(aug > 0, axis=2)
    forbidden = (mask_narrow == CLASS_WALL) | (mask_narrow == CLASS_PERSON) | (mask_narrow == CLASS_UNKNOWN)
    assert int(np.count_nonzero(drawn_px & forbidden)) == 0

    # Modo espejo: flipped horizontalmente sin HUD corrupto
    aug_mirror, _ = render_v02_augmented_frame(
        bg_black,
        lines,
        tracking_valid=True,
        H_g2n=H_g2n,
        K=K,
        D=D,
        safe_render_mask=safe_mask,
        mirror=True,
        show_hud=True,
    )
    assert aug_mirror.shape == (h, w, 3)

    # Debug views no fallan y devuelven tamaños esperados
    trk_dbg = render_tracking_debug_bgr(bg_black, None, safe_mask)
    map_dbg = render_memory_map_bgr(memory, lines, np.array([0.0, 0.0]), np.array([0.0, 1.0]), True, "active")
    mosaic = compose_v02_debug_view_rgb(bg_black, trk_dbg, map_dbg, [("Estado: active", (90, 240, 90))])
    assert mosaic.shape == (720, 960, 3)


def test_memory_recenter_and_obstacle_override():
    K, D, w, h = _load_real_calibration()
    H_g2n, _ = build_initial_homography(1.20, 30.0)
    memory = FloorMemoryGrid(resolution_m=0.05, size_cells=80, origin_x=-2.0, origin_y=-1.0)

    mask_floor = np.full((h, w), CLASS_FLOOR, dtype=np.uint8)
    for k in range(3):
        memory.update_from_semantic_mask(mask_floor, H_g2n, K, D, now_s=1.0 + k * 0.1)

    probe = np.array([[0.0, 1.8]], dtype=np.float64)
    assert int(memory.classify_cells_xy(probe)[0]) == CELL_SAFE_FLOOR

    # Aparece un obstáculo en la imagen -> debe bloquear el punto en memoria
    mask_obs = mask_floor.copy()
    mask_obs[220:320, 260:380] = CLASS_OBSTACLE
    for k in range(2):
        memory.update_from_semantic_mask(mask_obs, H_g2n, K, D, now_s=2.0 + k * 0.1)
    assert int(memory.classify_cells_xy(probe)[0]) == CELL_BLOCKED

    # Recentrando al borde debe preservar celdas bloqueadas en coordenadas del mundo
    shifted = memory.maybe_recenter(np.array([1.5, 2.5]), margin_m=1.5)
    assert shifted
    assert int(memory.classify_cells_xy(probe)[0]) == CELL_BLOCKED


def test_adaptive_wide_corridor_central_obstacle_and_continuous_turn():
    K, D, w, h = _load_real_calibration()
    H_g2n, H_n2g = build_initial_homography(1.20, 30.0)

    # 1. Espacio amplio: longitud debe expandirse > target_length_m (0.72 m) hasta max_length_m
    mem_wide = FloorMemoryGrid()
    mask_wide = np.full((h, w), CLASS_FLOOR, dtype=np.uint8)
    mem_wide.update_from_semantic_mask(mask_wide, H_g2n, K, D, now_s=1.0, floor_erode_px=2, obstacle_dilate_px=2)

    planner_wide = AdaptiveLinePlanner(PlannerConfig(fade_in_ms=0.0, fade_out_ms=0.0))
    lines_wide = planner_wide.update(np.array([0.0, 0.0]), np.array([0.0, 1.0]), mem_wide, now_s=1.0, structure_update=True)
    assert len(lines_wide) >= 2
    assert any(ln.length_m > 0.78 for ln in lines_wide)

    # 2. Giro continuo suave: no debe reiniciar infinitamente el temporizador
    fwd_turn_1 = np.array([math.sin(math.radians(20.0)), math.cos(math.radians(20.0))])
    fwd_turn_2 = np.array([math.sin(math.radians(30.0)), math.cos(math.radians(30.0))])
    fwd_turn_3 = np.array([math.sin(math.radians(40.0)), math.cos(math.radians(40.0))])
    planner_wide.update(np.array([0.0, 0.0]), fwd_turn_1, mem_wide, now_s=1.10, structure_update=True)
    assert planner_wide.has_pending_heading
    planner_wide.update(np.array([0.0, 0.0]), fwd_turn_2, mem_wide, now_s=1.25, structure_update=True)
    lines_turned = planner_wide.update(np.array([0.0, 0.0]), fwd_turn_3, mem_wide, now_s=1.40, structure_update=True)
    assert not planner_wide.has_pending_heading
    assert len(lines_turned) >= 1

    # 3. Obstáculo central: debe evitarlo desplazando las líneas al corredor lateral libre
    mem_obs = FloorMemoryGrid()
    mask_center_obs = np.full((h, w), CLASS_FLOOR, dtype=np.uint8)
    mask_center_obs[220:380, 270:370] = CLASS_OBSTACLE
    mem_obs.update_from_semantic_mask(mask_center_obs, H_g2n, K, D, now_s=2.0, floor_erode_px=3, obstacle_dilate_px=4)

    planner_obs = AdaptiveLinePlanner(PlannerConfig(fade_in_ms=0.0, fade_out_ms=0.0))
    lines_obs = planner_obs.update(np.array([0.0, 0.0]), np.array([0.0, 1.0]), mem_obs, now_s=2.0, structure_update=True)
    assert len(lines_obs) >= 1
    safe_mask = build_safe_render_mask(mask_center_obs, None, floor_erode_px=3, obstacle_dilate_px=4, unknown_dilate_px=2)
    aug, vis_cnt = render_v02_augmented_frame(
        np.zeros((h, w, 3), dtype=np.uint8),
        lines_obs,
        tracking_valid=True,
        H_g2n=H_g2n,
        K=K,
        D=D,
        safe_render_mask=safe_mask,
        show_hud=False,
    )
    assert vis_cnt >= 1
    drawn = np.any(aug > 0, axis=2)
    assert int(np.count_nonzero(drawn & (mask_center_obs == CLASS_OBSTACLE))) == 0

    for invalid_mask in (None, safe_mask[:-1], safe_mask[..., None]):
        aug, vis_cnt = render_v02_augmented_frame(
            np.zeros((h, w, 3), dtype=np.uint8),
            lines_obs,
            tracking_valid=True,
            H_g2n=H_g2n,
            K=K,
            D=D,
            safe_render_mask=invalid_mask,
            show_hud=False,
        )
        assert vis_cnt == 0
        assert not np.any(aug)

    # 4. Invalidación rápida de región desconocida
    probe_unk = np.array([[0.0, 1.5]], dtype=np.float64)
    mask_unk = np.full((h, w), CLASS_UNKNOWN, dtype=np.uint8)
    mem_wide.update_from_semantic_mask(mask_unk, H_g2n, K, D, now_s=3.0)
    assert int(mem_wide.classify_cells_xy(probe_unk)[0]) != CLASS_FLOOR


def test_se3_projection_refinement_and_auto_pitch():
    K, D, w, h = _load_real_calibration()
    H_true, _ = _pose_homography(np.array([0.12, -0.35, 1.15]), yaw_deg=-18.0, pitch_deg=22.0, roll_deg=6.0)
    pitch_d, roll_d, height_m = extract_camera_angles_deg(H_true)
    assert abs(pitch_d - 22.0) < 0.2
    assert abs(roll_d - 6.0) < 0.2
    assert abs(height_m - 1.15) < 1e-3

    # Perturbar con cizalla y escala no rígida; project_homography_to_se3 + refine_planar_pose_se3 debe recuperar SE(3)
    H_noisy = H_true.copy()
    H_noisy[:, 0] *= 1.08
    H_noisy[:, 1] += 0.09 * H_noisy[:, 0]
    proj = project_homography_to_se3(H_noisy)
    assert proj is not None
    H_se3, R_se3, _ = proj
    assert abs(float(np.linalg.det(R_se3)) - 1.0) < 1e-6
    assert abs(float(np.dot(H_se3[:, 0], H_se3[:, 1]))) < 1e-6

    g_pts = np.array([[-0.6, 1.2], [0.6, 1.2], [-0.8, 2.6], [0.8, 2.6], [0.0, 1.9], [0.3, 3.2]], dtype=np.float64)
    uv_gt, ok_gt = project_ground_points_to_px(g_pts, H_true, K, D)
    assert np.all(ok_gt)
    refined = refine_planar_pose_se3(g_pts, uv_gt, K, D, H_se3)
    assert refined is not None
    H_ref, R_ref, _ = refined
    assert abs(float(np.linalg.det(R_ref)) - 1.0) < 1e-6
    uv_ref, ok_ref = project_ground_points_to_px(g_pts, H_ref, K, D)
    assert np.all(ok_ref)
    assert float(np.mean(np.linalg.norm(uv_ref - uv_gt, axis=1))) < 0.2

    # Estimación automática de pitch desde máscara de suelo con horizonte visible
    mask_low_pitch = np.full((h, w), CLASS_WALL, dtype=np.uint8)
    mask_low_pitch[int(0.55 * h) :, :] = CLASS_FLOOR
    p_low = estimate_initial_pitch_deg(mask_low_pitch, K, default_pitch_deg=30.0)
    assert 7.0 <= p_low < 22.0

    # Interpolación temporal en HomographyHistory dentro de ventana
    H_a, _ = build_initial_homography(1.20, 20.0, 0.0)
    H_b, _ = build_initial_homography(1.20, 30.0, 0.0)
    hist = HomographyHistory(max_entries=10)
    hist.add(100_000_000, 1.0, H_a, np.linalg.inv(H_a))
    hist.add(200_000_000, 1.1, H_b, np.linalg.inv(H_b))
    mid = hist.lookup(150_000_000, max_diff_ms=150.0)
    assert mid is not None
    p_mid, _, _ = extract_camera_angles_deg(mid[1])
    assert 23.0 <= p_mid <= 27.0


def test_ground_trajectory_corridor_parallelism_and_blocking():
    K, D, w, h = _load_real_calibration()
    H_g2n, _ = build_initial_homography(1.20, 22.0)

    # 1. Corredor con obstáculo lateral derecho (como la caja en el diagrama objetivo)
    mem_side = FloorMemoryGrid()
    mask_side = np.full((h, w), CLASS_FLOOR, dtype=np.uint8)
    # Obstáculo a la derecha en profundidad media
    mask_side[230:330, 360:w] = CLASS_OBSTACLE
    mem_side.update_from_semantic_mask(mask_side, H_g2n, K, D, now_s=1.0, floor_erode_px=2, obstacle_dilate_px=2)

    planner = AdaptiveLinePlanner(PlannerConfig(fade_in_ms=0.0, fade_out_ms=0.0, spacing_m=0.60, max_lines=6))
    lines = planner.update(np.array([0.0, 0.0]), np.array([0.0, 1.0]), mem_side, now_s=1.0, structure_update=True)
    assert len(lines) >= 2

    # Todas las líneas activas deben ser estrictamente paralelas
    ref_t = lines[0].tangent_xy
    for ln in lines:
        assert abs(float(np.dot(ln.tangent_xy, ref_t))) > 0.9999
        # Fase longitudinal exacta múltiplo de spacing_m
        assert abs(float(ln.center_xy[1]) - ln.row_index * 0.60) < 1e-6

    # Al avanzar 0.25 m hacia adelante, las líneas existentes conservan su line_id y su Y_g exacto
    ids_y0 = {ln.line_id: float(ln.center_xy[1]) for ln in lines}
    lines_fwd = planner.update(np.array([0.0, 0.25]), np.array([0.0, 1.0]), mem_side, now_s=1.2, structure_update=True)
    for ln in lines_fwd:
        if ln.line_id in ids_y0:
            assert abs(float(ln.center_xy[1]) - ids_y0[ln.line_id]) < 1e-6

    # 2. Obstáculo transversal bloqueando completamente el pasillo -> NO debe saltar líneas detrás
    mem_block = FloorMemoryGrid()
    mask_block = np.full((h, w), CLASS_FLOOR, dtype=np.uint8)
    # Pared/mesa atravesando todo el pasillo entre 1.8 m y 2.6 m (filas de imagen 270..340)
    mask_block[270:340, :] = CLASS_OBSTACLE
    mem_block.update_from_semantic_mask(mask_block, H_g2n, K, D, now_s=2.0, floor_erode_px=2, obstacle_dilate_px=3)

    planner_blk = AdaptiveLinePlanner(PlannerConfig(fade_in_ms=0.0, fade_out_ms=0.0, spacing_m=0.50, max_lines=6))
    lines_blk = planner_blk.update(np.array([0.0, 0.0]), np.array([0.0, 1.0]), mem_block, now_s=2.0, structure_update=True)
    assert len(lines_blk) >= 1
    # Ninguna línea puede aparecer más allá del obstáculo transversal (~2.3 m)
    assert all(float(ln.center_xy[1]) < 2.25 for ln in lines_blk)

    # 3. Estadísticas de descarte y anti-astillas en render
    discard_stats = {}
    safe_mask = build_safe_render_mask(mask_block, None, floor_erode_px=2, obstacle_dilate_px=3, unknown_dilate_px=1)
    aug, vis_cnt = render_v02_augmented_frame(
        np.zeros((h, w, 3), dtype=np.uint8),
        lines_blk,
        tracking_valid=True,
        H_g2n=H_g2n,
        K=K,
        D=D,
        safe_render_mask=safe_mask,
        show_hud=False,
        discard_stats=discard_stats,
    )
    assert vis_cnt >= 1
    assert set(discard_stats.keys()) == {"discarded_frustum", "discarded_mask_clip", "discarded_small_area"}
    assert int(np.count_nonzero(np.any(aug > 0, axis=2) & (mask_block == CLASS_OBSTACLE))) == 0


def test_height_drift_regularization():
    H_in_range, _ = build_initial_homography(height_m=1.15, pitch_deg=26.0, roll_deg=0.0)
    assert regularize_homography_height(H_in_range, ref_height_m=1.20) is None

    H_collapsed, _ = build_initial_homography(height_m=0.60, pitch_deg=26.0, roll_deg=0.0)
    H_reg = regularize_homography_height(H_collapsed, ref_height_m=1.20)
    assert H_reg is not None
    _, _, _, _ = estimate_camera_ground_pose(H_reg)
    _, _, h_reg = extract_camera_angles_deg(H_reg)
    assert 0.65 < h_reg < 1.15


def test_corridor_persistence_and_lateral_hysteresis():
    memory = FloorMemoryGrid(resolution_m=0.05, size_cells=160, origin_x=-4.0, origin_y=-1.0)
    gx = memory._grid_xy[..., 0]
    gy = memory._grid_xy[..., 1]

    # Andén derecho en x in [-0.30, 0.35], bordillo bloqueado en [-0.55, -0.35], carretera en [-1.80, -0.60]
    sidewalk = (gx >= -0.30) & (gx <= 0.35) & (gy >= 0.0) & (gy <= 5.0)
    curb = (gx >= -0.55) & (gx < -0.30) & (gy >= 0.0) & (gy <= 5.0)
    road = (gx >= -1.80) & (gx < -0.55) & (gy >= 0.0) & (gy <= 5.0)

    memory.floor_score[sidewalk] = 0.90
    memory.floor_score[road] = 0.95
    memory.blocked_score[curb] = 0.90

    planner = AdaptiveLinePlanner(PlannerConfig(fade_in_ms=0.0, fade_out_ms=0.0))
    lines_sw = planner.update(np.array([0.0, 0.0]), np.array([0.0, 1.0]), memory, now_s=1.0, structure_update=True)
    assert len(lines_sw) >= 2
    assert all(-0.35 <= float(ln.center_xy[0]) <= 0.40 for ln in lines_sw)

    # Aparece obstáculo bloqueando el andén -> debe ocultar líneas y NO saltar a la carretera
    sw_blocked = (gx >= -0.35) & (gx <= 0.40) & (gy >= 0.25) & (gy <= 3.50)
    memory.blocked_score[sw_blocked] = 0.95
    memory.floor_score[sw_blocked] = 0.0

    lines_blocked = planner.update(np.array([0.0, 0.15]), np.array([0.0, 1.0]), memory, now_s=1.2, structure_update=True)
    assert lines_blocked == []


def test_initial_transversal_orientation_and_glance_stability():
    memory = FloorMemoryGrid(resolution_m=0.05, size_cells=160, origin_x=-4.0, origin_y=-1.0)
    gx = memory._grid_xy[..., 0]
    gy = memory._grid_xy[..., 1]
    corridor_area = (gx >= -1.2) & (gx <= 1.2) & (gy >= -0.2) & (gy <= 5.5)
    memory.floor_score[corridor_area] = 0.95

    planner = AdaptiveLinePlanner(PlannerConfig(fade_in_ms=0.0, fade_out_ms=0.0))
    # Caminata recta hacia +Y
    lines_0 = planner.update(np.array([0.0, 0.0]), np.array([0.0, 1.0]), memory, now_s=1.0, structure_update=True)
    assert len(lines_0) >= 2
    # La primera línea debe ser transversal a la dirección de marcha (+Y -> normal=[0,1], tangent=[1,0])
    assert abs(float(np.dot(lines_0[0].normal_xy, np.array([0.0, 1.0])))) > 0.999
    traj_id_0 = planner.active_trajectory_id
    centers_0 = {ln.line_id: ln.center_xy.copy() for ln in lines_0}

    # Avance con giro breve de cabeza de 14° (dentro de deadzone) -> no resbalan ni cambian de orientación
    glance_fwd = np.array([math.sin(math.radians(14.0)), math.cos(math.radians(14.0))])
    lines_1 = planner.update(np.array([0.0, 0.20]), glance_fwd, memory, now_s=1.2, structure_update=True)
    assert planner.active_trajectory_id == traj_id_0
    assert len(lines_1) >= 2
    for ln in lines_1:
        if ln.line_id in centers_0:
            assert np.allclose(ln.center_xy, centers_0[ln.line_id], atol=0.04)


def test_open_space_drift_feet_clearance_and_frustum_quota():
    # 1. Espacio abierto sin límites laterales y deriva lateral > 0.6 m (sin falso is_jump)
    mem = FloorMemoryGrid(resolution_m=0.05, size_cells=160, origin_x=-4.0, origin_y=-1.0)
    gx = mem._grid_xy[..., 0]
    gy = mem._grid_xy[..., 1]
    open_area = (gx >= -2.5) & (gx <= 2.5) & (gy >= -0.2) & (gy <= 5.5)
    mem.floor_score[open_area] = 0.95

    planner = AdaptiveLinePlanner(PlannerConfig(fade_in_ms=0.0, fade_out_ms=0.0, max_lines=6))
    l0 = planner.update(np.array([0.0, 0.0]), np.array([0.0, 1.0]), mem, now_s=1.0, structure_update=True)
    assert len(l0) >= 4
    # Desplazamiento lateral amplio en espacio abierto continuo (> 0.65 m)
    l1 = planner.update(np.array([0.75, 0.40]), np.array([0.0, 1.0]), mem, now_s=1.3, structure_update=True)
    assert len(l1) >= 4
    assert abs(float(l1[0].center_xy[0]) - 0.75) < 0.45

    # 2. Zona inmediata de pies bloqueada (0.20..0.48 m) no debe impedir líneas delanteras
    mem_feet = FloorMemoryGrid(resolution_m=0.05, size_cells=160, origin_x=-4.0, origin_y=-1.0)
    gx_f = mem_feet._grid_xy[..., 0]
    gy_f = mem_feet._grid_xy[..., 1]
    mem_feet.floor_score[(gx_f >= -1.5) & (gx_f <= 1.5) & (gy_f >= 0.50) & (gy_f <= 4.5)] = 0.95
    mem_feet.blocked_score[(gx_f >= -0.25) & (gx_f <= 0.25) & (gy_f >= 0.15) & (gy_f <= 0.48)] = 0.95
    p_feet = AdaptiveLinePlanner(PlannerConfig(fade_in_ms=0.0, fade_out_ms=0.0, max_lines=6))
    l_feet = p_feet.update(np.array([0.0, 0.0]), np.array([0.0, 1.0]), mem_feet, now_s=1.0, structure_update=True)
    assert len(l_feet) >= 4

    # 3. Cuota max_lines respetando visibilidad en frustum (filas fuera de vista no consumen max_lines)
    l_vis = p_feet.update(
        np.array([0.0, 0.0]),
        np.array([0.0, 1.0]),
        mem_feet,
        now_s=1.2,
        structure_update=True,
        row_visible_fn=lambda c_xy, _t, _hl, _hr: float(c_xy[1]) >= 2.1,
    )
    assert len(l_vis) >= 3
    assert all(float(ln.center_xy[1]) >= 2.1 for ln in l_vis)


def test_portrait_pitch_and_tracker_se3_rescue():
    K_port = np.array([[490.0, 0.0, 179.5], [0.0, 490.0, 319.5], [0.0, 0.0, 1.0]], dtype=np.float64)
    D_zero = np.zeros(5, dtype=np.float64)
    mask_port = np.full((640, 360), CLASS_WALL, dtype=np.uint8)
    mask_port[40:630, 20:340] = CLASS_FLOOR
    p_est = estimate_initial_pitch_deg(mask_port, K_port, default_pitch_deg=30.0)
    assert 40.0 <= p_est <= 54.0

    # Vertical mirando al frente (sin pies abajo, horizonte en mitad del frame) no debe forzar 44°
    mask_port_fwd = np.full((640, 360), CLASS_WALL, dtype=np.uint8)
    mask_port_fwd[360:, :] = CLASS_FLOOR
    p_fwd = estimate_initial_pitch_deg(mask_port_fwd, K_port, default_pitch_deg=30.0)
    assert 8.0 <= p_fwd <= 20.0

    # El rescate SE(3) debe corregir cizalla moderada en _estimate_and_validate_homography
    H_true, _ = _pose_homography(np.array([0.0, 0.0, 1.25]), yaw_deg=0.0, pitch_deg=46.0)
    g_pts = np.array([[-0.3, 0.8], [0.3, 0.8], [-0.4, 1.6], [0.4, 1.6], [-0.2, 2.4], [0.2, 2.4], [0.0, 1.2], [0.0, 2.0]], dtype=np.float64)
    uv_pts, ok = project_ground_points_to_px(g_pts, H_true, K_port, D_zero)
    assert np.all(ok)
    tracker = FloorTracker(calibration=InitialCalibration(1.25, 46.0, 0.0), min_inliers=8)
    ok_h, reason, H_out, H_inv, _, err = tracker._estimate_and_validate_homography(
        g_pts, uv_pts, K_port, D_zero, min_inliers_req=8, H_prev=H_true,
    )
    assert ok_h and H_out is not None and H_inv is not None
    assert err < 2.0


def test_turn_realigns_after_empty_candidate_tick():
    mem = FloorMemoryGrid(resolution_m=0.05, size_cells=160, origin_x=-4.0, origin_y=-1.0)
    gx = mem._grid_xy[..., 0]
    gy = mem._grid_xy[..., 1]
    # Suelo inicial hacia +Y
    mem.floor_score[(gx >= -1.0) & (gx <= 1.0) & (gy >= 0.0) & (gy <= 3.5)] = 0.95

    planner = AdaptiveLinePlanner(PlannerConfig(fade_in_ms=0.0, fade_out_ms=0.0))
    l0 = planner.update(np.array([0.0, 0.0]), np.array([0.0, 1.0]), mem, now_s=1.0, structure_update=True)
    assert len(l0) >= 2
    traj_0 = planner.active_trajectory_id

    # Giro de 45° hacia +X donde aún no se observó suelo -> cand_rows vacío, conserva trayecto previo mientras tenga filas
    fwd_45 = np.array([math.sin(math.radians(45.0)), math.cos(math.radians(45.0))])
    planner.update(np.array([0.0, 0.0]), fwd_45, mem, now_s=1.05, structure_update=True)
    planner.update(np.array([0.0, 0.0]), fwd_45, mem, now_s=1.18, structure_update=True)

    # Ahora aparece el suelo en la nueva dirección (+45°) -> el siguiente tick debe realinear la trayectoria aunque heading_changed ya sea False
    proj_45 = gx * fwd_45[0] + gy * fwd_45[1]
    lat_45 = gx * fwd_45[1] - gy * fwd_45[0]
    mem.floor_score[(proj_45 >= 0.3) & (proj_45 <= 4.0) & (np.abs(lat_45) <= 1.2)] = 0.95

    l_after = planner.update(np.array([0.0, 0.0]), fwd_45, mem, now_s=1.25, structure_update=True)
    assert planner.active_trajectory_id != traj_0
    assert len(l_after) >= 3
    assert abs(float(np.dot(l_after[0].normal_xy, fwd_45))) > 0.99


def test_v026_memory_flicker_resilience_and_obstacle_exclusion():
    K, D, w, h = _load_real_calibration()
    H_g2n, _ = build_initial_homography(1.20, 30.0)
    mem = FloorMemoryGrid()

    # Escena sin suelo -> project_memory_masks debe devolver 0 píxeles
    pf0, pb0 = mem.project_memory_masks(H_g2n, K, w, h, now_s=1.0)
    assert int(np.count_nonzero(pf0)) == 0 and int(np.count_nonzero(pb0)) == 0

    # Confirmar suelo con 2 observaciones
    mask_floor = np.full((h, w), CLASS_FLOOR, dtype=np.uint8)
    mem.update_from_semantic_mask(mask_floor, H_g2n, K, D, now_s=1.0, floor_erode_px=2, obstacle_dilate_px=2)
    mem.update_from_semantic_mask(mask_floor, H_g2n, K, D, now_s=1.1, floor_erode_px=2, obstacle_dilate_px=2)
    probe = np.array([[0.0, 1.8]], dtype=np.float64)
    assert int(mem.classify_cells_xy(probe)[0]) == CELL_SAFE_FLOOR

    # 1 frame puntual de CLASS_WALL o CLASS_UNKNOWN no borra el suelo confirmado
    mask_wall_flicker = np.full((h, w), CLASS_WALL, dtype=np.uint8)
    mem.update_from_semantic_mask(mask_wall_flicker, H_g2n, K, D, now_s=1.2, floor_erode_px=2, obstacle_dilate_px=2)
    assert int(mem.classify_cells_xy(probe)[0]) == CELL_SAFE_FLOOR

    mask_unk_flicker = np.full((h, w), CLASS_UNKNOWN, dtype=np.uint8)
    mem.update_from_semantic_mask(mask_unk_flicker, H_g2n, K, D, now_s=1.3, floor_erode_px=2, obstacle_dilate_px=2)
    assert int(mem.classify_cells_xy(probe)[0]) == CELL_SAFE_FLOOR

    pf1, _ = mem.project_memory_masks(H_g2n, K, w, h, now_s=1.35, max_floor_age_s=1.2)
    assert int(np.count_nonzero(pf1)) > 5000

    # Un obstáculo real (CLASS_OBSTACLE / CLASS_PERSON) bloquea de inmediato
    mask_obs = mask_floor.copy()
    mask_obs[220:320, 260:380] = CLASS_OBSTACLE
    mem.update_from_semantic_mask(mask_obs, H_g2n, K, D, now_s=1.4, floor_erode_px=2, obstacle_dilate_px=2)
    assert int(mem.classify_cells_xy(probe)[0]) == CELL_BLOCKED


def test_v026_row_independence_and_line_id_persistence():
    mem = FloorMemoryGrid(resolution_m=0.05, size_cells=160, origin_x=-4.0, origin_y=-1.0)
    gx = mem._grid_xy[..., 0]
    gy = mem._grid_xy[..., 1]
    # Pasillo inicial estrecho [-0.30, 0.30]
    mem.floor_score[(gx >= -0.30) & (gx <= 0.30) & (gy >= 0.0) & (gy <= 3.5)] = 0.95

    planner = AdaptiveLinePlanner(PlannerConfig(fade_in_ms=0.0, fade_out_ms=0.0, spacing_m=0.44, max_lines=6))
    l0 = planner.update(np.array([0.0, 0.0]), np.array([0.0, 1.0]), mem, now_s=1.0, structure_update=True)
    assert len(l0) >= 4
    ids_0 = {ln.row_index: (ln.line_id, ln.center_xy.copy(), ln.length_m) for ln in l0}

    # Al ampliar el pasillo, la longitud crece progresivamente (<= 0.08 m en un paso) y se conserva ID/posición
    mem.floor_score[(gx >= -1.2) & (gx <= 1.2) & (gy >= 0.0) & (gy <= 3.5)] = 0.95
    l_wide = planner.update(np.array([0.0, 0.15]), np.array([0.0, 1.0]), mem, now_s=1.2, structure_update=True)
    for ln in l_wide:
        if ln.row_index in ids_0:
            old_id, old_c, old_len = ids_0[ln.row_index]
            assert ln.line_id == old_id
            assert np.allclose(ln.center_xy, old_c, atol=1e-4)
            assert ln.length_m - old_len <= 0.09

    # Bloquear solo la fila 2 lateralmente -> las demás filas conservan su identidad y visibilidad
    target_row = l_wide[1].row_index
    y_row = l_wide[1].center_xy[1]
    blk_mask = (np.abs(gx) <= 0.65) & (np.abs(gy - y_row) <= 0.10)
    mem.blocked_score[blk_mask] = 0.95
    mem.floor_score[blk_mask] = 0.0
    l_after = planner.update(np.array([0.0, 0.15]), np.array([0.0, 1.0]), mem, now_s=1.3, structure_update=True)
    assert all(ln.row_index != target_row for ln in l_after)
    assert len(l_after) >= len(l_wide) - 1


def test_v026_walking_heading_ignores_head_sway_and_roll_regularization():
    mem = FloorMemoryGrid(resolution_m=0.05, size_cells=160, origin_x=-4.0, origin_y=-1.0)
    gx = mem._grid_xy[..., 0]
    gy = mem._grid_xy[..., 1]
    mem.floor_score[(gx >= -1.5) & (gx <= 1.5) & (gy >= -0.5) & (gy <= 6.5)] = 0.95

    planner = AdaptiveLinePlanner(PlannerConfig(fade_in_ms=0.0, fade_out_ms=0.0))
    # Caminata recta hacia +Y durante 0.6 s para consolidar dirección de marcha
    for step in range(4):
        planner.update(np.array([0.0, 0.12 * step]), np.array([0.0, 1.0]), mem, now_s=1.0 + 0.15 * step, structure_update=True)
    traj_id = planner.active_trajectory_id

    # Balanceo de cabeza de +-20° mientras sigue caminando recto hacia +Y -> no regenera ni gira
    for idx, sway_deg in enumerate((20.0, -20.0, 18.0, -18.0)):
        sway_fwd = np.array([math.sin(math.radians(sway_deg)), math.cos(math.radians(sway_deg))])
        lines = planner.update(
            np.array([0.0, 0.48 + 0.10 * (idx + 1)]), sway_fwd, mem, now_s=1.60 + 0.15 * idx, structure_update=True,
        )
        assert planner.active_trajectory_id == traj_id
        assert abs(float(np.dot(lines[0].normal_xy, np.array([0.0, 1.0])))) > 0.999

    # Regularización de alabeo (roll) preserva posición 3D y pitch mientras atenúa el roll excesivo
    H_tilted, _ = _pose_homography(np.array([0.2, 0.5, 1.25]), yaw_deg=12.0, pitch_deg=36.0, roll_deg=24.0)
    H_reg = regularize_homography_roll(H_tilted, ref_roll_deg=0.0, max_abs_roll_deg=10.0, blend=0.5)
    assert H_reg is not None
    p_reg, r_reg, h_reg = extract_camera_angles_deg(H_reg)
    cam_t, _, fwd_t, _ = estimate_camera_ground_pose(H_tilted)
    cam_r, _, fwd_r, _ = estimate_camera_ground_pose(H_reg)
    assert abs(r_reg) < 19.0
    assert abs(p_reg - 36.0) < 0.2
    assert abs(h_reg - 1.25) < 1e-3
    assert np.allclose(cam_t, cam_r, atol=1e-3)
    assert np.allclose(fwd_t, fwd_r, atol=1e-3)


def test_v027_center_xy_immutable_on_asymmetric_crop_and_center_block():
    mem = FloorMemoryGrid(resolution_m=0.05, size_cells=160, origin_x=-4.0, origin_y=-1.0)
    gx = mem._grid_xy[..., 0]
    gy = mem._grid_xy[..., 1]
    mem.floor_score[(gx >= -1.0) & (gx <= 1.0) & (gy >= 0.0) & (gy <= 3.5)] = 0.95

    planner = AdaptiveLinePlanner(PlannerConfig(fade_in_ms=0.0, fade_out_ms=0.0, spacing_m=0.44, max_lines=6))
    l0 = planner.update(np.array([0.0, 0.0]), np.array([0.0, 1.0]), mem, now_s=1.0, structure_update=True)
    assert len(l0) >= 4
    ref_row = l0[1].row_index
    orig_id = l0[1].line_id
    orig_center = l0[1].center_xy.copy()
    y_row = float(orig_center[1])

    # Bloqueo asimétrico a la derecha del centro (deja el centro libre, pero el centro óptimo del segmento cambiaría)
    mem.blocked_score[(gx >= 0.14) & (np.abs(gy - y_row) <= 0.12)] = 0.95
    mem.floor_score[(gx >= 0.14) & (np.abs(gy - y_row) <= 0.12)] = 0.0
    l1 = planner.update(np.array([0.0, 0.0]), np.array([0.0, 1.0]), mem, now_s=1.1, structure_update=True)
    row_lines = [ln for ln in l1 if ln.row_index == ref_row and ln.state == "active"]
    assert len(row_lines) == 1
    assert row_lines[0].line_id == orig_id
    assert np.linalg.norm(row_lines[0].center_xy - orig_center) < 1e-6

    # Ahora bloquear exactamente sobre orig_center -> debe crear un nuevo line_id si queda suelo libre accesible a la izquierda
    mem.blocked_score[(gx >= -0.08) & (gx <= 0.14) & (np.abs(gy - y_row) <= 0.12)] = 0.95
    mem.floor_score[(gx >= -0.08) & (gx <= 0.14) & (np.abs(gy - y_row) <= 0.12)] = 0.0
    l2 = planner.update(np.array([-0.20, 0.0]), np.array([0.0, 1.0]), mem, now_s=1.2, structure_update=True)
    active_row_2 = [ln for ln in l2 if ln.row_index == ref_row and ln.state == "active"]
    assert len(active_row_2) == 1
    assert active_row_2[0].line_id != orig_id


def test_v027_walking_heading_resists_large_head_turns():
    mem = FloorMemoryGrid(resolution_m=0.05, size_cells=160, origin_x=-4.0, origin_y=-1.0)
    gx = mem._grid_xy[..., 0]
    gy = mem._grid_xy[..., 1]
    mem.floor_score[(gx >= -1.5) & (gx <= 1.5) & (gy >= -0.5) & (gy <= 6.5)] = 0.95

    planner = AdaptiveLinePlanner(PlannerConfig(fade_in_ms=0.0, fade_out_ms=0.0))
    for step in range(4):
        planner.update(np.array([0.0, 0.14 * step]), np.array([0.0, 1.0]), mem, now_s=1.0 + 0.15 * step, structure_update=True)
    traj_id = planner.active_trajectory_id

    # Giro de cabeza de 45° mientras el usuario sigue avanzando en +Y
    for idx, sway_deg in enumerate((44.0, -44.0, 40.0)):
        sway_fwd = np.array([math.sin(math.radians(sway_deg)), math.cos(math.radians(sway_deg))])
        lines = planner.update(
            np.array([0.0, 0.42 + 0.14 * (idx + 1)]), sway_fwd, mem, now_s=1.60 + 0.15 * idx, structure_update=True,
        )
        assert planner.active_trajectory_id == traj_id
        assert abs(float(np.dot(lines[0].normal_xy, np.array([0.0, 1.0])))) > 0.99


def test_v027_memory_wall_consensus_3_hits_and_immediate_obstacle():
    K, D, w, h = _load_real_calibration()
    H_g2n, _ = build_initial_homography(1.20, 30.0)
    mem = FloorMemoryGrid()
    mask_floor = np.full((h, w), CLASS_FLOOR, dtype=np.uint8)
    mem.update_from_semantic_mask(mask_floor, H_g2n, K, D, now_s=1.0, floor_erode_px=2, obstacle_dilate_px=2)
    mem.update_from_semantic_mask(mask_floor, H_g2n, K, D, now_s=1.1, floor_erode_px=2, obstacle_dilate_px=2)

    probe = np.array([[0.0, 1.8]], dtype=np.float64)
    assert int(mem.classify_cells_xy(probe)[0]) == CELL_SAFE_FLOOR

    mask_wall = np.full((h, w), CLASS_WALL, dtype=np.uint8)
    # 2 frames de CLASS_WALL sobre suelo recientemente confirmado no deben borrarlo
    mem.update_from_semantic_mask(mask_wall, H_g2n, K, D, now_s=1.2, floor_erode_px=2, obstacle_dilate_px=2)
    mem.update_from_semantic_mask(mask_wall, H_g2n, K, D, now_s=1.3, floor_erode_px=2, obstacle_dilate_px=2)
    assert int(mem.classify_cells_xy(probe)[0]) == CELL_SAFE_FLOOR

    # Al 3er impacto sostenido de pared sí debe bloquearse
    mem.update_from_semantic_mask(mask_wall, H_g2n, K, D, now_s=1.4, floor_erode_px=2, obstacle_dilate_px=2)
    assert int(mem.classify_cells_xy(probe)[0]) == CELL_BLOCKED

    # Si regresa suelo, recupera rápido; un obstáculo duro bloquea al 1er frame
    mem.update_from_semantic_mask(mask_floor, H_g2n, K, D, now_s=1.5, floor_erode_px=2, obstacle_dilate_px=2)
    assert int(mem.classify_cells_xy(probe)[0]) == CELL_SAFE_FLOOR
    mask_obs = mask_floor.copy()
    mask_obs[220:320, 260:380] = CLASS_OBSTACLE
    mem.update_from_semantic_mask(mask_obs, H_g2n, K, D, now_s=1.6, floor_erode_px=2, obstacle_dilate_px=2)
    assert int(mem.classify_cells_xy(probe)[0]) == CELL_BLOCKED


def test_v027_tracker_ignores_empty_precomputed_seed_mask():
    K, D, w, h = _load_real_calibration()
    tex = _make_floor_texture(1400)
    _, H_n2g = _pose_homography(np.array([0.0, 0.0, 1.20]), yaw_deg=0.0, pitch_deg=30.0)
    frame = _render_synthetic_floor_frame(tex, H_n2g, K, D, w, h)
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    full_floor_mask = np.full((h, w), CLASS_FLOOR, dtype=np.uint8)
    empty_seed = np.zeros((h, w), dtype=np.uint8)

    tracker = FloorTracker(calibration=InitialCalibration(1.20, 30.0, 0.0), min_init_features=12)
    snap = tracker.process_frame(
        gray,
        K,
        D,
        now_s=1.0,
        semantic_mask_for_seed=full_floor_mask,
        precomputed_seed_mask=empty_seed,
    )
    assert snap.valid
    assert snap.state == "TRACKING"


def test_v027_planner_monotonic_ids_across_reset():
    mem = FloorMemoryGrid(resolution_m=0.05, size_cells=160, origin_x=-4.0, origin_y=-1.0)
    gx = mem._grid_xy[..., 0]
    gy = mem._grid_xy[..., 1]
    mem.floor_score[(gx >= -1.0) & (gx <= 1.0) & (gy >= 0.0) & (gy <= 3.5)] = 0.95

    planner = AdaptiveLinePlanner(PlannerConfig(fade_in_ms=0.0, fade_out_ms=0.0))
    l0 = planner.update(np.array([0.0, 0.0]), np.array([0.0, 1.0]), mem, now_s=1.0, structure_update=True)
    max_id_0 = max(ln.line_id for ln in l0)
    traj_0 = planner.active_trajectory_id

    planner.reset()
    assert planner.reset_count == 1
    l1 = planner.update(np.array([0.0, 0.0]), np.array([0.0, 1.0]), mem, now_s=2.0, structure_update=True)
    min_id_1 = min(ln.line_id for ln in l1)
    assert min_id_1 > max_id_0
    assert planner.active_trajectory_id > traj_0

"""Pruebas unitarias y de integración sin hardware para ANDA V0.1."""

from __future__ import annotations

from math import cos, radians, sin
from pathlib import Path

from nav_msgs.msg import OccupancyGrid
import numpy as np
import yaml

from anda_ar_algorithm import Ajustes, Celda, Entorno, Estilo, MotorLineas, Pose
from anda_ar_system.environment_adapter import (
    FlatSurfaceAdapter,
    OccupancyGridAdapter,
    extract_camera_pose,
    linea_to_linea_mundo,
)
from anda_ar_system.v01_renderer import (
    compose_debug_view_rgb,
    render_plan_map_bgr,
    render_v01_augmented_frame,
)


def _make_grid(
    width_m: float = 6.0,
    height_m: float = 6.0,
    res_m: float = 0.05,
    origin_x: float = -3.0,
    origin_y: float = -2.0,
    fill: int = -1,
) -> OccupancyGridAdapter:
    cols = int(round(width_m / res_m))
    rows = int(round(height_m / res_m))
    arr = np.full((rows, cols), fill, dtype=np.int8)
    return OccupancyGridAdapter(arr, res_m, origin_x, origin_y)


def _paint_rect(
    adapter: OccupancyGridAdapter,
    x0: float,
    y0: float,
    x1: float,
    y1: float,
    val: int,
) -> None:
    xs = adapter.origin_x + (np.arange(adapter.cols) + 0.5) * adapter.resolution_m
    ys = adapter.origin_y + (np.arange(adapter.rows) + 0.5) * adapter.resolution_m
    gx, gy = np.meshgrid(xs, ys)
    mask = (gx >= x0) & (gx <= x1) & (gy >= y0) & (gy <= y1)
    adapter.grid_2d[mask] = np.int8(val)
    adapter._free_mask = adapter.grid_2d == 0
    adapter._occ_mask = adapter.grid_2d >= adapter.occupied_threshold


def _load_real_calibration():
    calib_path = Path(__file__).resolve().parents[3] / "calibration" / "webcam.yaml"
    data = yaml.safe_load(calib_path.read_text(encoding="utf-8"))
    K = np.asarray(data["camera_matrix"]["data"], dtype=np.float64).reshape(3, 3)
    D = np.asarray(data["distortion_coefficients"]["data"], dtype=np.float64)
    w = int(data["image_width"])
    h = int(data["image_height"])
    return K, D, w, h


def _line_samples_xy(p0, p1, n: int = 33) -> np.ndarray:
    ts = np.linspace(0.0, 1.0, n)[:, None]
    return (1.0 - ts) * np.asarray(p0[:2]) + ts * np.asarray(p1[:2])


def test_occupancy_state_mapping_and_priority():
    msg = OccupancyGrid()
    msg.info.resolution = 0.05
    msg.info.width = 4
    msg.info.height = 4
    msg.info.origin.position.x = 0.0
    msg.info.origin.position.y = 0.0
    msg.info.origin.orientation.w = 1.0
    # Fila 0 libre (0), Fila 1 ocluido (50), Fila 2 desconocido (-1), Fila 3 obstáculo/pared/persona
    grid = np.array(
        [
            [0, 0, 0, 0],
            [0, 50, 0, 0],
            [0, -1, 0, 0],
            [0, 90, 95, 100],
        ],
        dtype=np.int8,
    )
    msg.data = grid.ravel().tolist()
    adapter = OccupancyGridAdapter.from_ros_msg(msg)
    fwd = np.array([1.0, 0.0])

    # Dentro de fila 0 libre: 0.05 x 0.05 -> LIBRE
    assert int(adapter.clasificar(np.array([0.025, 0.025]), fwd, 0.04, 0.04)) == Celda.LIBRE
    # Cubre fila 0 y fila 1 (ocluido 50) -> DESCONOCIDA
    assert int(adapter.clasificar(np.array([0.075, 0.05]), fwd, 0.08, 0.08)) == Celda.DESCONOCIDA
    # Cubre fila 2 (desconocido -1) -> DESCONOCIDA
    assert int(adapter.clasificar(np.array([0.075, 0.125]), fwd, 0.04, 0.04)) == Celda.DESCONOCIDA
    # Cubre fila 3 (90/95/100) + desconocido -> OCUPADA prevalece
    assert int(adapter.clasificar(np.array([0.075, 0.15]), fwd, 0.08, 0.08)) == Celda.OCUPADA
    assert int(adapter.clasificar(np.array([0.125, 0.175]), fwd, 0.04, 0.04)) == Celda.OCUPADA
    assert int(adapter.clasificar(np.array([0.175, 0.175]), fwd, 0.04, 0.04)) == Celda.OCUPADA
    # Fuera de mapa -> DESCONOCIDA
    assert int(adapter.clasificar(np.array([-0.5, 0.05]), fwd, 0.16, 0.16)) == Celda.DESCONOCIDA


def test_multiresolution_rotated_footprints_and_grid_origin():
    adapter = _make_grid(width_m=4.0, height_m=4.0, res_m=0.05, origin_x=-2.0, origin_y=-2.0, fill=0)
    # Único bloque de 5x5 cm en (0.525, 0.025)
    _paint_rect(adapter, 0.50, 0.00, 0.55, 0.05, 90)

    for angle_deg in (0.0, 35.0, 45.0, 90.0):
        ang = radians(angle_deg)
        fwd = np.array([cos(ang), sin(ang)])
        # Huella de celda de 16x16 cm centrada sobre (0.525, 0.025) debe detectar OCUPADA
        res_cell = adapter.clasificar(np.array([0.525, 0.025]), fwd, 0.16, 0.16)
        assert int(res_cell) == Celda.OCUPADA
        # Huella de línea 6.7 cm x 2.0 m que pasa sobre ese punto también -> OCUPADA
        res_strip = adapter.clasificar(np.array([0.525, 0.025]), fwd, 0.067, 2.0)
        assert int(res_strip) == Celda.OCUPADA

    # Borde exacto de zona libre sin invadir celda vecina por redondeo
    bounded = _make_grid(width_m=1.6, height_m=1.6, res_m=0.05, origin_x=0.0, origin_y=0.0, fill=0)
    assert int(bounded.clasificar(np.array([0.80, 0.80]), np.array([1.0, 0.0]), 1.6, 1.6)) == Celda.LIBRE

    # Mapa con origen rotado 90 grados en yaw
    msg = OccupancyGrid()
    msg.info.resolution = 0.05
    msg.info.width = 40
    msg.info.height = 40
    msg.info.origin.position.x = 1.0
    msg.info.origin.position.y = -1.0
    yaw = radians(90.0)
    msg.info.origin.orientation.z = sin(yaw / 2.0)
    msg.info.origin.orientation.w = cos(yaw / 2.0)
    arr = np.full((40, 40), -1, dtype=np.int8)
    arr[:, :20] = 0  # en local X < 1.0 (mundo Y < 0) es libre
    msg.data = arr.ravel().tolist()
    rot_adapter = OccupancyGridAdapter.from_ros_msg(msg)
    assert int(rot_adapter.clasificar(np.array([0.5, -0.5]), np.array([0.0, 1.0]), 0.16, 0.16)) == Celda.LIBRE
    assert int(rot_adapter.clasificar(np.array([0.5, 0.5]), np.array([0.0, 1.0]), 0.16, 0.16)) == Celda.DESCONOCIDA


def test_motor_lineas_avoids_obstacles_walls_persons_and_unknowns():
    adapter = _make_grid(width_m=6.0, height_m=6.0, res_m=0.05, origin_x=-3.0, origin_y=-1.0, fill=-1)
    # Suelo confirmado desde y=-0.4 hasta y=3.6, x in [-1.5, 1.5]
    _paint_rect(adapter, -1.5, -0.4, 1.5, 3.6, 0)
    # Pared a la izquierda (x <= -0.9)
    _paint_rect(adapter, -1.5, 0.5, -0.9, 3.6, 95)
    # Mueble a la derecha (x in [0.55, 1.1], y in [1.0, 1.8])
    _paint_rect(adapter, 0.55, 1.0, 1.1, 1.8, 90)
    # Zona ocluida detrás del mueble
    _paint_rect(adapter, 0.55, 1.8, 1.1, 2.8, 50)

    motor = MotorLineas(Estilo(), Ajustes(entrada_ms=0.0, salida_ms=0.0, caducidad_ms=1500.0))
    surf = FlatSurfaceAdapter(0.0)
    pose = Pose("marker_0", 1.0, (0.0, 0.0, 1.2), (0.0, 1.0, -0.3))
    ent = Entorno("marker_0", 1.0, adapter, surf)

    lineas = motor.actualizar(pose, ent, presentacion_s=1.0)
    assert len(lineas) >= 3

    # Verifica que ningún punto de las líneas cae sobre celdas != 0 (ni pared, mueble, ocluido, desconocido)
    for l in lineas:
        pts = _line_samples_xy(l.extremos[0], l.extremos[1], n=41)
        ix = np.floor((pts[:, 0] - adapter.origin_x) / adapter.resolution_m).astype(int)
        iy = np.floor((pts[:, 1] - adapter.origin_y) / adapter.resolution_m).astype(int)
        assert np.all((ix >= 0) & (ix < adapter.cols) & (iy >= 0) & (iy < adapter.rows))
        assert np.all(adapter.grid_2d[iy, ix] == 0)

    # Ahora entra una persona en el corredor central (y in [1.1, 1.5], x in [-0.3, 0.3])
    _paint_rect(adapter, -0.3, 1.1, 0.3, 1.5, 100)
    pose2 = Pose("marker_0", 1.2, (0.0, 0.0, 1.2), (0.0, 1.0, -0.3))
    ent2 = Entorno("marker_0", 1.2, adapter, surf)
    lineas_con_persona = motor.actualizar(pose2, ent2, presentacion_s=1.2)
    for l in lineas_con_persona:
        pts = _line_samples_xy(l.extremos[0], l.extremos[1], n=41)
        ix = np.floor((pts[:, 0] - adapter.origin_x) / adapter.resolution_m).astype(int)
        iy = np.floor((pts[:, 1] - adapter.origin_y) / adapter.resolution_m).astype(int)
        assert np.all(adapter.grid_2d[iy, ix] == 0)

    # Desaparición inmediata al perder seguimiento
    pose_lost = Pose("marker_0", 1.3, (0.0, 0.0, 1.2), (0.0, 1.0, -0.3), valida=False)
    assert motor.actualizar(pose_lost, ent2, presentacion_s=1.3) == ()


def test_camera_pose_extraction_near_nadir_and_expiration():
    # Cámara mirando casi verticalmente hacia abajo al suelo (+Z_cam ~ (0, 0, -1)),
    # eje superior de imagen (-Y_cam) apuntando hacia +Y mundo.
    T = np.eye(4, dtype=np.float64)
    # Columnas: X_cam = +X_world, Y_cam = -Y_world, Z_cam = -Z_world (mirando al suelo)
    T[:3, 0] = [1.0, 0.0, 0.0]
    T[:3, 1] = [0.0, -1.0, 0.0]
    T[:3, 2] = [0.0, 0.0, -1.0]
    T[:3, 3] = [0.1, -0.2, 1.3]

    pose = extract_camera_pose(T, "marker_0", 10.0)
    assert pose.posicion == (0.1, -0.2, 1.3)
    assert pose.frente[1] > 0.9

    # Prueba de permanencia con lag de SegFormer (250 ms) y caducidad > 1500 ms
    adapter = _make_grid(width_m=8.0, height_m=8.0, origin_x=-4.0, origin_y=-1.0, fill=0)
    surf = FlatSurfaceAdapter(0.0)
    motor = MotorLineas(Estilo(), Ajustes(entrada_ms=0.0, salida_ms=0.0, caducidad_ms=1500.0))
    l1 = motor.actualizar(
        Pose("marker_0", 10.0, (0.0, 0.0, 1.2), (0.0, 1.0, -0.4)),
        Entorno("marker_0", 9.8, adapter, surf),
        presentacion_s=10.0,
    )
    assert len(l1) == 8
    # Nuevo frame con entorno retrasado 250 ms -> mantiene IDs
    l2 = motor.actualizar(
        Pose("marker_0", 10.2, (0.0, 0.0, 1.2), (0.0, 1.0, -0.4)),
        Entorno("marker_0", 9.95, adapter, surf),
        presentacion_s=10.2,
    )
    assert [x.id for x in l2] == [x.id for x in l1]
    # Entorno caduca (> 1.5 s) -> desaparece
    l3 = motor.actualizar(
        Pose("marker_0", 11.6, (0.0, 0.0, 1.2), (0.0, 1.0, -0.4)),
        Entorno("marker_0", 9.95, adapter, surf),
        presentacion_s=11.6,
    )
    assert l3 == ()


def test_projection_opacity_mirror_and_debug_renders():
    K, D, w, h = _load_real_calibration()
    # Pose mirando hacia +Y y ligeramente hacia abajo en Z=0 desde (0, -0.6, 1.1)
    T = np.eye(4, dtype=np.float64)
    z_cam = np.array([0.0, 0.85, -0.526], dtype=np.float64)
    z_cam /= np.linalg.norm(z_cam)
    x_cam = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    y_cam = np.cross(z_cam, x_cam)
    y_cam /= np.linalg.norm(y_cam)
    T[:3, 0] = x_cam
    T[:3, 1] = y_cam
    T[:3, 2] = z_cam
    T[:3, 3] = [0.0, -0.6, 1.1]

    adapter = _make_grid(fill=0)
    surf = FlatSurfaceAdapter(0.0)
    motor = MotorLineas(Estilo(), Ajustes(entrada_ms=0.0, salida_ms=0.0, caducidad_ms=1500.0))
    lineas = motor.actualizar(
        extract_camera_pose(T, "marker_0", 1.0),
        Entorno("marker_0", 1.0, adapter, surf),
        presentacion_s=1.0,
    )
    lineas_mundo = [lm for lm in (linea_to_linea_mundo(l) for l in lineas) if lm is not None]
    assert len(lineas_mundo) > 0

    bg = np.full((h, w, 3), 25, dtype=np.uint8)
    out_normal, vis = render_v01_augmented_frame(
        bgr=bg,
        lineas_mundo=lineas_mundo,
        tracking_valid=True,
        T_world_cam=T,
        K=K,
        D=D,
        mirror=False,
        show_hud=True,
        status_code="active",
        status_detail="ok",
        free_area_m2=10.0,
    )
    assert vis > 0
    assert int(np.count_nonzero(out_normal[:, :, 1] > 100)) > 100

    out_mirror, vis_m = render_v01_augmented_frame(
        bgr=bg,
        lineas_mundo=lineas_mundo,
        tracking_valid=True,
        T_world_cam=T,
        K=K,
        D=D,
        mirror=True,
        show_hud=True,
        status_code="active",
        status_detail="ok",
        free_area_m2=10.0,
    )
    assert vis_m == vis
    assert out_mirror.shape == (h, w, 3)

    out_lost, vis_lost = render_v01_augmented_frame(
        bgr=bg,
        lineas_mundo=(),
        tracking_valid=False,
        T_world_cam=None,
        K=K,
        D=D,
        status_code="no_tracking",
        status_detail="tracking_lost",
    )
    assert vis_lost == 0
    # Sin líneas verdes en la mitad inferior de la imagen
    assert int(np.count_nonzero(out_lost[h // 2 :, :, 1] > 100)) == 0

    plan_bgr = render_plan_map_bgr(
        adapter=adapter,
        lineas_mundo=lineas_mundo,
        camera_xyz=(0.0, -0.6, 1.1),
        camera_fwd_xy=(0.0, 1.0),
        tracking_valid=True,
        status_text="active (ok)",
        map_size_px=400,
    )
    assert plan_bgr.shape == (456, 400, 3)

    dbg_rgb = compose_debug_view_rgb(
        seg_bgr=bg,
        aruco_bgr=bg,
        plan_map_bgr=plan_bgr,
        telemetry_lines=[("Estado: active", (90, 240, 90))],
    )
    assert dbg_rgb.shape == (720, 960, 3)

"""Nodo ROS 2 integrador de ANDA V0.1: pose 6DoF, ocupación dinámica, algoritmo y proyección AR."""

from __future__ import annotations

from collections import deque
import json
import os
import time
from typing import Any, Deque, Dict, List, Optional, Tuple

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import OccupancyGrid
import numpy as np
import psutil
from rcl_interfaces.msg import (
    FloatingPointRange,
    IntegerRange,
    ParameterDescriptor,
    SetParametersResult,
)
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, Header, String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from anda_ar_algorithm import Ajustes, Entorno, Estilo, MotorLineas
from anda_ar_floor.floor_geometry import camera_forward_xy
from anda_ar_floor.pose_sync import PoseSyncBuffer, pose_to_se3
from anda_ar_lines.corredor_plano import LineaMundo
from anda_ar_lines.proyeccion_ar import (
    compute_frustum_tangents,
    parse_hex_color_bgr,
    parse_hex_color_rgb_norm,
)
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


def _float_desc(description: str, min_val: float, max_val: float) -> ParameterDescriptor:
    return ParameterDescriptor(
        description=description,
        floating_point_range=[FloatingPointRange(from_value=float(min_val), to_value=float(max_val))],
    )


def _int_desc(description: str, min_val: int, max_val: int) -> ParameterDescriptor:
    return ParameterDescriptor(
        description=description,
        integer_range=[IntegerRange(from_value=int(min_val), to_value=int(max_val), step=1)],
    )


def _stamp_to_ns(stamp) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


class AndaV01Node(Node):
    """Integra mapa dinámico de ocupación, algoritmo de corredor ANDA y render AR."""

    _STATIC_PARAMS = frozenset(
        {
            "image_topic",
            "camera_info_topic",
            "pose_topic",
            "tracking_valid_topic",
            "occupancy_map_topic",
            "debug_image_topic",
            "segmentation_image_topic",
            "world_frame",
            "debug_fps",
            "plan_map_size_px",
        }
    )

    def __init__(self) -> None:
        super().__init__("anda_v01")

        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/camera_info")
        self.declare_parameter("pose_topic", "/anda/camera_pose")
        self.declare_parameter("tracking_valid_topic", "/anda/tracking_valid")
        self.declare_parameter("occupancy_map_topic", "/anda/occupancy_map")
        self.declare_parameter("debug_image_topic", "/anda/image_debug")
        self.declare_parameter("segmentation_image_topic", "/anda/image_segmentation")
        self.declare_parameter("world_frame", "marker_0")

        self.declare_parameter("grosor_cm", 6.7, _float_desc("Grosor de cada línea en cm", 1.0, 25.0))
        self.declare_parameter("longitud_m", 3.2, _float_desc("Longitud transversal máxima en m", 0.3, 6.0))
        self.declare_parameter("separacion_m", 0.64, _float_desc("Separación entre líneas en m", 0.2, 2.0))
        self.declare_parameter("cantidad", 8, _int_desc("Cantidad máxima de líneas", 1, 20))

        self.declare_parameter("fuente_rumbo", "auto")
        self.declare_parameter("zona_muerta_deg", 10.0, _float_desc("Zona muerta de giro en grados", 0.0, 19.5))
        self.declare_parameter("espera_giro_ms", 400.0, _float_desc("Confirmación de giro en ms", 0.0, 3000.0))
        self.declare_parameter("entrada_ms", 300.0, _float_desc("Tiempo de aparición gradual en ms", 0.0, 2000.0))
        self.declare_parameter("salida_ms", 380.0, _float_desc("Tiempo de fundido de salida en ms", 0.0, 2000.0))

        self.declare_parameter("pose_timeout_ms", 350.0, _float_desc("Vigencia máxima de pose en ms", 50.0, 3000.0))
        self.declare_parameter("pose_sync_wait_ms", 45.0, _float_desc("Espera máxima para pose exacta en ms", 0.0, 250.0))
        self.declare_parameter("max_render_pose_diff_ms", 25.0, _float_desc("Tolerancia imagen-pose en ms", 1.0, 150.0))
        self.declare_parameter("map_timeout_ms", 1500.0, _float_desc("Vigencia máxima de mapa de ocupación en ms", 200.0, 10000.0))
        self.declare_parameter("occupied_threshold", 65, _int_desc("Umbral de ocupación en OccupancyGrid", 1, 100))

        self.declare_parameter("color", "#28dc28")
        self.declare_parameter("opacidad_pct", 75.0, _float_desc("Opacidad base de las líneas en %", 0.0, 100.0))
        self.declare_parameter("mirror", False)
        self.declare_parameter("show_hud", True)
        self.declare_parameter("show_axes", False)
        self.declare_parameter("axis_length", 0.09, _float_desc("Longitud de los ejes en m", 0.01, 0.5))
        self.declare_parameter("z_near_m", 0.05, _float_desc("Plano cercano mínimo en m", 0.01, 0.5))
        self.declare_parameter("subdivide_edges", 8, _int_desc("Subdivisiones por borde de polígono", 1, 32))
        self.declare_parameter("debug_fps", 8.0, _float_desc("Frecuencia de render de vistas de depuración", 1.0, 30.0))
        self.declare_parameter("plan_map_size_px", 520, _int_desc("Tamaño del mapa superior en px", 320, 900))

        self.image_topic = str(self.get_parameter("image_topic").value)
        self.camera_info_topic = str(self.get_parameter("camera_info_topic").value)
        self.pose_topic = str(self.get_parameter("pose_topic").value)
        self.tracking_valid_topic = str(self.get_parameter("tracking_valid_topic").value)
        self.occupancy_map_topic = str(self.get_parameter("occupancy_map_topic").value)
        self.debug_image_topic = str(self.get_parameter("debug_image_topic").value)
        self.segmentation_image_topic = str(self.get_parameter("segmentation_image_topic").value)
        self.world_frame = str(self.get_parameter("world_frame").value).strip() or "marker_0"
        self.debug_fps = float(self.get_parameter("debug_fps").value)
        self.plan_map_size_px = int(self.get_parameter("plan_map_size_px").value)

        self.estilo = Estilo()
        self.ajustes = Ajustes()
        self.motor = MotorLineas(self.estilo, self.ajustes)

        self.color_hex = "#28dc28"
        self.color_bgr = (40, 220, 40)
        self.color_rgb_norm = (40 / 255.0, 220 / 255.0, 40 / 255.0)
        self.opacity = 0.75
        self.mirror = False
        self.show_hud = True
        self.show_axes = False
        self.axis_length = 0.09
        self.z_near_m = 0.05
        self.subdivide_edges = 8
        self.pose_timeout_ms = 350.0
        self.pose_sync_wait_ms = 45.0
        self.max_render_pose_diff_ms = 25.0
        self.map_timeout_ms = 1500.0
        self.occupied_threshold = 65

        self._sync_params()
        self.add_on_set_parameters_callback(self._on_set_parameters)

        self.bridge = CvBridge()
        self.process = psutil.Process(os.getpid())
        self.process.cpu_percent(interval=None)

        self.K: Optional[np.ndarray] = None
        self.D: Optional[np.ndarray] = None
        self._calib_key: Optional[Tuple[int, int, bytes, bytes]] = None
        self._frustum_bounds: Optional[Tuple[float, float, float, float]] = None

        self.sync_buffer = PoseSyncBuffer(max_entries=64)
        self.pending_images: Deque[Tuple[int, float, Image]] = deque(maxlen=4)

        self._latest_map_msg: Optional[OccupancyGrid] = None
        self._latest_adapter: Optional[OccupancyGridAdapter] = None
        self._latest_surface: Optional[FlatSurfaceAdapter] = None
        self._map_frame_id: str = self.world_frame
        self._raw_map_stamp_s: Optional[float] = None
        self._map_rx_mono: Optional[float] = None
        self._last_env_sello_s: float = 0.0

        self._last_pose_stamp_s: Optional[float] = None
        self._last_presentacion_s: float = 0.0
        self._last_lineas_mundo: List[LineaMundo] = []
        self._last_status_code: str = "waiting_pose"
        self._last_status_detail: str = "esperando_pose"
        self._last_cam_xyz: Optional[Tuple[float, float, float]] = None
        self._last_cam_fwd_xy: Optional[Tuple[float, float]] = None
        self._last_cam_yaw_deg: Optional[float] = None
        self._last_visible_count: int = 0
        self._last_process_ms: float = 0.0
        self._last_map_age_ms: Optional[float] = None

        self._latest_seg_msg: Optional[Image] = None
        self._latest_aruco_msg: Optional[Image] = None

        self._frame_times: Deque[float] = deque(maxlen=30)
        self.published_marker_ids: set[int] = set()
        self._last_log_state: Optional[Tuple[str, str]] = None

        sensor_qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
        info_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        pose_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        valid_qos = QoSProfile(depth=4, reliability=ReliabilityPolicy.RELIABLE)
        metrics_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.create_subscription(Image, self.image_topic, self._on_image, sensor_qos)
        self.create_subscription(CameraInfo, self.camera_info_topic, self._on_camera_info, info_qos)
        self.create_subscription(PoseStamped, self.pose_topic, self._on_pose, pose_qos)
        self.create_subscription(Bool, self.tracking_valid_topic, self._on_tracking_valid, valid_qos)
        self.create_subscription(OccupancyGrid, self.occupancy_map_topic, self._on_occupancy_map, map_qos)
        self.create_subscription(Image, self.debug_image_topic, self._on_debug_image, info_qos)
        self.create_subscription(Image, self.segmentation_image_topic, self._on_seg_image, info_qos)

        self.aug_pub = self.create_publisher(Image, "/anda/image_augmented", info_qos)
        self.markers_pub = self.create_publisher(MarkerArray, "/anda/lineas", map_qos)
        self.plan_map_pub = self.create_publisher(Image, "/anda/plan_map_image", info_qos)
        self.debug_view_pub = self.create_publisher(Image, "/anda/debug_view", info_qos)
        self.metrics_pub = self.create_publisher(String, "/anda/v01_metrics", metrics_qos)

        self.reset_srv = self.create_service(Trigger, "/anda/reset_v01", self._on_reset)

        self.create_timer(0.015, self._on_render_timer)
        self.create_timer(1.0 / max(1.0, self.debug_fps), self._on_debug_timer)

        self.get_logger().info(
            f"ANDA V0.1 listo | estilo={self.estilo.cantidad}x{self.estilo.longitud:.2f}m "
            f"sep={self.estilo.separacion:.2f}m grosor={self.estilo.grosor * 100:.1f}cm | "
            f"rumbo={self.ajustes.fuente_rumbo} | mirror={self.mirror} | "
            f"map_timeout={self.map_timeout_ms:.0f}ms"
        )

    def _read_merged_params(self, overrides: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        names = [
            "grosor_cm",
            "longitud_m",
            "separacion_m",
            "cantidad",
            "fuente_rumbo",
            "zona_muerta_deg",
            "espera_giro_ms",
            "entrada_ms",
            "salida_ms",
            "pose_timeout_ms",
            "pose_sync_wait_ms",
            "max_render_pose_diff_ms",
            "map_timeout_ms",
            "occupied_threshold",
            "color",
            "opacidad_pct",
            "mirror",
            "show_hud",
            "show_axes",
            "axis_length",
            "z_near_m",
            "subdivide_edges",
        ]
        values = {p.name: p.value for p in self.get_parameters(names)}
        if overrides:
            values.update(overrides)
        return values

    def _sync_params(self, overrides: Optional[Dict[str, Any]] = None) -> None:
        cfg = self._read_merged_params(overrides)
        color_hex = str(cfg["color"])
        color_bgr = parse_hex_color_bgr(color_hex)
        color_rgb_norm = parse_hex_color_rgb_norm(color_hex)

        nuevo_estilo = Estilo(
            grosor=float(cfg["grosor_cm"]) / 100.0,
            longitud=float(cfg["longitud_m"]),
            separacion=float(cfg["separacion_m"]),
            cantidad=int(cfg["cantidad"]),
        )
        map_timeout_ms = float(cfg["map_timeout_ms"])
        nuevos_ajustes = Ajustes(
            zona_muerta_deg=float(cfg["zona_muerta_deg"]),
            espera_giro_ms=float(cfg["espera_giro_ms"]),
            entrada_ms=float(cfg["entrada_ms"]),
            salida_ms=float(cfg["salida_ms"]),
            caducidad_ms=map_timeout_ms,
            fuente_rumbo=str(cfg["fuente_rumbo"]),
        )

        occ_thresh = int(cfg["occupied_threshold"])
        thresh_changed = occ_thresh != self.occupied_threshold

        self.color_hex = color_hex
        self.color_bgr = color_bgr
        self.color_rgb_norm = color_rgb_norm
        self.opacity = float(cfg["opacidad_pct"]) / 100.0
        self.mirror = bool(cfg["mirror"])
        self.show_hud = bool(cfg["show_hud"])
        self.show_axes = bool(cfg["show_axes"])
        self.axis_length = float(cfg["axis_length"])
        self.z_near_m = float(cfg["z_near_m"])
        self.subdivide_edges = int(cfg["subdivide_edges"])
        self.pose_timeout_ms = float(cfg["pose_timeout_ms"])
        self.pose_sync_wait_ms = float(cfg["pose_sync_wait_ms"])
        self.max_render_pose_diff_ms = float(cfg["max_render_pose_diff_ms"])
        self.map_timeout_ms = map_timeout_ms
        self.occupied_threshold = occ_thresh

        if nuevo_estilo != self.estilo or nuevos_ajustes != self.ajustes:
            self.estilo = nuevo_estilo
            self.ajustes = nuevos_ajustes
            self.motor = MotorLineas(self.estilo, self.ajustes)
            self._last_pose_stamp_s = None
            self._last_lineas_mundo = []
            if hasattr(self, "published_marker_ids"):
                self._delete_all_markers()

        if thresh_changed and self._latest_map_msg is not None:
            self._latest_adapter = OccupancyGridAdapter.from_ros_msg(
                self._latest_map_msg, occupied_threshold=self.occupied_threshold
            )

    def _on_set_parameters(self, params) -> SetParametersResult:
        for p in params:
            if p.name in self._STATIC_PARAMS:
                return SetParametersResult(
                    successful=False,
                    reason=f"El parámetro '{p.name}' es estático; reinicia el nodo para cambiarlo.",
                )
        overrides = {p.name: p.value for p in params}
        try:
            self._sync_params(overrides)
        except ValueError as exc:
            return SetParametersResult(successful=False, reason=str(exc))
        return SetParametersResult(successful=True)

    def _on_camera_info(self, msg: CameraInfo) -> None:
        if msg.k[0] <= 0.0:
            return
        K = np.asarray(msg.k, dtype=np.float64).reshape(3, 3)
        D = np.asarray(msg.d, dtype=np.float64)
        w = int(msg.width) if msg.width > 0 else 640
        h = int(msg.height) if msg.height > 0 else 480
        key = (w, h, K.tobytes(), D.tobytes())
        if key != self._calib_key:
            self._calib_key = key
            self.K = K
            self.D = D
            self._frustum_bounds = compute_frustum_tangents(K, D, w, h)

    def _on_tracking_valid(self, msg: Bool) -> None:
        if not msg.data:
            self.sync_buffer.mark_tracking_lost("tracking_lost")
            self._invalidate_session()
            self._process_pending()

    def _on_pose(self, msg: PoseStamped) -> None:
        stamp_ns = _stamp_to_ns(msg.header.stamp)
        pos = (msg.pose.position.x, msg.pose.position.y, msg.pose.position.z)
        quat = (
            msg.pose.orientation.x,
            msg.pose.orientation.y,
            msg.pose.orientation.z,
            msg.pose.orientation.w,
        )
        T_world_cam = pose_to_se3(pos, quat)
        frame_id = (msg.header.frame_id or self.world_frame).strip() or self.world_frame
        self.sync_buffer.add_pose(stamp_ns, time.monotonic(), T_world_cam, frame_id)
        self._process_pending()

    def _on_occupancy_map(self, msg: OccupancyGrid) -> None:
        self._latest_map_msg = msg
        self._latest_adapter = OccupancyGridAdapter.from_ros_msg(
            msg, occupied_threshold=self.occupied_threshold
        )
        self._latest_surface = FlatSurfaceAdapter(ground_plane_z=float(msg.info.origin.position.z))
        self._map_frame_id = (msg.header.frame_id or self.world_frame).strip() or self.world_frame

        self._raw_map_stamp_s = float(_stamp_to_ns(msg.header.stamp)) * 1e-9
        self._map_rx_mono = time.monotonic()

    def _on_debug_image(self, msg: Image) -> None:
        self._latest_aruco_msg = msg

    def _on_seg_image(self, msg: Image) -> None:
        self._latest_seg_msg = msg

    def _on_image(self, msg: Image) -> None:
        stamp_ns = _stamp_to_ns(msg.header.stamp)
        self.pending_images.append((stamp_ns, time.monotonic(), msg))
        self._process_pending()

    def _on_reset(self, _req: Trigger.Request, resp: Trigger.Response) -> Trigger.Response:
        self._invalidate_session()
        resp.success = True
        resp.message = "Planificador ANDA V0.1 reiniciado."
        self.get_logger().info("Planificador ANDA V0.1 reiniciado por servicio.")
        return resp

    def _invalidate_session(self) -> None:
        self.motor.reiniciar()
        self._last_pose_stamp_s = None
        self._last_env_sello_s = 0.0
        self._last_lineas_mundo = []
        self._delete_all_markers()

    def _delete_all_markers(self) -> None:
        if not self.published_marker_ids:
            return
        markers = [
            Marker(
                header=Header(frame_id=self.world_frame),
                ns="anda",
                id=mid,
                action=Marker.DELETE,
            )
            for mid in sorted(self.published_marker_ids)
        ]
        self.markers_pub.publish(MarkerArray(markers=markers))
        self.published_marker_ids.clear()

    def _publish_world_markers(self, stamp_msg, frame_id: str, lineas: List[LineaMundo]) -> None:
        if not lineas:
            self._delete_all_markers()
            return
        markers = []
        active_ids: set[int] = set()
        r, g, b = self.color_rgb_norm
        lifetime_ns = int(self.pose_timeout_ms * 1_000_000)
        lifetime = Duration(nanoseconds=lifetime_ns).to_msg()

        for linea in lineas:
            active_ids.add(linea.id)
            m = Marker()
            m.header.frame_id = frame_id
            m.header.stamp = stamp_msg
            m.ns = "anda"
            m.id = linea.id
            m.type = Marker.LINE_LIST
            m.action = Marker.ADD
            m.pose.orientation.w = 1.0
            m.scale.x = linea.grosor_m
            m.color.r = float(r)
            m.color.g = float(g)
            m.color.b = float(b)
            m.color.a = float(np.clip(self.opacity * linea.opacidad, 0.0, 1.0))
            m.lifetime = lifetime
            m.points = [
                Point(x=float(linea.inicio[0]), y=float(linea.inicio[1]), z=float(linea.inicio[2])),
                Point(x=float(linea.fin[0]), y=float(linea.fin[1]), z=float(linea.fin[2])),
            ]
            markers.append(m)

        for mid in sorted(self.published_marker_ids - active_ids):
            markers.append(
                Marker(
                    header=Header(frame_id=frame_id),
                    ns="anda",
                    id=mid,
                    action=Marker.DELETE,
                )
            )
        self.markers_pub.publish(MarkerArray(markers=markers))
        self.published_marker_ids = active_ids

    def _evaluate_map(
        self, now_mono: float, pose_stamp_s: float
    ) -> Tuple[bool, str, Optional[float]]:
        if self._latest_adapter is None or self._latest_surface is None or self._map_rx_mono is None:
            return False, "waiting_map", None

        rx_age_ms = (now_mono - self._map_rx_mono) * 1000.0
        if rx_age_ms > self.map_timeout_ms:
            return False, "map_timeout", rx_age_ms

        if self._raw_map_stamp_s is not None:
            stamp_age_ms = (pose_stamp_s - self._raw_map_stamp_s) * 1000.0
            if stamp_age_ms > self.map_timeout_ms:
                return False, "map_stale", stamp_age_ms
            return True, "ok", max(rx_age_ms, max(0.0, stamp_age_ms))

        return True, "ok", rx_age_ms

    def _plan_and_render(
        self,
        img_msg: Image,
        T_world_cam: Optional[np.ndarray],
        frame_id: str,
        tracking_valid: bool,
        tracking_reason: str,
    ) -> None:
        t0 = time.perf_counter()
        now_mono = time.monotonic()
        stamp_ns = _stamp_to_ns(img_msg.header.stamp)
        pose_stamp_s = float(stamp_ns) * 1e-9

        bgr = self.bridge.imgmsg_to_cv2(img_msg, desired_encoding="bgr8")
        h, w = bgr.shape[:2]

        frustum_bounds = self._frustum_bounds
        if frustum_bounds is None and self.K is not None and float(self.K[0, 0]) > 0.0:
            frustum_bounds = compute_frustum_tangents(self.K, self.D, w, h)
            self._frustum_bounds = frustum_bounds

        calibrated = self.K is not None and float(self.K[0, 0]) > 0.0
        lineas_mundo: List[LineaMundo] = []
        status_code = "inactive"
        status_detail = tracking_reason
        map_age_ms: Optional[float] = None

        if T_world_cam is not None:
            self._last_cam_xyz = (float(T_world_cam[0, 3]), float(T_world_cam[1, 3]), float(T_world_cam[2, 3]))
            fwd_xy, yaw_deg = camera_forward_xy(T_world_cam)
            self._last_cam_fwd_xy = fwd_xy
            self._last_cam_yaw_deg = yaw_deg

        if not calibrated:
            status_code = "uncalibrated"
            status_detail = "sin_calibracion"
            self._invalidate_session()
        elif not tracking_valid or T_world_cam is None:
            status_code = "no_tracking"
            status_detail = tracking_reason or "sin_seguimiento"
            if tracking_reason != "pose_sync_timeout":
                self._invalidate_session()
            else:
                self._last_lineas_mundo = []
                self._delete_all_markers()
        else:
            map_ok, map_reason, map_age_ms = self._evaluate_map(now_mono, pose_stamp_s)
            if not map_ok:
                status_code = "waiting_map" if map_reason == "waiting_map" else "map_timeout"
                status_detail = map_reason
                self._invalidate_session()
            else:
                assert self._latest_adapter is not None
                assert self._latest_surface is not None
                raw_s = self._raw_map_stamp_s if self._raw_map_stamp_s is not None else pose_stamp_s
                env_sello = max(self._last_env_sello_s, min(pose_stamp_s, raw_s))
                self._last_env_sello_s = env_sello
                presentacion_s = max(self._last_presentacion_s, pose_stamp_s, env_sello)
                self._last_presentacion_s = presentacion_s

                pose_obj = extract_camera_pose(T_world_cam, frame_id, pose_stamp_s, valid=True)
                entorno_obj = Entorno(
                    marco=self._map_frame_id,
                    sello_s=env_sello,
                    mapa=self._latest_adapter,
                    superficie=self._latest_surface,
                )

                if self._last_pose_stamp_s is not None and pose_stamp_s <= self._last_pose_stamp_s:
                    plan_lineas = self.motor.visibles(presentacion_s)
                else:
                    self._last_pose_stamp_s = pose_stamp_s
                    plan_lineas = self.motor.actualizar(pose_obj, entorno_obj, presentacion_s=presentacion_s)

                for linea in plan_lineas:
                    if linea.opacidad <= 0.0:
                        continue
                    lm = linea_to_linea_mundo(linea)
                    if lm is not None:
                        lineas_mundo.append(lm)

                if lineas_mundo:
                    status_code = "active"
                    status_detail = "ok"
                else:
                    status_code = "no_safe_floor"
                    summary = self._latest_adapter.state_summary()
                    status_detail = "sin_suelo_libre" if summary["free"] == 0 else "sin_corredor_seguro"

        self._last_lineas_mundo = lineas_mundo
        self._last_status_code = status_code
        self._last_status_detail = status_detail
        self._last_map_age_ms = map_age_ms

        free_area_m2 = (
            float(self._latest_adapter.state_summary()["free_area_m2"])
            if self._latest_adapter is not None
            else 0.0
        )
        estilo_summary = (
            f"sep={self.estilo.separacion:.2f}m grosor={self.estilo.grosor * 100:.1f}cm"
        )

        aug_bgr, visible_count = render_v01_augmented_frame(
            bgr=bgr,
            lineas_mundo=lineas_mundo,
            tracking_valid=(status_code == "active"),
            T_world_cam=T_world_cam,
            K=self.K,
            D=self.D,
            color_bgr=self.color_bgr,
            opacity=self.opacity,
            mirror=self.mirror,
            show_hud=self.show_hud,
            show_axes=self.show_axes,
            axis_length=self.axis_length,
            z_near=self.z_near_m,
            samples_per_edge=self.subdivide_edges,
            frustum_bounds=frustum_bounds,
            status_code=status_code,
            status_detail=status_detail,
            free_area_m2=free_area_m2,
            estilo_summary=estilo_summary,
        )

        aug_rgb = cv2.cvtColor(aug_bgr, cv2.COLOR_BGR2RGB)
        aug_msg = self.bridge.cv2_to_imgmsg(aug_rgb, encoding="rgb8")
        aug_msg.header = img_msg.header
        self.aug_pub.publish(aug_msg)

        if status_code == "active" and lineas_mundo:
            self._publish_world_markers(img_msg.header.stamp, frame_id, lineas_mundo)
        else:
            self._delete_all_markers()

        process_ms = (time.perf_counter() - t0) * 1000.0
        self._last_visible_count = visible_count
        self._last_process_ms = process_ms
        self._frame_times.append(time.monotonic())

        fps = 0.0
        if len(self._frame_times) >= 2:
            span = self._frame_times[-1] - self._frame_times[0]
            if span > 1e-6:
                fps = (len(self._frame_times) - 1) / span

        self._publish_metrics(pose_stamp_s, frame_id, fps)

        state_pair = (status_code, status_detail)
        if state_pair != self._last_log_state:
            if status_code == "active":
                self.get_logger().info(
                    f"ANDA V0.1 ACTIVO ({visible_count}/{len(lineas_mundo)} líneas visibles, mirror={self.mirror})."
                )
            else:
                self.get_logger().warn(f"ANDA V0.1 sin líneas ({status_code}: {status_detail}).")
            self._last_log_state = state_pair

    def _publish_metrics(self, stamp_s: float, frame_id: str, fps: float) -> None:
        cpu_pct = float(self.process.cpu_percent(interval=None))
        rss_mb = float(self.process.memory_info().rss) / (1024.0 * 1024.0)
        cam_pos = None
        if self._last_cam_xyz is not None:
            cam_pos = {
                "x": round(self._last_cam_xyz[0], 3),
                "y": round(self._last_cam_xyz[1], 3),
                "z": round(self._last_cam_xyz[2], 3),
            }
        cells = self._latest_adapter.state_summary() if self._latest_adapter is not None else None
        payload = {
            "status": self._last_status_code,
            "reason": self._last_status_detail,
            "tracking_valid": self.sync_buffer.tracking_valid,
            "world_frame": frame_id,
            "stamp_sec": round(stamp_s, 6),
            "planned_lines": len(self._last_lineas_mundo),
            "visible_lines": self._last_visible_count,
            "mirror": self.mirror,
            "fuente_rumbo": self.ajustes.fuente_rumbo,
            "camera_position_m": cam_pos,
            "camera_yaw_deg": round(self._last_cam_yaw_deg, 1) if self._last_cam_yaw_deg is not None else None,
            "map_age_ms": round(self._last_map_age_ms, 1) if self._last_map_age_ms is not None else None,
            "map_cells": cells,
            "fps": round(fps, 2),
            "process_ms": round(self._last_process_ms, 2),
            "cpu_pct": round(cpu_pct, 1),
            "rss_mb": round(rss_mb, 2),
        }
        msg = String()
        msg.data = json.dumps(payload, separators=(",", ":"))
        self.metrics_pub.publish(msg)

    def _process_pending(self) -> None:
        now_mono = time.monotonic()
        live_valid, live_reason, _ = self.sync_buffer.get_live_pose(now_mono, self.pose_timeout_ms)

        if not live_valid:
            self._invalidate_session()
            while self.pending_images:
                _, _, img_msg = self.pending_images.popleft()
                self._plan_and_render(img_msg, None, self.world_frame, False, live_reason)
            return

        while self.pending_images:
            stamp_ns, arrival_mono, img_msg = self.pending_images[0]
            lookup = self.sync_buffer.lookup(
                target_stamp_ns=stamp_ns,
                max_sync_diff_ms=self.max_render_pose_diff_ms,
                max_interp_gap_ms=50.0,
                max_mask_lag_ms=500.0,
            )
            if lookup.matched and lookup.T_world_cam is not None:
                self.pending_images.popleft()
                self._plan_and_render(
                    img_msg, lookup.T_world_cam, lookup.frame_id or self.world_frame, True, "ok"
                )
                continue

            wait_ms = (now_mono - arrival_mono) * 1000.0
            if wait_ms >= self.pose_sync_wait_ms or len(self.pending_images) > 2:
                self.pending_images.popleft()
                self._plan_and_render(img_msg, None, self.world_frame, False, "pose_sync_timeout")
                continue
            break

    def _on_render_timer(self) -> None:
        self._process_pending()

    def _on_debug_timer(self) -> None:
        need_plan = self.plan_map_pub.get_subscription_count() > 0
        need_debug = self.debug_view_pub.get_subscription_count() > 0
        if not need_plan and not need_debug:
            return

        now_ros = self.get_clock().now().to_msg()
        status_text = f"{self._last_status_code} ({self._last_status_detail})"
        plan_bgr = render_plan_map_bgr(
            adapter=self._latest_adapter,
            lineas_mundo=self._last_lineas_mundo,
            camera_xyz=self._last_cam_xyz,
            camera_fwd_xy=self._last_cam_fwd_xy,
            tracking_valid=self.sync_buffer.tracking_valid,
            status_text=status_text,
            map_size_px=self.plan_map_size_px,
        )

        if need_plan:
            plan_rgb = cv2.cvtColor(plan_bgr, cv2.COLOR_BGR2RGB)
            plan_msg = self.bridge.cv2_to_imgmsg(plan_rgb, encoding="rgb8")
            plan_msg.header.stamp = now_ros
            plan_msg.header.frame_id = self.world_frame
            self.plan_map_pub.publish(plan_msg)

        if need_debug:
            seg_bgr = None
            if self._latest_seg_msg is not None:
                try:
                    seg_bgr = self.bridge.imgmsg_to_cv2(self._latest_seg_msg, desired_encoding="bgr8")
                except Exception:
                    seg_bgr = None
            aruco_bgr = None
            if self._latest_aruco_msg is not None:
                try:
                    aruco_bgr = self.bridge.imgmsg_to_cv2(self._latest_aruco_msg, desired_encoding="bgr8")
                except Exception:
                    aruco_bgr = None

            cam_txt = (
                f"Cam: ({self._last_cam_xyz[0]:+.2f}, {self._last_cam_xyz[1]:+.2f}, {self._last_cam_xyz[2]:+.2f}) m"
                if self._last_cam_xyz is not None
                else "Cam: sin pose"
            )
            yaw_txt = (
                f"Yaw: {self._last_cam_yaw_deg:+.1f} deg | Rumbo: {self.ajustes.fuente_rumbo}"
                if self._last_cam_yaw_deg is not None
                else f"Yaw: -- | Rumbo: {self.ajustes.fuente_rumbo}"
            )
            age_txt = f"{self._last_map_age_ms:.0f} ms" if self._last_map_age_ms is not None else "--"
            cells = self._latest_adapter.state_summary() if self._latest_adapter is not None else {}
            telemetry_lines = [
                (f"Estado: {self._last_status_code} ({self._last_status_detail})", (90, 240, 90) if self._last_status_code == "active" else (90, 210, 250)),
                (cam_txt, (230, 230, 230)),
                (yaw_txt, (230, 230, 230)),
                (f"Lineas: {self._last_visible_count} visibles / {len(self._last_lineas_mundo)} plan", (180, 255, 180)),
                (f"Suelo libre: {cells.get('free_area_m2', 0.0):.2f} m2 ({cells.get('free', 0)} celdas)", (195, 235, 195)),
                (f"Obs: {cells.get('obstacle', 0)}c | Par: {cells.get('wall', 0)}c | Per: {cells.get('person', 0)}c", (210, 210, 245)),
                (f"Ocl: {cells.get('occluded', 0)}c | Desc: {cells.get('unknown', 0)}c", (200, 200, 200)),
                (f"Edad mapa: {age_txt} (lim {self.map_timeout_ms:.0f} ms)", (185, 215, 235)),
                (f"Proceso V0.1: {self._last_process_ms:.1f} ms | Espejo: {'ON' if self.mirror else 'OFF'}", (220, 220, 220)),
                (f"Estilo: {self.estilo.cantidad}x {self.estilo.longitud:.2f}m | sep={self.estilo.separacion:.2f}m", (200, 200, 200)),
            ]
            debug_rgb = compose_debug_view_rgb(seg_bgr, aruco_bgr, plan_bgr, telemetry_lines)
            dbg_msg = self.bridge.cv2_to_imgmsg(debug_rgb, encoding="rgb8")
            dbg_msg.header.stamp = now_ros
            dbg_msg.header.frame_id = self.world_frame
            self.debug_view_pub.publish(dbg_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AndaV01Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

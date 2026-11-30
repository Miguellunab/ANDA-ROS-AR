"""Nodo ROS 2 para anclaje y proyección de líneas virtuales de ANDA sobre imágenes reales."""

from __future__ import annotations

from collections import deque
import json
import time
from typing import Any, Deque, Dict, Optional, Tuple

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import Point, PoseStamped
import numpy as np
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
from visualization_msgs.msg import Marker, MarkerArray

from anda_ar_lines.corredor_plano import EstiloLineas, LineaMundo, generar_lineas_mundo
from anda_ar_lines.proyeccion_ar import (
    compute_frustum_tangents,
    parse_hex_color_bgr,
    parse_hex_color_rgb_norm,
    pose_to_se3,
    render_augmented_frame,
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


class ArLinesNode(Node):
    """Consume imagen, calibración, pose y validez; proyecta líneas ancladas en mundo."""

    def __init__(self) -> None:
        super().__init__("anda_ar_lines")

        self.declare_parameter("grosor_cm", 6.7, _float_desc("Grosor de cada línea en cm", 1.0, 25.0))
        self.declare_parameter("longitud_m", 3.2, _float_desc("Longitud transversal máxima en m", 0.2, 6.0))
        self.declare_parameter("separacion_m", 0.64, _float_desc("Separación entre líneas en m", 0.2, 2.0))
        self.declare_parameter("cantidad", 8, _int_desc("Cantidad de líneas del corredor", 1, 20))
        self.declare_parameter("inicio_m", 0.56, _float_desc("Distancia inicial desde el marcador en m", 0.0, 5.0))
        self.declare_parameter("lateral_m", 0.0, _float_desc("Desplazamiento lateral del corredor en m", -3.0, 3.0))
        self.declare_parameter("elevacion_m", 0.0, _float_desc("Altura Z del plano en el mundo en m", -1.0, 1.0))
        self.declare_parameter("rumbo_deg", 0.0, _float_desc("Orientación del corredor en grados", -180.0, 180.0))
        self.declare_parameter("color", "#28dc28")
        self.declare_parameter("opacidad_pct", 75.0, _float_desc("Opacidad de las líneas en %", 0.0, 100.0))
        self.declare_parameter("mirror", False)
        self.declare_parameter("show_hud", True)
        self.declare_parameter("show_axes", False)
        self.declare_parameter("axis_length", 0.09, _float_desc("Longitud de los ejes en m", 0.01, 0.5))
        self.declare_parameter("z_near_m", 0.05, _float_desc("Plano cercano mínimo en m", 0.01, 0.5))
        self.declare_parameter("subdivide_edges", 8, _int_desc("Subdivisiones por borde de polígono", 1, 32))
        self.declare_parameter("pose_timeout_ms", 350.0, _float_desc("Vigencia máxima de pose en ms", 50.0, 2000.0))
        self.declare_parameter("pose_sync_wait_ms", 45.0, _float_desc("Espera máxima de pose sincronizada en ms", 0.0, 250.0))
        self.declare_parameter("world_frame", "marker_0")

        self.estilo = EstiloLineas()
        self.world_lines: list[LineaMundo] = []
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
        self.world_frame = "marker_0"

        self._sync_params()
        self.add_on_set_parameters_callback(self._on_set_parameters)

        self.bridge = CvBridge()
        self.K: Optional[np.ndarray] = None
        self.D: Optional[np.ndarray] = None
        self._calib_key: Optional[Tuple[int, int, bytes, bytes]] = None
        self._frustum_bounds: Optional[Tuple[float, float, float, float]] = None

        self.tracking_valid = False
        self.tracking_reason = "waiting_pose"
        self.last_pose_mono: Optional[float] = None
        self.poses_by_stamp: Dict[int, Tuple[np.ndarray, str, float]] = {}
        self.pending_images: Deque[Tuple[int, float, Image]] = deque(maxlen=8)
        self.published_marker_ids: set[int] = set()
        self._last_log_state: Optional[Tuple[bool, str]] = None

        sensor_qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
        info_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        reliable_qos = QoSProfile(depth=4, reliability=ReliabilityPolicy.RELIABLE)
        metrics_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        marker_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.create_subscription(Image, "/camera/image_raw", self._on_image, sensor_qos)
        self.create_subscription(CameraInfo, "/camera/camera_info", self._on_camera_info, info_qos)
        self.create_subscription(PoseStamped, "/anda/camera_pose", self._on_pose, reliable_qos)
        self.create_subscription(Bool, "/anda/tracking_valid", self._on_tracking_valid, reliable_qos)

        self.aug_pub = self.create_publisher(Image, "/anda/image_augmented", info_qos)
        self.markers_pub = self.create_publisher(MarkerArray, "/anda/lineas", marker_qos)
        self.metrics_pub = self.create_publisher(String, "/anda/lines_metrics", metrics_qos)

        self.create_timer(0.015, self._on_timer)

        self.get_logger().info(
            f"Anclaje de líneas listo: {self.estilo.cantidad} líneas, "
            f"long={self.estilo.longitud_m:.2f} m, sep={self.estilo.separacion_m:.2f} m, "
            f"grosor={self.estilo.grosor_m * 100:.1f} cm, color={self.color_hex}, "
            f"mirror={self.mirror}"
        )

    def _read_merged_params(self, overrides: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        names = [
            "grosor_cm",
            "longitud_m",
            "separacion_m",
            "cantidad",
            "inicio_m",
            "lateral_m",
            "elevacion_m",
            "rumbo_deg",
            "color",
            "opacidad_pct",
            "mirror",
            "show_hud",
            "show_axes",
            "axis_length",
            "z_near_m",
            "subdivide_edges",
            "pose_timeout_ms",
            "pose_sync_wait_ms",
            "world_frame",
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
        world_frame = str(cfg["world_frame"]).strip()
        if not world_frame:
            raise ValueError("world_frame no puede estar vacío.")

        nuevo_estilo = EstiloLineas(
            grosor_m=float(cfg["grosor_cm"]) / 100.0,
            longitud_m=float(cfg["longitud_m"]),
            separacion_m=float(cfg["separacion_m"]),
            cantidad=int(cfg["cantidad"]),
            inicio_m=float(cfg["inicio_m"]),
            lateral_m=float(cfg["lateral_m"]),
            elevacion_m=float(cfg["elevacion_m"]),
            rumbo_deg=float(cfg["rumbo_deg"]),
        )
        if nuevo_estilo != self.estilo or not self.world_lines:
            self.estilo = nuevo_estilo
            self.world_lines = generar_lineas_mundo(self.estilo)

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
        self.world_frame = world_frame

    def _on_set_parameters(self, params) -> SetParametersResult:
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
            self.tracking_valid = False
            self.tracking_reason = "tracking_lost"
            self.poses_by_stamp.clear()
            self._delete_all_markers()
            self._process_pending()

    def _on_pose(self, msg: PoseStamped) -> None:
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        pos = (msg.pose.position.x, msg.pose.position.y, msg.pose.position.z)
        quat = (
            msg.pose.orientation.x,
            msg.pose.orientation.y,
            msg.pose.orientation.z,
            msg.pose.orientation.w,
        )
        T_world_cam = pose_to_se3(pos, quat)
        now = time.monotonic()
        self.poses_by_stamp[stamp_ns] = (T_world_cam, msg.header.frame_id or self.world_frame, now)
        if len(self.poses_by_stamp) > 16:
            oldest_key = min(self.poses_by_stamp)
            self.poses_by_stamp.pop(oldest_key, None)
        self.last_pose_mono = now
        self.tracking_valid = True
        self.tracking_reason = "ok"
        self._process_pending()

    def _on_image(self, msg: Image) -> None:
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        self.pending_images.append((stamp_ns, time.monotonic(), msg))
        self._process_pending()

    def _on_timer(self) -> None:
        self._process_pending()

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

    def _publish_world_markers(self, stamp_msg, frame_id: str) -> None:
        markers = []
        active_ids: set[int] = set()
        r, g, b = self.color_rgb_norm
        lifetime_ns = int(self.pose_timeout_ms * 1_000_000)
        lifetime = Duration(nanoseconds=lifetime_ns).to_msg()

        for linea in self.world_lines:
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
            m.color.a = float(self.opacity * linea.opacidad)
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

    def _render_and_publish(
        self,
        msg: Image,
        T_world_cam: Optional[np.ndarray],
        frame_id: str,
        valid: bool,
        reason: str,
    ) -> None:
        t_start = time.perf_counter()
        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        h, w = bgr.shape[:2]

        frustum_bounds = self._frustum_bounds
        if frustum_bounds is None and self.K is not None and float(self.K[0, 0]) > 0.0:
            frustum_bounds = compute_frustum_tangents(self.K, self.D, w, h)
            self._frustum_bounds = frustum_bounds

        if self.K is None or float(self.K[0, 0]) <= 0.0:
            valid_eff = False
            reason_eff = "uncalibrated"
        else:
            valid_eff = valid
            reason_eff = reason

        aug_bgr, visible_count = render_augmented_frame(
            bgr=bgr,
            lineas=self.world_lines,
            estilo=self.estilo,
            tracking_valid=valid_eff,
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
            status_reason=reason_eff,
        )

        aug_rgb = cv2.cvtColor(aug_bgr, cv2.COLOR_BGR2RGB)
        aug_msg = self.bridge.cv2_to_imgmsg(aug_rgb, encoding="rgb8")
        aug_msg.header = msg.header
        self.aug_pub.publish(aug_msg)

        if valid_eff and T_world_cam is not None:
            self._publish_world_markers(msg.header.stamp, frame_id)
        else:
            self._delete_all_markers()

        process_ms = (time.perf_counter() - t_start) * 1000.0
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        metrics = {
            "valid": valid_eff,
            "reason": reason_eff,
            "stamp_sec": round(stamp_ns * 1e-9, 6),
            "visible_lines": visible_count,
            "total_lines": len(self.world_lines),
            "mirror": self.mirror,
            "world_frame": frame_id if valid_eff else self.world_frame,
            "estilo": {
                "grosor_cm": round(self.estilo.grosor_m * 100.0, 2),
                "longitud_m": round(self.estilo.longitud_m, 3),
                "separacion_m": round(self.estilo.separacion_m, 3),
                "cantidad": self.estilo.cantidad,
                "inicio_m": round(self.estilo.inicio_m, 3),
                "lateral_m": round(self.estilo.lateral_m, 3),
                "elevacion_m": round(self.estilo.elevacion_m, 3),
                "rumbo_deg": round(self.estilo.rumbo_deg, 2),
            },
            "process_ms": round(process_ms, 2),
        }
        metrics_msg = String()
        metrics_msg.data = json.dumps(metrics, separators=(",", ":"))
        self.metrics_pub.publish(metrics_msg)

        state = (valid_eff, reason_eff)
        if state != self._last_log_state:
            if valid_eff:
                self.get_logger().info(
                    f"Anclaje ACTIVO ({visible_count}/{len(self.world_lines)} líneas visibles, mirror={self.mirror})."
                )
            else:
                self.get_logger().warn(f"Anclaje INACTIVO ({reason_eff}); líneas ocultas.")
            self._last_log_state = state

    def _process_pending(self) -> None:
        now = time.monotonic()
        if (
            self.tracking_valid
            and self.last_pose_mono is not None
            and (now - self.last_pose_mono) * 1000.0 > self.pose_timeout_ms
        ):
            self.tracking_valid = False
            self.tracking_reason = "pose_timeout"
            self.poses_by_stamp.clear()
            self._delete_all_markers()

        while self.pending_images:
            stamp_ns, arrival_mono, img_msg = self.pending_images[0]
            pose_entry = self.poses_by_stamp.get(stamp_ns)

            if pose_entry is not None and self.tracking_valid:
                self.pending_images.popleft()
                T_world_cam, frame_id, _ = pose_entry
                for old_stamp in [k for k in self.poses_by_stamp if k <= stamp_ns]:
                    self.poses_by_stamp.pop(old_stamp, None)
                self._render_and_publish(img_msg, T_world_cam, frame_id, True, "ok")
                continue

            if not self.tracking_valid or self.K is None or float(self.K[0, 0]) <= 0.0:
                self.pending_images.popleft()
                self._render_and_publish(img_msg, None, self.world_frame, False, self.tracking_reason)
                continue

            wait_ms = (now - arrival_mono) * 1000.0
            if wait_ms >= self.pose_sync_wait_ms or len(self.pending_images) > 2:
                self.pending_images.popleft()
                self._render_and_publish(img_msg, None, self.world_frame, False, "pose_sync_timeout")
                continue

            break


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ArLinesNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

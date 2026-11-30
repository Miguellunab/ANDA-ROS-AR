"""Nodo ROS 2 de reconstrucción métrica del suelo y visualización en vista superior."""

from __future__ import annotations

import json
import os
import time
from typing import Optional, Tuple

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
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
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from anda_ar_floor.floor_geometry import (
    CLASS_FLOOR_DEFAULT,
    RayTable,
    build_ray_table,
    camera_forward_xy,
    project_camera_fov_on_ground,
    project_floor_pixels_to_ground,
)
from anda_ar_floor.floor_grid import MetricFloorGrid
from anda_ar_floor.map_renderer import TopDownRenderState, render_top_down_map_rgb
from anda_ar_floor.pose_sync import PoseSyncBuffer, pose_to_se3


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


class FloorMapNode(Node):
    """Fusiona máscara semántica, CameraInfo y pose 6DoF en un mapa métrico del suelo."""

    _STATIC_PARAMS = frozenset(
        {
            "mask_topic",
            "camera_info_topic",
            "pose_topic",
            "tracking_valid_topic",
            "world_frame",
            "map_width_m",
            "map_height_m",
            "map_resolution_m",
            "map_origin_x_m",
            "map_origin_y_m",
            "map_image_size_px",
            "render_fps",
            "pose_history_size",
        }
    )

    def __init__(self) -> None:
        super().__init__("anda_ar_floor")

        self.declare_parameter("mask_topic", "/anda/semantic_mask")
        self.declare_parameter("camera_info_topic", "/camera/camera_info")
        self.declare_parameter("pose_topic", "/anda/camera_pose")
        self.declare_parameter("tracking_valid_topic", "/anda/tracking_valid")
        self.declare_parameter("world_frame", "marker_0")
        self.declare_parameter("marker_size_m", 0.15, _float_desc("Tamaño del marcador origen en m", 0.02, 1.0))

        self.declare_parameter("ground_plane_z", 0.0, _float_desc("Altura Z del plano del suelo en m", -2.0, 2.0))
        self.declare_parameter("floor_class_id", CLASS_FLOOR_DEFAULT, _int_desc("ID de clase suelo en máscara", 0, 255))
        self.declare_parameter("sample_stride", 2, _int_desc("Submuestreo espacial de píxeles", 1, 8))
        self.declare_parameter("floor_erode_px", 4, _int_desc("Erosión morfológica del borde de suelo en px", 0, 20))
        self.declare_parameter("mask_is_undistorted", False)
        self.declare_parameter("min_camera_height_m", 0.08, _float_desc("Altura mínima cámara-suelo en m", 0.02, 2.0))
        self.declare_parameter("min_grazing_angle_deg", 6.0, _float_desc("Ángulo mínimo bajo el horizonte en grados", 1.0, 45.0))
        self.declare_parameter("min_range_m", 0.15, _float_desc("Distancia mínima de proyección 3D en m", 0.05, 2.0))
        self.declare_parameter("max_range_m", 3.5, _float_desc("Distancia máxima de proyección 3D en m", 0.5, 10.0))

        self.declare_parameter("map_width_m", 6.0, _float_desc("Ancho del mapa local en m", 1.0, 20.0))
        self.declare_parameter("map_height_m", 6.0, _float_desc("Alto del mapa local en m", 1.0, 20.0))
        self.declare_parameter("map_resolution_m", 0.05, _float_desc("Resolución métrica de celda en m", 0.01, 0.25))
        self.declare_parameter("map_origin_x_m", -3.0, _float_desc("Origen X del mapa en mundo", -20.0, 20.0))
        self.declare_parameter("map_origin_y_m", -2.0, _float_desc("Origen Y del mapa en mundo", -20.0, 20.0))
        self.declare_parameter("min_confirm_hits", 2, _int_desc("Observaciones mínimas para confirmar celda", 1, 20))
        self.declare_parameter("min_pixels_per_cell", 1, _int_desc("Píxeles mínimos por celda en un frame", 1, 50))
        self.declare_parameter("max_cell_hits", 20, _int_desc("Límite de acumulación por celda", 2, 200))

        self.declare_parameter("pose_history_size", 120, _int_desc("Capacidad del buffer temporal de poses", 10, 1000))
        self.declare_parameter("max_sync_diff_ms", 20.0, _float_desc("Diferencia máxima máscara-pose en ms", 1.0, 200.0))
        self.declare_parameter("max_interp_gap_ms", 50.0, _float_desc("Brecha máxima para interpolación SE(3) en ms", 5.0, 300.0))
        self.declare_parameter("max_mask_lag_ms", 600.0, _float_desc("Retraso máximo tolerable de máscara en ms", 50.0, 5000.0))
        self.declare_parameter("pose_sync_wait_ms", 40.0, _float_desc("Espera máxima para pose futura en ms", 0.0, 250.0))
        self.declare_parameter("pose_timeout_ms", 350.0, _float_desc("Caducidad de pose en vivo en ms", 50.0, 3000.0))

        self.declare_parameter("render_fps", 15.0, _float_desc("Frecuencia de render del mapa 2D", 1.0, 60.0))
        self.declare_parameter("map_image_size_px", 600, _int_desc("Tamaño del lienzo cuadrado del mapa", 320, 1200))

        self.mask_topic = str(self.get_parameter("mask_topic").value)
        self.camera_info_topic = str(self.get_parameter("camera_info_topic").value)
        self.pose_topic = str(self.get_parameter("pose_topic").value)
        self.tracking_valid_topic = str(self.get_parameter("tracking_valid_topic").value)
        self.world_frame = str(self.get_parameter("world_frame").value).strip() or "marker_0"
        self.marker_size_m = float(self.get_parameter("marker_size_m").value)

        self.ground_plane_z = float(self.get_parameter("ground_plane_z").value)
        self.floor_class_id = int(self.get_parameter("floor_class_id").value)
        self.sample_stride = int(self.get_parameter("sample_stride").value)
        self.floor_erode_px = int(self.get_parameter("floor_erode_px").value)
        self.mask_is_undistorted = bool(self.get_parameter("mask_is_undistorted").value)
        self.min_camera_height_m = float(self.get_parameter("min_camera_height_m").value)
        self.min_grazing_angle_deg = float(self.get_parameter("min_grazing_angle_deg").value)
        self.min_range_m = float(self.get_parameter("min_range_m").value)
        self.max_range_m = float(self.get_parameter("max_range_m").value)

        self.max_sync_diff_ms = float(self.get_parameter("max_sync_diff_ms").value)
        self.max_interp_gap_ms = float(self.get_parameter("max_interp_gap_ms").value)
        self.max_mask_lag_ms = float(self.get_parameter("max_mask_lag_ms").value)
        self.pose_sync_wait_ms = float(self.get_parameter("pose_sync_wait_ms").value)
        self.pose_timeout_ms = float(self.get_parameter("pose_timeout_ms").value)
        self.render_fps = float(self.get_parameter("render_fps").value)
        self.map_image_size_px = int(self.get_parameter("map_image_size_px").value)

        self.grid = MetricFloorGrid(
            width_m=float(self.get_parameter("map_width_m").value),
            height_m=float(self.get_parameter("map_height_m").value),
            resolution_m=float(self.get_parameter("map_resolution_m").value),
            origin_x=float(self.get_parameter("map_origin_x_m").value),
            origin_y=float(self.get_parameter("map_origin_y_m").value),
            min_confirm_hits=int(self.get_parameter("min_confirm_hits").value),
            min_pixels_per_cell=int(self.get_parameter("min_pixels_per_cell").value),
            max_cell_hits=int(self.get_parameter("max_cell_hits").value),
        )
        self.sync_buffer = PoseSyncBuffer(
            max_entries=int(self.get_parameter("pose_history_size").value)
        )

        self.add_on_set_parameters_callback(self._on_set_parameters)

        self.bridge = CvBridge()
        self.process = psutil.Process(os.getpid())
        self.process.cpu_percent(interval=None)

        self.K: Optional[np.ndarray] = None
        self.D: Optional[np.ndarray] = None
        self.calib_w: int = 0
        self.calib_h: int = 0
        self._calib_key: Optional[Tuple[int, int, bytes, bytes]] = None
        self._ray_table: Optional[RayTable] = None

        self._pending_mask: Optional[Tuple[int, float, Image]] = None
        self._last_sync_mode: str = "waiting"
        self._last_sync_reason: str = "waiting_mask"
        self._last_sync_error_ms: Optional[float] = None
        self._last_mask_lag_ms: Optional[float] = None
        self._last_process_ms: float = 0.0
        self._last_projected_points: int = 0
        self._last_cam_xyz: Optional[Tuple[float, float, float]] = None
        self._last_cam_fwd_xy: Optional[Tuple[float, float]] = None
        self._last_cam_yaw_deg: Optional[float] = None

        self._masks_received: int = 0
        self._masks_projected: int = 0
        self._masks_rejected_sync: int = 0
        self._masks_rejected_geom: int = 0
        self._last_log_tracking: Optional[bool] = None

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

        self.create_subscription(Image, self.mask_topic, self._on_mask, sensor_qos)
        self.create_subscription(CameraInfo, self.camera_info_topic, self._on_camera_info, info_qos)
        self.create_subscription(PoseStamped, self.pose_topic, self._on_pose, pose_qos)
        self.create_subscription(Bool, self.tracking_valid_topic, self._on_tracking_valid, valid_qos)

        self.map_image_pub = self.create_publisher(Image, "/anda/floor_map_image", info_qos)
        self.occ_grid_pub = self.create_publisher(OccupancyGrid, "/anda/floor_map", map_qos)
        self.points_pub = self.create_publisher(PointCloud2, "/anda/floor_points", info_qos)
        self.metrics_pub = self.create_publisher(String, "/anda/floor_metrics", metrics_qos)

        self.reset_srv = self.create_service(Trigger, "/anda/reset_floor_map", self._on_reset_map)

        self._publish_occupancy_grid(self.get_clock().now().to_msg())
        self.create_timer(1.0 / max(1.0, self.render_fps), self._on_timer)

        self.get_logger().info(
            f"anda_ar_floor listo | mapa={self.grid.width_m:.1f}x{self.grid.height_m:.1f}m "
            f"({self.grid.resolution_m*100:.0f}cm, {self.grid.cols}x{self.grid.rows}), "
            f"mundo={self.world_frame}, mask={self.mask_topic}, pose={self.pose_topic}"
        )

    def _on_set_parameters(self, params) -> SetParametersResult:
        for p in params:
            if p.name in self._STATIC_PARAMS:
                return SetParametersResult(
                    successful=False,
                    reason=f"El parámetro '{p.name}' es estático al arranque; reinicia el nodo para cambiarlo.",
                )
        for p in params:
            name, val = p.name, p.value
            if name == "marker_size_m":
                self.marker_size_m = float(val)
            elif name == "ground_plane_z":
                self.ground_plane_z = float(val)
            elif name == "floor_class_id":
                self.floor_class_id = int(val)
            elif name == "sample_stride":
                self.sample_stride = int(val)
                self._ray_table = None
            elif name == "floor_erode_px":
                self.floor_erode_px = int(val)
            elif name == "mask_is_undistorted":
                self.mask_is_undistorted = bool(val)
                self._ray_table = None
            elif name == "min_camera_height_m":
                self.min_camera_height_m = float(val)
            elif name == "min_grazing_angle_deg":
                self.min_grazing_angle_deg = float(val)
            elif name == "min_range_m":
                self.min_range_m = float(val)
            elif name == "max_range_m":
                self.max_range_m = float(val)
            elif name == "min_confirm_hits":
                self.grid.min_confirm_hits = max(1, int(val))
            elif name == "min_pixels_per_cell":
                self.grid.min_pixels_per_cell = max(1, int(val))
            elif name == "max_cell_hits":
                self.grid.max_cell_hits = max(self.grid.min_confirm_hits, int(val))
            elif name == "max_sync_diff_ms":
                self.max_sync_diff_ms = float(val)
            elif name == "max_interp_gap_ms":
                self.max_interp_gap_ms = float(val)
            elif name == "max_mask_lag_ms":
                self.max_mask_lag_ms = float(val)
            elif name == "pose_sync_wait_ms":
                self.pose_sync_wait_ms = float(val)
            elif name == "pose_timeout_ms":
                self.pose_timeout_ms = float(val)
        return SetParametersResult(successful=True)

    def _on_camera_info(self, msg: CameraInfo) -> None:
        if msg.k[0] <= 0.0 or msg.k[4] <= 0.0:
            return
        K = np.asarray(msg.k, dtype=np.float64).reshape(3, 3)
        D = np.asarray(msg.d, dtype=np.float64).reshape(-1)
        w = int(msg.width) if msg.width > 0 else 640
        h = int(msg.height) if msg.height > 0 else 480
        key = (w, h, K.tobytes(), D.tobytes())
        if key != self._calib_key:
            self._calib_key = key
            self.K = K
            self.D = D
            self.calib_w = w
            self.calib_h = h
            self._ray_table = None

    def _on_tracking_valid(self, msg: Bool) -> None:
        if not msg.data:
            self.sync_buffer.mark_tracking_lost("tracking_lost")
            self.grid.clear_last_seen()
            self._process_pending_mask()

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
        frame_id = msg.header.frame_id or self.world_frame
        self.sync_buffer.add_pose(stamp_ns, time.monotonic(), T_world_cam, frame_id)
        self.grid.record_camera_position(pos[0], pos[1])
        self._process_pending_mask()

    def _on_mask(self, msg: Image) -> None:
        self._masks_received += 1
        stamp_ns = _stamp_to_ns(msg.header.stamp)
        self._pending_mask = (stamp_ns, time.monotonic(), msg)
        self._process_pending_mask()

    def _on_reset_map(self, _req: Trigger.Request, resp: Trigger.Response) -> Trigger.Response:
        self.grid.reset()
        self._last_projected_points = 0
        self._publish_occupancy_grid(self.get_clock().now().to_msg())
        resp.success = True
        resp.message = "Mapa métrico del suelo reiniciado."
        self.get_logger().info("Mapa métrico del suelo reiniciado por servicio.")
        return resp

    def _ensure_ray_table(self, width: int, height: int) -> Optional[RayTable]:
        if self.K is None:
            return None
        D_arr = (
            np.zeros(5, dtype=np.float64)
            if self.D is None or len(self.D) == 0
            else self.D
        )
        expected_key = (
            int(width),
            int(height),
            max(1, int(self.sample_stride)),
            bool(self.mask_is_undistorted),
            self.K.tobytes(),
            D_arr.tobytes(),
        )
        if self._ray_table is None or self._ray_table.calib_key != expected_key:
            self._ray_table = build_ray_table(
                K=self.K,
                D=D_arr,
                width=width,
                height=height,
                sample_stride=self.sample_stride,
                mask_is_undistorted=self.mask_is_undistorted,
            )
        return self._ray_table

    def _publish_occupancy_grid(self, stamp_msg) -> None:
        msg = OccupancyGrid()
        msg.header.stamp = stamp_msg
        msg.header.frame_id = self.world_frame
        msg.info.resolution = float(self.grid.resolution_m)
        msg.info.width = int(self.grid.cols)
        msg.info.height = int(self.grid.rows)
        msg.info.origin.position.x = float(self.grid.origin_x)
        msg.info.origin.position.y = float(self.grid.origin_y)
        msg.info.origin.position.z = float(self.ground_plane_z)
        msg.info.origin.orientation.w = 1.0
        msg.data = self.grid.to_occupancy_grid_data()
        self.occ_grid_pub.publish(msg)

    def _publish_point_cloud(self, stamp_msg, points_xyz: np.ndarray) -> None:
        if self.points_pub.get_subscription_count() == 0:
            return
        pts = np.ascontiguousarray(points_xyz, dtype=np.float32)
        cloud = PointCloud2()
        cloud.header.stamp = stamp_msg
        cloud.header.frame_id = self.world_frame
        cloud.height = 1
        cloud.width = int(len(pts))
        cloud.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        cloud.is_bigendian = False
        cloud.point_step = 12
        cloud.row_step = 12 * cloud.width
        cloud.is_dense = True
        cloud.data = pts.tobytes()
        self.points_pub.publish(cloud)

    def _process_pending_mask(self) -> None:
        if self._pending_mask is None:
            return

        stamp_ns, arrival_mono, mask_msg = self._pending_mask
        now_mono = time.monotonic()

        if self.K is None:
            self._pending_mask = None
            self.grid.clear_last_seen()
            self._last_sync_mode = "rejected"
            self._last_sync_reason = "uncalibrated"
            self._last_sync_error_ms = None
            self._last_mask_lag_ms = None
            self._masks_rejected_sync += 1
            return

        lookup = self.sync_buffer.lookup(
            target_stamp_ns=stamp_ns,
            max_sync_diff_ms=self.max_sync_diff_ms,
            max_interp_gap_ms=self.max_interp_gap_ms,
            max_mask_lag_ms=self.max_mask_lag_ms,
        )

        if not lookup.matched:
            latest_ns = self.sync_buffer.latest_stamp_ns()
            waited_ms = (now_mono - arrival_mono) * 1000.0
            waiting_for_pose = (
                self.sync_buffer.tracking_valid
                and (latest_ns is None or stamp_ns > latest_ns)
                and waited_ms < self.pose_sync_wait_ms
            )
            if waiting_for_pose:
                return

            self._pending_mask = None
            self.grid.clear_last_seen()
            self._last_sync_mode = lookup.mode
            self._last_sync_reason = lookup.reason
            self._last_sync_error_ms = lookup.sync_error_ms
            self._last_mask_lag_ms = lookup.mask_lag_ms
            self._last_projected_points = 0
            self._masks_rejected_sync += 1
            return

        self._pending_mask = None
        t0 = time.perf_counter()

        try:
            mask_img = self.bridge.imgmsg_to_cv2(mask_msg, desired_encoding="mono8")
        except Exception as exc:
            self.get_logger().warn(f"Error leyendo máscara semántica: {exc}")
            self._masks_rejected_geom += 1
            return

        h, w = mask_img.shape[:2]
        ray_table = self._ensure_ray_table(w, h)
        if ray_table is None:
            return

        proj = project_floor_pixels_to_ground(
            mask=mask_img,
            ray_table=ray_table,
            T_world_cam=lookup.T_world_cam,
            ground_plane_z=self.ground_plane_z,
            floor_class_id=self.floor_class_id,
            erode_px=self.floor_erode_px,
            min_camera_height_m=self.min_camera_height_m,
            min_grazing_angle_deg=self.min_grazing_angle_deg,
            min_range_m=self.min_range_m,
            max_range_m=self.max_range_m,
        )

        self._last_sync_mode = lookup.mode
        self._last_sync_reason = proj.reason if proj.valid else proj.reason
        self._last_sync_error_ms = lookup.sync_error_ms
        self._last_mask_lag_ms = lookup.mask_lag_ms

        if not proj.valid:
            self.grid.clear_last_seen()
            self._last_projected_points = 0
            self._masks_rejected_geom += 1
            self._last_process_ms = (time.perf_counter() - t0) * 1000.0
            return

        self.grid.update(proj.points_xyz)
        self._masks_projected += 1
        self._last_projected_points = proj.projected_points
        self._last_process_ms = (time.perf_counter() - t0) * 1000.0

        self._publish_occupancy_grid(mask_msg.header.stamp)
        self._publish_point_cloud(mask_msg.header.stamp, proj.points_xyz)

    def _on_timer(self) -> None:
        self._process_pending_mask()

        now_mono = time.monotonic()
        live_valid, live_reason, live_sample = self.sync_buffer.get_live_pose(
            now_mono, self.pose_timeout_ms
        )

        if live_valid != self._last_log_tracking:
            if live_valid:
                self.get_logger().info("Seguimiento 6DoF ACTIVO para reconstrucción de suelo.")
            else:
                self.get_logger().warn(
                    f"Seguimiento 6DoF INACTIVO ({live_reason}); el mapa conserva su referencia."
                )
            self._last_log_tracking = live_valid

        fov_poly = None
        if live_valid and live_sample is not None:
            T = live_sample.T_world_cam
            self._last_cam_xyz = (float(T[0, 3]), float(T[1, 3]), float(T[2, 3]))
            fwd_xy, yaw_deg = camera_forward_xy(T)
            self._last_cam_fwd_xy = fwd_xy
            self._last_cam_yaw_deg = yaw_deg
            if self.K is not None and self.calib_w > 0 and self.calib_h > 0:
                fov_poly = project_camera_fov_on_ground(
                    K=self.K,
                    D=self.D,
                    width=self.calib_w,
                    height=self.calib_h,
                    T_world_cam=T,
                    ground_plane_z=self.ground_plane_z,
                    min_camera_height_m=self.min_camera_height_m,
                    min_grazing_angle_deg=self.min_grazing_angle_deg,
                    max_range_m=self.max_range_m,
                    mask_is_undistorted=self.mask_is_undistorted,
                )
        else:
            self.grid.clear_last_seen()

        render_state = TopDownRenderState(
            tracking_valid=live_valid,
            tracking_reason=live_reason,
            world_frame=self.world_frame,
            camera_xyz=self._last_cam_xyz,
            camera_forward_xy=self._last_cam_fwd_xy,
            camera_yaw_deg=self._last_cam_yaw_deg,
            fov_polygon_xy=fov_poly,
            sync_mode=self._last_sync_mode,
            sync_reason=self._last_sync_reason,
            sync_error_ms=self._last_sync_error_ms,
            mask_lag_ms=self._last_mask_lag_ms,
            marker_size_m=self.marker_size_m,
        )

        map_rgb = render_top_down_map_rgb(
            grid=self.grid,
            state=render_state,
            map_size_px=self.map_image_size_px,
        )
        now_ros = self.get_clock().now().to_msg()
        img_msg = self.bridge.cv2_to_imgmsg(map_rgb, encoding="rgb8")
        img_msg.header.stamp = now_ros
        img_msg.header.frame_id = self.world_frame
        self.map_image_pub.publish(img_msg)

        cpu_pct = float(self.process.cpu_percent(interval=None))
        rss_mb = float(self.process.memory_info().rss) / (1024.0 * 1024.0)
        cam_pos_dict = None
        if self._last_cam_xyz is not None:
            cam_pos_dict = {
                "x": round(self._last_cam_xyz[0], 3),
                "y": round(self._last_cam_xyz[1], 3),
                "z": round(self._last_cam_xyz[2], 3),
            }

        payload = {
            "tracking_valid": live_valid,
            "tracking_reason": live_reason,
            "world_frame": self.world_frame,
            "calibrated": self.K is not None,
            "sync_mode": self._last_sync_mode,
            "sync_reason": self._last_sync_reason,
            "sync_error_ms": round(self._last_sync_error_ms, 2) if self._last_sync_error_ms is not None else None,
            "mask_lag_ms": round(self._last_mask_lag_ms, 2) if self._last_mask_lag_ms is not None else None,
            "camera_position_m": cam_pos_dict,
            "camera_yaw_deg": round(self._last_cam_yaw_deg, 1) if self._last_cam_yaw_deg is not None else None,
            "confirmed_cells": self.grid.confirmed_cell_count(),
            "current_cells": self.grid.current_cell_count(),
            "confirmed_area_m2": round(self.grid.confirmed_area_m2(), 3),
            "current_area_m2": round(self.grid.current_area_m2(), 3),
            "unknown_ratio": round(self.grid.unknown_ratio(), 4),
            "last_projected_points": self._last_projected_points,
            "masks_received": self._masks_received,
            "masks_projected": self._masks_projected,
            "masks_rejected_sync": self._masks_rejected_sync,
            "masks_rejected_geom": self._masks_rejected_geom,
            "pose_buffer_len": len(self.sync_buffer),
            "process_ms": round(self._last_process_ms, 2),
            "cpu_pct": round(cpu_pct, 1),
            "rss_mb": round(rss_mb, 2),
        }
        metrics_msg = String()
        metrics_msg.data = json.dumps(payload, separators=(",", ":"))
        self.metrics_pub.publish(metrics_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FloorMapNode()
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

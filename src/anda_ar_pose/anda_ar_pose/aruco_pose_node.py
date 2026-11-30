"""Nodo ROS 2 para detección ArUco, ejes 3D y estimación de pose en tiempo real."""

from __future__ import annotations

from dataclasses import dataclass
import json
import time
from typing import Any, Dict, Optional, Tuple

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, TransformStamped
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, String
from tf2_ros import TransformBroadcaster

from anda_ar_pose.aruco_math import (
    OneEuroFilterSE3,
    T_to_rvec_tvec,
    create_aruco_detector,
    create_detector_parameters,
    detect_markers_compat,
    estimate_marker_pose,
    get_dictionary,
    invert_se3,
    rotmat_to_euler_xyz_deg,
    rotmat_to_quat_xyzw,
)


@dataclass
class TrackingResult:
    """Resultado por fotograma de la estimación de pose ArUco."""

    valid: bool
    reason: str
    marker_id: int
    world_frame: str
    child_frame_id: str
    stamp_sec: float
    position_m: Optional[Tuple[float, float, float]]
    distance_m: Optional[float]
    euler_deg: Optional[Tuple[float, float, float]]
    quaternion_xyzw: Optional[Tuple[float, float, float, float]]
    reproj_error_px: Optional[float]
    ippe_ratio: Optional[float]
    process_ms: float
    debug_bgr: Optional[np.ndarray]

    def to_metrics_dict(self) -> Dict[str, Any]:
        """Serializa las métricas del fotograma a un diccionario compatible con JSON."""
        pos = None
        if self.position_m is not None:
            pos = {
                "x": round(self.position_m[0], 4),
                "y": round(self.position_m[1], 4),
                "z": round(self.position_m[2], 4),
            }
        euler = None
        if self.euler_deg is not None:
            euler = {
                "roll": round(self.euler_deg[0], 2),
                "pitch": round(self.euler_deg[1], 2),
                "yaw": round(self.euler_deg[2], 2),
            }
        quat = None
        if self.quaternion_xyzw is not None:
            quat = [round(v, 5) for v in self.quaternion_xyzw]
        return {
            "valid": self.valid,
            "reason": self.reason,
            "marker_id": self.marker_id,
            "frame_id": self.world_frame,
            "child_frame_id": self.child_frame_id,
            "stamp_sec": round(self.stamp_sec, 6),
            "position_m": pos,
            "distance_m": round(self.distance_m, 4) if self.distance_m is not None else None,
            "euler_deg": euler,
            "quaternion_xyzw": quat,
            "reproj_error_px": (
                round(self.reproj_error_px, 3) if self.reproj_error_px is not None else None
            ),
            "ippe_ratio": (
                round(self.ippe_ratio, 3) if self.ippe_ratio is not None else None
            ),
            "process_ms": round(self.process_ms, 2),
        }


def _draw_hud_panel(
    bgr: np.ndarray,
    lines: list[tuple[str, tuple[int, int, int]]],
    origin: tuple[int, int] = (10, 10),
) -> None:
    """Dibuja un panel oscuro semitransparente con texto legible sobre BGR."""
    font = cv2.FONT_HERSHEY_SIMPLEX
    scale = 0.50
    thickness = 1
    line_h = 20
    pad_x = 10
    pad_y = 8
    max_w = max(cv2.getTextSize(text, font, scale, thickness)[0][0] for text, _ in lines)
    box_w = max_w + 2 * pad_x
    box_h = len(lines) * line_h + 2 * pad_y - 4

    x0, y0 = origin
    x1 = min(bgr.shape[1], x0 + box_w)
    y1 = min(bgr.shape[0], y0 + box_h)
    roi = bgr[y0:y1, x0:x1]
    overlay = np.full_like(roi, (18, 18, 18))
    cv2.addWeighted(overlay, 0.72, roi, 0.28, 0.0, dst=roi)
    cv2.rectangle(bgr, (x0, y0), (x1 - 1, y1 - 1), (80, 80, 80), 1)

    for idx, (text, color) in enumerate(lines):
        y_text = y0 + pad_y + 13 + idx * line_h
        cv2.putText(bgr, text, (x0 + pad_x, y_text), font, scale, color, thickness, cv2.LINE_AA)


def _draw_legend(bgr: np.ndarray) -> None:
    """Dibuja una leyenda discreta de colores de ejes en la esquina inferior izquierda."""
    h = bgr.shape[0]
    text = "Ejes marcador: X=Rojo  Y=Verde  Z=Azul"
    _draw_hud_panel(bgr, [(text, (230, 230, 230))], origin=(10, max(10, h - 38)))


class ArucoTracker:
    """Núcleo de detección ArUco, IPPE_SQUARE, filtrado SE(3) y overlay BGR."""

    def __init__(
        self,
        dictionary_name: str = "DICT_4X4_50",
        marker_id: int = 0,
        marker_size: float = 0.15,
        axis_length: float = 0.09,
        max_reproj_error_px: float = 5.0,
        use_filter: bool = True,
        filter_reset_sec: float = 0.5,
    ):
        self.dictionary_name = dictionary_name
        self.marker_id = int(marker_id)
        self.marker_size = float(marker_size)
        self.axis_length = float(axis_length)
        self.max_reproj_error_px = float(max_reproj_error_px)
        self.use_filter = bool(use_filter)
        self.filter_reset_sec = float(filter_reset_sec)

        dictionary = get_dictionary(dictionary_name)
        params = create_detector_parameters()
        self.detector = create_aruco_detector(dictionary, params)
        self.filter_se3 = OneEuroFilterSE3()
        self.T_prev_cam_marker: Optional[np.ndarray] = None
        self.last_valid_stamp_sec: Optional[float] = None

    def _maybe_reset_filter(self, stamp_sec: float) -> None:
        if (
            self.last_valid_stamp_sec is not None
            and (stamp_sec - self.last_valid_stamp_sec) > self.filter_reset_sec
        ):
            self.filter_se3.reset()
            self.T_prev_cam_marker = None
            self.last_valid_stamp_sec = None

    def _invalid_result(
        self,
        reason: str,
        world_frame: str,
        child_frame_id: str,
        stamp_sec: float,
        t_start: float,
        debug_bgr: Optional[np.ndarray],
        banner: str,
    ) -> TrackingResult:
        self._maybe_reset_filter(stamp_sec)
        process_ms = (time.perf_counter() - t_start) * 1000.0
        if debug_bgr is not None:
            cv2.rectangle(
                debug_bgr,
                (0, 0),
                (debug_bgr.shape[1] - 1, debug_bgr.shape[0] - 1),
                (0, 0, 230),
                3,
            )
            _draw_hud_panel(
                debug_bgr,
                [
                    (banner, (80, 90, 255)),
                    (f"Marcador esperado: {self.dictionary_name} ID {self.marker_id}", (220, 220, 220)),
                    (f"Tiempo: {process_ms:.1f} ms", (190, 190, 190)),
                ],
            )
            _draw_legend(debug_bgr)
        return TrackingResult(
            valid=False,
            reason=reason,
            marker_id=self.marker_id,
            world_frame=world_frame,
            child_frame_id=child_frame_id,
            stamp_sec=stamp_sec,
            position_m=None,
            distance_m=None,
            euler_deg=None,
            quaternion_xyzw=None,
            reproj_error_px=None,
            ippe_ratio=None,
            process_ms=process_ms,
            debug_bgr=debug_bgr,
        )

    def process_bgr_frame(
        self,
        bgr: np.ndarray,
        K: Optional[np.ndarray],
        D: Optional[np.ndarray],
        stamp_sec: float,
        world_frame: str = "marker_0",
        child_frame_id: str = "camera_optical_frame",
        draw_debug: bool = True,
    ) -> TrackingResult:
        """Procesa un fotograma BGR y devuelve el estado de seguimiento y el overlay."""
        t_start = time.perf_counter()
        debug_bgr = bgr.copy() if draw_debug else None

        if K is None or float(K[0, 0]) <= 0.0:
            return self._invalid_result(
                "uncalibrated",
                world_frame,
                child_frame_id,
                stamp_sec,
                t_start,
                debug_bgr,
                "TRACKING: NO VALIDO (sin calibracion K[0]=0)",
            )

        D_arr = np.zeros(5, dtype=np.float64) if D is None or len(D) == 0 else np.asarray(D, dtype=np.float64)
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        corners_list, ids, _ = detect_markers_compat(gray, self.detector)

        if ids is None:
            return self._invalid_result(
                "marker_not_found",
                world_frame,
                child_frame_id,
                stamp_sec,
                t_start,
                debug_bgr,
                "TRACKING: NO VALIDO (referencia perdida)",
            )

        flat_ids = ids.ravel()
        matches = [idx for idx, det_id in enumerate(flat_ids) if int(det_id) == self.marker_id]
        if not matches:
            return self._invalid_result(
                "marker_not_found",
                world_frame,
                child_frame_id,
                stamp_sec,
                t_start,
                debug_bgr,
                "TRACKING: NO VALIDO (referencia perdida)",
            )

        best_idx = max(
            matches,
            key=lambda idx: cv2.contourArea(corners_list[idx].reshape(4, 2).astype(np.float32)),
        )
        corners_px = corners_list[best_idx].reshape(4, 2).astype(np.float64)

        estimate = estimate_marker_pose(
            corners_px,
            self.marker_size,
            K,
            D_arr,
            T_prev_cam_marker=self.T_prev_cam_marker,
        )
        if estimate is None:
            return self._invalid_result(
                "invalid_depth",
                world_frame,
                child_frame_id,
                stamp_sec,
                t_start,
                debug_bgr,
                "TRACKING: NO VALIDO (profundidad invalida)",
            )

        if estimate.reproj_error_px > self.max_reproj_error_px:
            return self._invalid_result(
                "high_reproj_error",
                world_frame,
                child_frame_id,
                stamp_sec,
                t_start,
                debug_bgr,
                f"TRACKING: NO VALIDO (reproj {estimate.reproj_error_px:.1f}px)",
            )

        self.T_prev_cam_marker = estimate.T_cam_marker
        self.last_valid_stamp_sec = stamp_sec

        if self.use_filter:
            T_marker_cam = self.filter_se3.update(estimate.T_marker_cam, stamp_sec)
        else:
            T_marker_cam = estimate.T_marker_cam

        pos = tuple(float(v) for v in T_marker_cam[:3, 3])
        dist = float(np.linalg.norm(T_marker_cam[:3, 3]))
        quat = tuple(float(v) for v in rotmat_to_quat_xyzw(T_marker_cam[:3, :3]))
        euler = rotmat_to_euler_xyz_deg(T_marker_cam[:3, :3])
        process_ms = (time.perf_counter() - t_start) * 1000.0

        if debug_bgr is not None:
            pts_poly = np.round(corners_px).astype(np.int32).reshape((-1, 1, 2))
            cv2.polylines(debug_bgr, [pts_poly], isClosed=True, color=(0, 230, 0), thickness=2)
            tl = tuple(np.round(corners_px[0]).astype(int))
            cv2.circle(debug_bgr, tl, 5, (0, 220, 255), -1)

            T_cam_marker_draw = invert_se3(T_marker_cam)
            rvec_draw, tvec_draw = T_to_rvec_tvec(T_cam_marker_draw)
            cv2.drawFrameAxes(debug_bgr, K, D_arr, rvec_draw, tvec_draw, self.axis_length, 3)

            _draw_hud_panel(
                debug_bgr,
                [
                    (f"TRACKING: VALIDO (ArUco ID {self.marker_id})", (90, 240, 90)),
                    (
                        f"Pos cam [m]: X={pos[0]:+.3f} Y={pos[1]:+.3f} Z={pos[2]:+.3f}  d={dist:.3f}m",
                        (240, 240, 240),
                    ),
                    (
                        f"Ori [deg]: R={euler[0]:+.1f} P={euler[1]:+.1f} Y={euler[2]:+.1f}",
                        (240, 240, 240),
                    ),
                    (
                        f"Reproj: {estimate.reproj_error_px:.2f} px | IPPE e2/e1={estimate.ippe_ratio:.1f} | {process_ms:.1f} ms",
                        (190, 220, 240),
                    ),
                ],
            )
            _draw_legend(debug_bgr)

        return TrackingResult(
            valid=True,
            reason="ok",
            marker_id=self.marker_id,
            world_frame=world_frame,
            child_frame_id=child_frame_id,
            stamp_sec=stamp_sec,
            position_m=pos,
            distance_m=dist,
            euler_deg=euler,
            quaternion_xyzw=quat,
            reproj_error_px=estimate.reproj_error_px,
            ippe_ratio=estimate.ippe_ratio,
            process_ms=process_ms,
            debug_bgr=debug_bgr,
        )


class ArucoPoseNode(Node):
    """Suscribe la cámara calibrada y publica pose ArUco, TF2, validez, métricas y debug."""

    def __init__(self) -> None:
        super().__init__("anda_aruco_pose")

        self.declare_parameter("dictionary", "DICT_4X4_50")
        self.declare_parameter("marker_id", 0)
        self.declare_parameter("marker_size", 0.15)
        self.declare_parameter("world_frame", "marker_0")
        self.declare_parameter("axis_length", 0.09)
        self.declare_parameter("max_reproj_error_px", 5.0)
        self.declare_parameter("use_filter", True)
        self.declare_parameter("filter_reset_sec", 0.5)
        self.declare_parameter("publish_debug_image", True)

        self.world_frame = str(self.get_parameter("world_frame").value)
        self.publish_debug_image = bool(self.get_parameter("publish_debug_image").value)

        self.tracker = ArucoTracker(
            dictionary_name=str(self.get_parameter("dictionary").value),
            marker_id=int(self.get_parameter("marker_id").value),
            marker_size=float(self.get_parameter("marker_size").value),
            axis_length=float(self.get_parameter("axis_length").value),
            max_reproj_error_px=float(self.get_parameter("max_reproj_error_px").value),
            use_filter=bool(self.get_parameter("use_filter").value),
            filter_reset_sec=float(self.get_parameter("filter_reset_sec").value),
        )

        self.bridge = CvBridge()
        self.K: Optional[np.ndarray] = None
        self.D: Optional[np.ndarray] = None
        self._last_valid_state: Optional[bool] = None
        self._last_reason: Optional[str] = None

        sensor_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        reliable_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)

        self.create_subscription(CameraInfo, "/camera/camera_info", self._on_camera_info, sensor_qos)
        self.create_subscription(Image, "/camera/image_raw", self._on_image, sensor_qos)

        self.pose_pub = self.create_publisher(PoseStamped, "/anda/camera_pose", reliable_qos)
        self.valid_pub = self.create_publisher(Bool, "/anda/tracking_valid", reliable_qos)
        self.metrics_pub = self.create_publisher(String, "/anda/tracking_metrics", reliable_qos)
        self.debug_pub = self.create_publisher(Image, "/anda/image_debug", sensor_qos)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.get_logger().info(
            f"ArUco pose listo: {self.tracker.dictionary_name} ID={self.tracker.marker_id} "
            f"({self.tracker.marker_size:.3f} m), mundo={self.world_frame}, "
            f"filtro_1euro={self.tracker.use_filter}"
        )

    def _on_camera_info(self, msg: CameraInfo) -> None:
        if msg.k[0] > 0.0:
            self.K = np.asarray(msg.k, dtype=np.float64).reshape(3, 3)
            self.D = np.asarray(msg.d, dtype=np.float64)

    def _on_image(self, msg: Image) -> None:
        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        stamp_sec = stamp_ns * 1e-9 if stamp_ns > 0 else time.monotonic()
        child_frame = msg.header.frame_id or "camera_optical_frame"

        result = self.tracker.process_bgr_frame(
            bgr,
            self.K,
            self.D,
            stamp_sec=stamp_sec,
            world_frame=self.world_frame,
            child_frame_id=child_frame,
            draw_debug=self.publish_debug_image,
        )

        valid_msg = Bool()
        valid_msg.data = result.valid
        self.valid_pub.publish(valid_msg)

        metrics_msg = String()
        metrics_msg.data = json.dumps(result.to_metrics_dict(), separators=(",", ":"))
        self.metrics_pub.publish(metrics_msg)

        if result.valid and result.position_m is not None and result.quaternion_xyzw is not None:
            px, py, pz = result.position_m
            qx, qy, qz, qw = result.quaternion_xyzw

            pose_msg = PoseStamped()
            pose_msg.header.stamp = msg.header.stamp
            pose_msg.header.frame_id = self.world_frame
            pose_msg.pose.position.x = px
            pose_msg.pose.position.y = py
            pose_msg.pose.position.z = pz
            pose_msg.pose.orientation.x = qx
            pose_msg.pose.orientation.y = qy
            pose_msg.pose.orientation.z = qz
            pose_msg.pose.orientation.w = qw
            self.pose_pub.publish(pose_msg)

            tf_msg = TransformStamped()
            tf_msg.header.stamp = msg.header.stamp
            tf_msg.header.frame_id = self.world_frame
            tf_msg.child_frame_id = child_frame
            tf_msg.transform.translation.x = px
            tf_msg.transform.translation.y = py
            tf_msg.transform.translation.z = pz
            tf_msg.transform.rotation.x = qx
            tf_msg.transform.rotation.y = qy
            tf_msg.transform.rotation.z = qz
            tf_msg.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(tf_msg)

        if self.publish_debug_image and result.debug_bgr is not None:
            debug_rgb = cv2.cvtColor(result.debug_bgr, cv2.COLOR_BGR2RGB)
            debug_msg = self.bridge.cv2_to_imgmsg(debug_rgb, encoding="rgb8")
            debug_msg.header = msg.header
            self.debug_pub.publish(debug_msg)

        if result.valid != self._last_valid_state or (not result.valid and result.reason != self._last_reason):
            if result.valid:
                self.get_logger().info(
                    f"Seguimiento VALIDO: marcador ID {result.marker_id} detectado "
                    f"(d={result.distance_m:.3f} m)."
                )
            else:
                self.get_logger().warn(f"Seguimiento NO VALIDO: {result.reason}.")
            self._last_valid_state = result.valid
            self._last_reason = result.reason


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ArucoPoseNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

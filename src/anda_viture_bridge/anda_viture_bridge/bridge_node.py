"""Nodo ROS 2 modular que publica pose, IMU, TF2 y diagnosticos de VITURE Carina."""

from __future__ import annotations

import json
import time

from anda_viture_bridge.protocol import ImuPacket, MetaPacket, PosePacket, StatusPacket, UdpTelemetryReceiver
from anda_viture_bridge.transforms import BODY_TO_OPTICAL_QUAT_XYZW, ExtrinsicConfig, gl_vec_to_ros

try:
    from geometry_msgs.msg import PoseStamped, TransformStamped
    from nav_msgs.msg import Odometry
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Imu
    from std_msgs.msg import String
    from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
    ROS2_AVAILABLE = True
except ImportError:  # pragma: no cover - permite importar helpers sin entorno ROS 2
    ROS2_AVAILABLE = False
    Node = object  # type: ignore[assignment,misc]

try:
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    DIAG_MSGS_AVAILABLE = True
except ImportError:
    DIAG_MSGS_AVAILABLE = False


def _ns_to_stamp_fields(ns: int) -> tuple[int, int]:
    sec = int(ns // 1_000_000_000)
    nanosec = int(ns % 1_000_000_000)
    return sec, nanosec


class VitureBridgeNode(Node):  # type: ignore[misc]
    """Consume UDP JSONL desde el daemon nativo del host y publica topicos ROS 2."""

    def __init__(self) -> None:
        if not ROS2_AVAILABLE:
            raise RuntimeError("rclpy no disponible en este entorno Python")
        super().__init__("anda_viture_bridge")

        self.declare_parameter("udp_host", "127.0.0.1")
        self.declare_parameter("udp_port", 19735)
        self.declare_parameter("world_frame", "viture_odom")
        self.declare_parameter("glasses_frame", "viture_glasses_link")
        self.declare_parameter("imu_frame", "viture_imu_link")
        self.declare_parameter("rgb_optical_frame", "viture_rgb_optical_frame")
        self.declare_parameter("accel_scale", 1.0)
        self.declare_parameter("gyro_scale", 1.0)
        self.declare_parameter("imu_is_opengl_frame", True)
        self.declare_parameter("rgb_extrinsic_xyz", [0.0, 0.0, 0.0])
        self.declare_parameter("rgb_extrinsic_xyzw", list(BODY_TO_OPTICAL_QUAT_XYZW))
        self.declare_parameter("rgb_extrinsic_calibrated", False)
        self.declare_parameter("poll_period_s", 0.005)

        udp_host = str(self.get_parameter("udp_host").value)
        udp_port = int(self.get_parameter("udp_port").value)
        self.world_frame = str(self.get_parameter("world_frame").value)
        self.glasses_frame = str(self.get_parameter("glasses_frame").value)
        self.imu_frame = str(self.get_parameter("imu_frame").value)
        self.rgb_optical_frame = str(self.get_parameter("rgb_optical_frame").value)
        self.imu_is_opengl_frame = bool(self.get_parameter("imu_is_opengl_frame").value)

        xyz = tuple(float(v) for v in self.get_parameter("rgb_extrinsic_xyz").value)
        xyzw = tuple(float(v) for v in self.get_parameter("rgb_extrinsic_xyzw").value)
        rgb_cal = bool(self.get_parameter("rgb_extrinsic_calibrated").value)
        self.extrinsic = ExtrinsicConfig(
            parent_frame=self.glasses_frame,
            child_frame=self.rgb_optical_frame,
            translation_m=xyz,  # type: ignore[arg-type]
            rotation_xyzw=xyzw,  # type: ignore[arg-type]
            calibrated=rgb_cal,
        )

        self.receiver = UdpTelemetryReceiver(
            udp_host,
            udp_port,
            accel_scale=float(self.get_parameter("accel_scale").value),
            gyro_scale=float(self.get_parameter("gyro_scale").value),
        )

        self.pose_pub = self.create_publisher(PoseStamped, "/viture/pose", 10)
        self.odom_pub = self.create_publisher(Odometry, "/viture/odom", 10)
        self.imu_pub = self.create_publisher(Imu, "/viture/imu", 50)
        self.status_pub = self.create_publisher(String, "/viture/status", 10)
        self.diag_pub = (
            self.create_publisher(DiagnosticArray, "/diagnostics", 10)
            if DIAG_MSGS_AVAILABLE
            else None
        )

        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_tf_broadcaster = StaticTransformBroadcaster(self)
        self._publish_static_transforms()

        self._latest_meta: MetaPacket | None = None
        self._latest_status: StatusPacket | None = None
        self._last_rx_wall_s: float = 0.0
        self._pose_count: int = 0
        self._imu_count: int = 0

        period = float(self.get_parameter("poll_period_s").value)
        self.create_timer(period, self._on_timer)
        self.create_timer(0.5, self._on_diag_timer)

        self.get_logger().info(
            f"Escuchando telemetria Carina UDP en {udp_host}:{self.receiver.bound_port} "
            f"(rgb_extrinsic_calibrated={self.extrinsic.calibrated})"
        )

    def _publish_static_transforms(self) -> None:
        now = self.get_clock().now().to_msg()
        tf_imu = TransformStamped()
        tf_imu.header.stamp = now
        tf_imu.header.frame_id = self.glasses_frame
        tf_imu.child_frame_id = self.imu_frame
        tf_imu.transform.rotation.w = 1.0

        tf_rgb = TransformStamped()
        tf_rgb.header.stamp = now
        tf_rgb.header.frame_id = self.extrinsic.parent_frame
        tf_rgb.child_frame_id = self.extrinsic.child_frame
        tf_rgb.transform.translation.x = self.extrinsic.translation_m[0]
        tf_rgb.transform.translation.y = self.extrinsic.translation_m[1]
        tf_rgb.transform.translation.z = self.extrinsic.translation_m[2]
        tf_rgb.transform.rotation.x = self.extrinsic.rotation_xyzw[0]
        tf_rgb.transform.rotation.y = self.extrinsic.rotation_xyzw[1]
        tf_rgb.transform.rotation.z = self.extrinsic.rotation_xyzw[2]
        tf_rgb.transform.rotation.w = self.extrinsic.rotation_xyzw[3]

        self.static_tf_broadcaster.sendTransform([tf_imu, tf_rgb])

    def _stamp_from_mono(self, mono_ns: int):
        # Usa reloj ROS para coherencia con nodos de percepcion y rosbag.
        _ = mono_ns
        return self.get_clock().now().to_msg()

    def _on_timer(self) -> None:
        packets = self.receiver.drain()
        if not packets:
            return
        self._last_rx_wall_s = time.monotonic()
        for pkt in packets:
            if isinstance(pkt, MetaPacket):
                self._latest_meta = pkt
            elif isinstance(pkt, StatusPacket):
                self._latest_status = pkt
            elif isinstance(pkt, ImuPacket):
                self._publish_imu(pkt)
            elif isinstance(pkt, PosePacket):
                self._publish_pose(pkt)

    def _publish_pose(self, pkt: PosePacket) -> None:
        self._pose_count += 1
        stamp = self._stamp_from_mono(pkt.recv_mono_ns)

        msg = PoseStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = self.world_frame
        msg.pose.position.x = pkt.pos_ros[0]
        msg.pose.position.y = pkt.pos_ros[1]
        msg.pose.position.z = pkt.pos_ros[2]
        msg.pose.orientation.x = pkt.quat_ros_xyzw[0]
        msg.pose.orientation.y = pkt.quat_ros_xyzw[1]
        msg.pose.orientation.z = pkt.quat_ros_xyzw[2]
        msg.pose.orientation.w = pkt.quat_ros_xyzw[3]
        self.pose_pub.publish(msg)

        odom = Odometry()
        odom.header = msg.header
        odom.child_frame_id = self.glasses_frame
        odom.pose.pose = msg.pose
        self.odom_pub.publish(odom)

        tf_msg = TransformStamped()
        tf_msg.header = msg.header
        tf_msg.child_frame_id = self.glasses_frame
        tf_msg.transform.translation.x = pkt.pos_ros[0]
        tf_msg.transform.translation.y = pkt.pos_ros[1]
        tf_msg.transform.translation.z = pkt.pos_ros[2]
        tf_msg.transform.rotation = msg.pose.orientation
        self.tf_broadcaster.sendTransform(tf_msg)

    def _publish_imu(self, pkt: ImuPacket) -> None:
        self._imu_count += 1
        accel = gl_vec_to_ros(*pkt.accel) if self.imu_is_opengl_frame else pkt.accel
        gyro = gl_vec_to_ros(*pkt.gyro) if self.imu_is_opengl_frame else pkt.gyro

        msg = Imu()
        msg.header.stamp = self._stamp_from_mono(pkt.recv_mono_ns)
        msg.header.frame_id = self.imu_frame
        msg.orientation_covariance[0] = -1.0
        msg.angular_velocity.x = gyro[0]
        msg.angular_velocity.y = gyro[1]
        msg.angular_velocity.z = gyro[2]
        msg.linear_acceleration.x = accel[0]
        msg.linear_acceleration.y = accel[1]
        msg.linear_acceleration.z = accel[2]
        self.imu_pub.publish(msg)

    def _on_diag_timer(self) -> None:
        age_s = (time.monotonic() - self._last_rx_wall_s) if self._last_rx_wall_s > 0.0 else -1.0
        connected = 0.0 <= age_s <= 2.0
        payload = {
            "connected": connected,
            "age_s": round(age_s, 3),
            "pose_count": self._pose_count,
            "imu_count": self._imu_count,
            "rgb_extrinsic_calibrated": self.extrinsic.calibrated,
            "sdk_version": self._latest_meta.sdk_version if self._latest_meta else None,
            "firmware_version": self._latest_meta.firmware_version if self._latest_meta else None,
            "poll_hz": self._latest_status.poll_hz if self._latest_status else None,
            "imu_hz": self._latest_status.imu_hz if self._latest_status else None,
            "stereo_hz": self._latest_status.stereo_hz if self._latest_status else None,
        }
        s_msg = String()
        s_msg.data = json.dumps(payload, ensure_ascii=False)
        self.status_pub.publish(s_msg)

        if self.diag_pub is not None and DIAG_MSGS_AVAILABLE:
            diag = DiagnosticArray()
            diag.header.stamp = self.get_clock().now().to_msg()
            st = DiagnosticStatus()
            st.name = "anda_viture_bridge"
            st.hardware_id = "35ca:1104"
            st.level = DiagnosticStatus.OK if connected else DiagnosticStatus.WARN
            st.message = "Streaming" if connected else "Esperando UDP desde host viture_carina_bridge"
            st.values = [KeyValue(key=k, value=str(v)) for k, v in payload.items()]
            diag.status.append(st)
            self.diag_pub.publish(diag)

    def destroy_node(self) -> bool:
        self.receiver.close()
        return super().destroy_node()


def main(args=None) -> None:
    if not ROS2_AVAILABLE:
        raise RuntimeError("rclpy no disponible; ejecuta dentro del entorno ROS 2 Jazzy")
    rclpy.init(args=args)
    node = VitureBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

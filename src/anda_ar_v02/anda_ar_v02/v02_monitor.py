"""Monitor en terminal del sistema ANDA V0.2 (/anda/v02_metrics)."""

from __future__ import annotations

import json
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


class V02Monitor(Node):
    """Muestra en vivo seguimiento visual, memoria espacial, líneas y rendimiento."""

    def __init__(self) -> None:
        super().__init__("anda_v02_monitor")
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, "/anda/v02_metrics", self._on_metrics, qos)
        self.get_logger().info("Esperando métricas en /anda/v02_metrics...")

    def _on_metrics(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        status = str(d.get("status", "--"))
        reason = str(d.get("reason", ""))
        t_state = str(d.get("tracking_state", "--"))
        mem = d.get("memory") or {}
        free_m2 = float(mem.get("free_area_m2", 0.0))
        mask_age = d.get("mask_age_ms")
        age_s = f"{mask_age:.0f}ms" if isinstance(mask_age, (int, float)) else "--"

        ver = str(d.get("version", "0.2.1"))
        cap_age = d.get("mask_capture_age_ms")
        cap_s = f"/cap={cap_age:.0f}ms" if isinstance(cap_age, (int, float)) else ""

        line = (
            f"\r[ANDA V{ver}] {status}({reason}) | Trk:{t_state} "
            f"Inl:{d.get('inliers', 0)}/{d.get('tracked', 0)} Err:{d.get('reproj_err_px', 0.0):.1f}px KF:{d.get('keyframes', 0)} | "
            f"Lin:{d.get('visible_lines', 0)}/{d.get('planned_lines', 0)} "
            f"L={d.get('avg_length_m', 0.0):.2f}m e={d.get('avg_thickness_cm', 0.0):.1f}cm | "
            f"Suelo={free_m2:.2f}m2 IA={age_s}{cap_s} | FPS={d.get('fps', 0.0):.1f} {d.get('process_ms', 0.0):.1f}ms   "
        )
        sys.stdout.write(line)
        sys.stdout.flush()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = V02Monitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        sys.stdout.write("\n")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

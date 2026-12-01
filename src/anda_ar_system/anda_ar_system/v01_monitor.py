"""Monitor en terminal del sistema integrado ANDA V0.1 (/anda/v01_metrics)."""

from __future__ import annotations

import json
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


class V01Monitor(Node):
    """Muestra en vivo el estado integrado de pose, mapa, líneas planificadas y rendimiento."""

    def __init__(self) -> None:
        super().__init__("anda_v01_monitor")
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, "/anda/v01_metrics", self._on_metrics, qos)
        self.get_logger().info("Esperando métricas en /anda/v01_metrics...")

    def _on_metrics(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        status = str(d.get("status", "--"))
        reason = str(d.get("reason", ""))
        pos = d.get("camera_position_m")
        pos_s = f"({pos['x']:+.2f},{pos['y']:+.2f},{pos['z']:+.2f})" if pos else "(---)"
        map_age = d.get("map_age_ms")
        age_s = f"{map_age:.0f}ms" if isinstance(map_age, (int, float)) else "--"
        cells = d.get("map_cells") or {}
        free_m2 = float(cells.get("free_area_m2", 0.0))

        line = (
            f"\r[ANDA V0.1] {status}({reason}) | Cam:{pos_s} | "
            f"Lineas:{d.get('visible_lines', 0)}/{d.get('planned_lines', 0)} | "
            f"Libre={free_m2:.2f}m² Obs={cells.get('obstacle', 0)} Par={cells.get('wall', 0)} Per={cells.get('person', 0)} | "
            f"MapAge={age_s} | FPS={d.get('fps', 0.0):.1f} {d.get('process_ms', 0.0):.1f}ms RSS={d.get('rss_mb', 0.0):.0f}MiB   "
        )
        sys.stdout.write(line)
        sys.stdout.flush()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = V01Monitor()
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

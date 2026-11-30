"""Monitor en terminal del mapa dinámico de ocupación (/anda/occupancy_metrics)."""

from __future__ import annotations

import json
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


class OccupancyMonitor(Node):
    """Muestra en vivo el estado de ocupación, obstáculos, oclusión y recursos."""

    def __init__(self) -> None:
        super().__init__("anda_ar_occupancy_monitor")
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, "/anda/occupancy_metrics", self._on_metrics, qos)
        self.get_logger().info("Esperando métricas en /anda/occupancy_metrics...")

    def _on_metrics(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        trk = "OK" if data.get("tracking_valid") else f"LOST({data.get('tracking_reason')})"
        sync = f"{data.get('sync_mode')}:{data.get('sync_reason')}"
        err = data.get("sync_error_ms")
        lag = data.get("mask_lag_ms")
        err_s = f"{err:.1f}ms" if isinstance(err, (int, float)) else "--"
        lag_s = f"{lag:.0f}ms" if isinstance(lag, (int, float)) else "--"
        pos = data.get("camera_position_m")
        if pos:
            pos_s = f"({pos['x']:+.2f},{pos['y']:+.2f},{pos['z']:+.2f})"
        else:
            pos_s = "(---)"
        yaw = data.get("camera_yaw_deg")
        yaw_s = f"{yaw:+.0f}°" if isinstance(yaw, (int, float)) else "--"

        line = (
            f"\r[OCUPACION] Pose:{trk} | Sync:{sync} err={err_s} lag={lag_s} | "
            f"Cam:{pos_s} yaw={yaw_s} | "
            f"Libre={data.get('free_area_m2', 0.0):.2f}m² Ocl={data.get('occluded_area_m2', 0.0):.2f}m² | "
            f"Obs={data.get('obstacle_contact_cells', 0)}c Per={data.get('person_contact_cells', 0)}c "
            f"Par={data.get('wall_contact_cells', 0)}c | "
            f"Dyn:-{data.get('floor_invalidated_total', 0)}/+{data.get('floor_recovered_total', 0)} | "
            f"{data.get('process_ms', 0.0):.1f}ms RSS={data.get('rss_mb', 0.0):.0f}MiB   "
        )
        sys.stdout.write(line)
        sys.stdout.flush()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = OccupancyMonitor()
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

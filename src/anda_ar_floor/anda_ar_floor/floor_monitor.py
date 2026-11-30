"""Monitor en terminal de la reconstrucción métrica del suelo (/anda/floor_metrics)."""

from __future__ import annotations

import json
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


class FloorMonitor(Node):
    """Muestra en vivo el estado de sincronización, pose y área reconstruida del suelo."""

    def __init__(self) -> None:
        super().__init__("anda_ar_floor_monitor")
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, "/anda/floor_metrics", self._on_metrics, qos)
        self.get_logger().info("Esperando métricas en /anda/floor_metrics...")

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
            f"\r[SUELO] Pose:{trk} | Sync:{sync} err={err_s} lag={lag_s} | "
            f"Cam:{pos_s} yaw={yaw_s} | "
            f"Area={data.get('confirmed_area_m2', 0.0):.2f}m² "
            f"(frame {data.get('current_area_m2', 0.0):.2f}m²) | "
            f"Proj={data.get('masks_projected', 0)}/{data.get('masks_received', 0)} "
            f"Rej={data.get('masks_rejected_sync', 0)} | "
            f"{data.get('process_ms', 0.0):.1f}ms RSS={data.get('rss_mb', 0.0):.0f}MiB   "
        )
        sys.stdout.write(line)
        sys.stdout.flush()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FloorMonitor()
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

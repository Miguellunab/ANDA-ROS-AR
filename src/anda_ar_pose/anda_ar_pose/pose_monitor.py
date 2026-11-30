"""Monitor ligero en terminal para visualizar la pose ArUco y la validez en tiempo real."""

from __future__ import annotations

import argparse
import json
import time
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


def format_metrics_line(metrics: dict) -> str:
    """Formatea un diccionario de métricas de /anda/tracking_metrics en una línea legible."""
    if metrics.get("valid"):
        pos = metrics["position_m"]
        euler = metrics["euler_deg"]
        dist = metrics["distance_m"]
        reproj = metrics["reproj_error_px"]
        ms = metrics["process_ms"]
        return (
            f"[VALIDO]    Pos(m) X={pos['x']:+.3f} Y={pos['y']:+.3f} Z={pos['z']:+.3f} "
            f"| Dist={dist:.3f}m | Ori(deg) R={euler['roll']:+.1f} P={euler['pitch']:+.1f} "
            f"Y={euler['yaw']:+.1f} | Reproj={reproj:.2f}px | {ms:.1f}ms"
        )
    reason = metrics.get("reason", "desconocido")
    return f"[NO VALIDO] Seguimiento perdido ({reason})"


class PoseMonitor(Node):
    """Suscriptor de /anda/tracking_metrics con tasa configurable e informe de transiciones."""

    def __init__(self, rate_hz: float) -> None:
        super().__init__("anda_pose_monitor")
        self.min_period = 1.0 / rate_hz if rate_hz > 0.0 else 0.0
        self._last_print = 0.0
        self._last_valid: Optional[bool] = None
        self._last_reason: Optional[str] = None

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, "/anda/tracking_metrics", self._on_metrics, qos)

    def _on_metrics(self, msg: String) -> None:
        try:
            metrics = json.loads(msg.data)
        except json.JSONDecodeError:
            return

        now = time.monotonic()
        valid = bool(metrics.get("valid", False))
        reason = metrics.get("reason")
        transition = valid != self._last_valid or (not valid and reason != self._last_reason)

        if transition or (now - self._last_print) >= self.min_period:
            print(format_metrics_line(metrics), flush=True)
            self._last_print = now
            self._last_valid = valid
            self._last_reason = reason


def main(args=None) -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rate", type=float, default=10.0, help="Frecuencia máxima de impresión (Hz)")
    parsed, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = PoseMonitor(rate_hz=parsed.rate)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

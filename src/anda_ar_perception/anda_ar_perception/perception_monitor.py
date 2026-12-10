"""Monitor en consola de métricas de percepción semántica de ANDA."""

from __future__ import annotations

import json

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


class PerceptionMonitor(Node):
    def __init__(self) -> None:
        super().__init__("anda_perception_monitor")
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.sub = self.create_subscription(String, "/anda/perception_metrics", self._on_metrics, qos)
        self.get_logger().info("Esperando métricas en /anda/perception_metrics ...")

    def _on_metrics(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        r = d.get("class_ratios", {})
        model_tag = d.get("model_id") or d.get("model_path", "?")
        floor_thr = float(d.get("floor_confidence_threshold", 0.0) or 0.0)
        thr_str = f"{d.get('confidence_threshold', 0.5):.2f}"
        if floor_thr > 0.0:
            thr_str += f"/f{floor_thr:.2f}"
        print(
            f"[{model_tag} {d.get('input_width')}x{d.get('input_height')}] "
            f"FPS={d.get('fps', 0):4.1f} inf={d.get('inference_ms', 0):5.1f}ms "
            f"tot={d.get('total_ms', 0):5.1f}ms | CPU={d.get('cpu_pct', 0):5.1f}% "
            f"RAM={d.get('rss_mb', 0):5.1f}MiB | conf={d.get('mean_confidence', 0):4.2f} thr={thr_str} "
            f"drop={d.get('dropped_frames', 0)} | "
            f"suelo={r.get('floor', 0)*100:4.1f}% pared={r.get('wall', 0)*100:4.1f}% "
            f"obst={r.get('obstacle', 0)*100:4.1f}% pers={r.get('person', 0)*100:4.1f}% "
            f"desc={r.get('unknown', 0)*100:4.1f}%",
            flush=True,
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PerceptionMonitor()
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

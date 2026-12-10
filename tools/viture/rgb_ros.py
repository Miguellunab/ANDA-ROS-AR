#!/usr/bin/env python3
"""Publica la UVC frontal con Image y CameraInfo en ROS 2 Jazzy."""

import argparse
from array import array
from pathlib import Path
import time

from camera import Capture, image_size
from spatial import vector


def load_calibration(path, native_size):
    if path is None:
        return {}
    import yaml

    data = yaml.safe_load(path.read_text())
    size = (data["image_width"], data["image_height"])
    if size != native_size:
        raise ValueError(f"La calibración {size} debe corresponder al modo nativo {native_size}.")
    if data["distortion_model"] != "plumb_bob":
        raise ValueError("Se requiere calibración pinhole plumb_bob de la UVC frontal.")
    calibration = {
        "distortion_model": data["distortion_model"],
        "k": vector(data["camera_matrix"]["data"], 9),
        "d": vector(data["distortion_coefficients"]["data"], 5),
        "r": vector(data["rectification_matrix"]["data"], 9),
        "p": vector(data["projection_matrix"]["data"], 12),
    }
    if min(calibration["k"][0], calibration["k"][4], calibration["p"][0], calibration["p"][5]) <= 0:
        raise ValueError("Las focales de la calibración deben ser positivas.")
    return calibration


def resized_calibration(calibration, native_size, size):
    if not calibration:
        return {}
    sx, sy = (new / old for new, old in zip(size, native_size))
    # OpenCV/GStreamer miden en centros de píxel. El centro del primero está en 0.
    result = dict(calibration)
    for key, columns in (("k", 3), ("p", 4)):
        matrix = calibration[key]
        last = matrix[2 * columns:]
        top = []
        for row, factor in enumerate((sx, sy)):
            start = row * columns
            top.extend(factor * v + ((factor - 1) / 2) * w
                       for v, w in zip(matrix[start:start + columns], last))
        result[key] = top + list(last)
    return result


def publish(args, calibration):
    import rclpy
    from rclpy.clock import Clock, ClockType
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, Image
    from std_msgs.msg import Header

    rclpy.init(args=[])
    node = Node("anda_viture_rgb")
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    image_out = node.create_publisher(Image, f"{args.namespace}/image_raw", qos)
    info_out = node.create_publisher(CameraInfo, f"{args.namespace}/camera_info", qos)
    clock = Clock(clock_type=ClockType.SYSTEM_TIME)
    info = None
    try:
        with Capture(args.device, args.size, args.fps, args.process_width, rgb=True) as capture:
            while rclpy.ok():
                frame = capture.read(2_000_000_000)
                if frame is None:
                    raise RuntimeError("La UVC no entregó fotogramas durante 2 s.")
                if frame.pts_ns is None or frame.pipeline_age_ns is None:
                    raise RuntimeError("La UVC entregó un fotograma sin PTS convertible.")
                age = max(0, time.monotonic_ns() - frame.arrival_monotonic_ns + frame.pipeline_age_ns)
                stamp = Time(nanoseconds=clock.now().nanoseconds - age, clock_type=ClockType.SYSTEM_TIME)
                header = Header(stamp=stamp.to_msg(), frame_id=args.frame_id)
                size = (frame.width, frame.height)
                if info is None:
                    info = CameraInfo(width=frame.width, height=frame.height,
                                      **resized_calibration(calibration, args.size, size))
                    node.get_logger().info(f"UVC {capture.device} → {args.namespace}/image_raw {size[0]}x{size[1]} rgb8")
                    if not calibration:
                        node.get_logger().warn("CameraInfo publica K=0 hasta cargar la calibración local de VITURE.")
                info.header = header
                msg = Image(header=header, width=frame.width, height=frame.height, encoding="rgb8",
                            step=frame.stride)
                msg.data = array("B", frame.data)
                info_out.publish(info)
                image_out.publish(msg)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device")
    parser.add_argument("--size", type=image_size, default=(1280, 720))
    parser.add_argument("--fps", type=int, default=20)
    parser.add_argument("--process-width", type=int, default=640)
    parser.add_argument("--namespace", default="/camera")
    parser.add_argument("--frame-id", default="viture_rgb_optical_frame")
    parser.add_argument("--calibration", type=Path)
    args = parser.parse_args()
    if args.fps < 1:
        parser.error("FPS debe ser positivo.")
    try:
        publish(args, load_calibration(args.calibration, args.size))
    except (ValueError, TypeError, KeyError, OSError, RuntimeError, ImportError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()

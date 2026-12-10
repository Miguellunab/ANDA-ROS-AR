#!/usr/bin/env python3
"""Adapta MarkerArray y TF de ANDA al visor local, en flujos independientes."""

import argparse
import json
import socket
import time

from builtin_interfaces.msg import Time as Reset
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from spatial import MAX_LINES, MAX_POSE_NS, MAX_SCENE_NS, PORT


class Bridge(Node):
    def __init__(self, glasses_frame, world_frame, markers_topic, port):
        super().__init__("anda_viture_bridge")
        self.glasses_frame = glasses_frame
        self.world_frame = world_frame
        self.target = ("127.0.0.1", port)
        self.sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.epoch = time.monotonic_ns()
        self.reset_ros_ns = 0
        self.marks = {}
        self.last_tf = -1
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(MarkerArray, markers_topic, self.markers, qos)
        self.create_subscription(Reset, "/anda/reinicio_seguimiento", self.reset, qos)
        self.create_timer(1 / 90, self.pose)
        self.create_timer(0.1, self.scene)

    def send(self, kind, stamp, **fields):
        packet = {"v": 1, "frame": self.world_frame, "kind": kind, "epoch": self.epoch, "stamp_ns": stamp, **fields}
        self.sender.sendto(json.dumps(packet, separators=(",", ":")).encode(), self.target)

    def reset(self, stamp):
        cutoff = Time.from_msg(stamp).nanoseconds
        if cutoff <= self.reset_ros_ns:
            return
        self.reset_ros_ns = cutoff
        self.epoch = time.monotonic_ns()
        self.last_tf = -1
        self.marks.clear()
        self.send("pose", self.epoch, valid=False)
        self.scene()

    def markers(self, array):
        now = time.monotonic_ns()
        ros_now = self.get_clock().now().nanoseconds
        for marker in array.markers:
            key = (marker.ns, marker.id)
            if marker.action == Marker.DELETEALL:
                self.marks.clear()
            elif marker.action == Marker.DELETE:
                self.marks.pop(key, None)
            elif (marker.action == Marker.ADD and marker.type == Marker.LINE_LIST
                  and marker.header.frame_id == self.world_frame):
                age = ros_now - Time.from_msg(marker.header.stamp).nanoseconds
                if ros_now - age < self.reset_ros_ns or not 0 <= age <= MAX_SCENE_NS:
                    continue
                lifetime = marker.lifetime.sec * 10**9 + marker.lifetime.nanosec
                # ANDA ya descuenta la edad al publicar lifetime.
                expires = now + min(lifetime or MAX_SCENE_NS, MAX_SCENE_NS)
                points = [(p.x, p.y, p.z) for p in marker.points[:2 * MAX_LINES]]
                self.marks[key] = (expires, points, float(marker.color.a))
                if len(self.marks) > MAX_LINES:
                    del self.marks[next(iter(self.marks))]
        self.scene()

    def scene(self):
        now = time.monotonic_ns()
        self.marks = {key: item for key, item in self.marks.items() if item[0] > now}
        lines = []
        for expires, points, alpha in self.marks.values():
            lines.extend((a, b, alpha, expires) for a, b in zip(points[::2], points[1::2]))
            if len(lines) >= MAX_LINES:
                break
        self.send("scene", now, lines=lines[:MAX_LINES])

    def pose(self):
        try:
            tf = self.tf.lookup_transform(self.world_frame, self.glasses_frame, Time())
        except TransformException:
            return
        stamp = Time.from_msg(tf.header.stamp).nanoseconds
        age = self.get_clock().now().nanoseconds - stamp
        instant = time.monotonic_ns() - age
        if stamp <= self.last_tf or stamp < self.reset_ros_ns or not 0 <= age <= MAX_POSE_NS or instant < self.epoch:
            return
        self.last_tf = stamp
        p, q = tf.transform.translation, tf.transform.rotation
        self.send("pose", instant, valid=True, translation=[p.x, p.y, p.z], quaternion_xyzw=[q.x, q.y, q.z, q.w])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--glasses-frame", default="glasses_link")
    parser.add_argument("--world-frame", default="odom")
    parser.add_argument("--markers-topic", default="/anda/lineas")
    parser.add_argument("--port", default=PORT, type=int)
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("Puerto fuera de rango.")
    rclpy.init()
    node = Bridge(args.glasses_frame, args.world_frame, args.markers_topic, args.port)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.sender.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

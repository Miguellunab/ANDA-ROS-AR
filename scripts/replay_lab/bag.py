"""Transporte de Replay Lab sobre mensajes CDR de rosbag2."""

import time
from contextlib import contextmanager
from dataclasses import dataclass

import rclpy
import rosbag2_py
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo, Image, Imu


@dataclass(frozen=True)
class Stream:
    option: str
    topic: str
    ros_type: str
    message_type: type
    required: bool = True


IMAGE = Stream("image", "/camera/image_raw", "sensor_msgs/msg/Image", Image)
INFO = Stream("info", "/camera/camera_info", "sensor_msgs/msg/CameraInfo", CameraInfo)
POSE = Stream("pose", "/anda/replay/pose", "geometry_msgs/msg/PoseStamped", PoseStamped, False)
IMU = Stream("imu", "/anda/replay/imu", "sensor_msgs/msg/Imu", Imu, False)
DEPTH = Stream("depth", "/anda/replay/depth", "sensor_msgs/msg/Image", Image, False)
MASK = Stream("semantic-mask", "/anda/semantic_mask", "sensor_msgs/msg/Image", Image, False)
STREAMS = (IMAGE, INFO, POSE, IMU, DEPTH, MASK)


def add_topics(parser):
    for stream in STREAMS:
        parser.add_argument(f"--{stream.option}-topic", default=stream.topic if stream.required else None)


def selected_topics(args):
    topic_names = {stream: getattr(args, stream.option.replace("-", "_") + "_topic") for stream in STREAMS}
    topics = {topic: stream for stream, topic in topic_names.items() if topic}
    if not all(stream in topics.values() for stream in (IMAGE, INFO)):
        raise ValueError("Imagen y calibración requieren tópicos distintos y no vacíos.")
    if len(topics) != sum(bool(topic) for topic in topic_names.values()):
        raise ValueError("Cada flujo debe usar un tópico diferente.")
    return topics


@contextmanager
def replay_node(domain_id=None):
    rclpy.init(args=[], domain_id=domain_id)
    try:
        node = Node("anda_replay")
        try:
            yield node
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()


def spin_until(node, deadline, check=lambda: None):
    while (remaining := deadline - time.monotonic()) > 0:
        check()
        rclpy.spin_once(node, timeout_sec=min(remaining, 0.25))


class Playback:
    def __init__(self, node, path, topics):
        self.node = node
        self.path = str(path)
        self.topics = topics
        self.publishers = {
            stream: node.create_publisher(stream.message_type, stream.topic, 10)
            for stream in topics.values()
        }

    def open(self):
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=self.path), rosbag2_py.ConverterOptions())
        types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
        for name, stream in self.topics.items():
            if types.get(name) != stream.ros_type:
                raise ValueError(f"El bag debe contener {name} con tipo {stream.ros_type}.")
        reader.set_filter(rosbag2_py.StorageFilter(topics=list(self.topics)))
        return reader

    def wait_for_camera_consumers(self, minimum, timeout, check=lambda: None):
        deadline = time.monotonic() + timeout
        while not all(self.publishers[stream].get_subscription_count() >= minimum for stream in (IMAGE, INFO)):
            check()
            if time.monotonic() >= deadline:
                raise RuntimeError("No se encontraron los suscriptores de imagen y CameraInfo esperados.")
            rclpy.spin_once(self.node, timeout_sec=0.1)

    def run(self, reader, rate, on_image=lambda msg, now: None, check=lambda: None):
        first_ns = None
        started = time.monotonic()
        frames = 0
        calibrated = False
        while reader.has_next():
            name, data, timestamp_ns = reader.read_next()
            stream = self.topics[name]
            if first_ns is None:
                first_ns = timestamp_ns
            message = deserialize_message(data, stream.message_type)
            spin_until(self.node, started + (timestamp_ns - first_ns) / 1e9 / rate, check)
            check()
            if stream == IMAGE:
                on_image(message, time.monotonic())
                frames += 1
            elif stream == INFO:
                calibrated |= message.k[0] > 0 and message.k[4] > 0
            self.publishers[stream].publish(message)
        if not frames or not calibrated:
            raise ValueError("Se requiere al menos una imagen y un CameraInfo con intrínsecos válidos.")
        return frames

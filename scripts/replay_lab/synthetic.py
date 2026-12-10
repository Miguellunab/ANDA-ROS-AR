"""Secuencias de prueba procedurales, sin cámara ni recursos externos."""

import cv2
import numpy as np
import rosbag2_py
from cv_bridge import CvBridge
from rclpy.serialization import serialize_message
from sensor_msgs.msg import CameraInfo

from .bag import IMAGE, INFO

WIDTH = 640
HEIGHT = 480


def room():
    rng = np.random.default_rng(42)
    floor = np.empty((640, 640, 3), dtype=np.uint8)
    for y in range(0, 640, 64):
        for x in range(0, 640, 64):
            shade = int(rng.integers(145, 179))
            floor[y:y + 64, x:x + 64] = (shade + 9, shade, shade - 14)
            cv2.rectangle(floor, (x, y), (x + 63, y + 63), (115, 106, 99), 1)
    grain = rng.integers(-7, 8, floor.shape[:2], dtype=np.int16)
    floor = np.clip(floor.astype(np.int16) + grain[:, :, None], 0, 255).astype(np.uint8)
    scene = np.full((HEIGHT, WIDTH, 3), (211, 208, 193), dtype=np.uint8)
    cv2.rectangle(scene, (490, 12), (575, 153), (117, 91, 66), -1)
    cv2.circle(scene, (560, 112), 3, (221, 216, 185), -1)
    cv2.rectangle(scene, (82, 32), (190, 113), (130, 162, 170), -1)
    cv2.rectangle(scene, (0, 145), (639, 158), (117, 109, 99), -1)
    source = np.float32([[0, 0], [639, 0], [639, 639], [0, 639]])
    dest = np.float32([[203, 158], [437, 158], [1070, 479], [-430, 479]])
    projected = cv2.warpPerspective(floor, cv2.getPerspectiveTransform(source, dest), (WIDTH, HEIGHT))
    scene[158:] = projected[158:]
    return scene


def generate(path, scene_name, fps, seconds):
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="sqlite3"), rosbag2_py.ConverterOptions())
    try:
        for index, stream in enumerate((INFO, IMAGE)):
            writer.create_topic(rosbag2_py.TopicMetadata(id=index, name=stream.topic,
                                                        type=stream.ros_type, serialization_format="cdr"))
        frame_count = max(2, round(fps * seconds))
        base = room()
        bridge = CvBridge()
        info = CameraInfo(width=WIDTH, height=HEIGHT, distortion_model="plumb_bob", d=[0.0] * 5)
        info.k = [530., 0., 320., 0., 530., 240., 0., 0., 1.]
        info.r = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
        info.p = [530., 0., 320., 0., 0., 530., 240., 0., 0., 0., 1., 0.]
        info.header.frame_id = "camera_optical_frame"
        for index in range(frame_count):
            fraction = index / frame_count
            frame = base
            if scene_name == "motion":
                transform = cv2.getRotationMatrix2D((320, 240), 2.0 * np.sin(8 * fraction), 1.02)
                transform[0, 2] += 18 * np.sin(11 * fraction)
                frame = cv2.warpAffine(base, transform, (WIDTH, HEIGHT), borderMode=cv2.BORDER_REFLECT_101)
                if 0.45 <= fraction < 0.62:
                    frame[:] = (153, 143, 130)
            stamp_ns = 1_000_000_000 + round(index * 1e9 / fps)
            info.header.stamp.sec, info.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
            image = bridge.cv2_to_imgmsg(frame, encoding="rgb8")
            image.header = info.header
            writer.write(INFO.topic, serialize_message(info), stamp_ns)
            writer.write(IMAGE.topic, serialize_message(image), stamp_ns + 1)
    finally:
        writer.close()
    return frame_count

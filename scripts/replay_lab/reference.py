"""Geometría de referencia independiente de ANDA para Dataset Lab."""

from bisect import bisect_left
from dataclasses import dataclass
import json

import cv2
import numpy as np
import rosbag2_py
from cv_bridge import CvBridge
from rclpy.serialization import deserialize_message

from .bag import DEPTH, POSE
from .dataset import MANIFEST, NS, nearest_index
from .metrics import stamp_ns

MAX_DEPTH_M = 8.
POSE_TOLERANCE_NS = 50_000_000


@dataclass(frozen=True)
class Plane:
    normal: np.ndarray
    offset: float

    @classmethod
    def from_coefficients(cls, coefficients):
        values = np.asarray(coefficients, dtype=float)
        norm = np.linalg.norm(values[:3])
        if values.shape != (4,) or not np.isfinite(values).all() or norm < 1e-9:
            raise ValueError("El plano requiere cuatro coeficientes finitos y normal no nula.")
        return cls(values[:3] / norm, float(values[3] / norm))

    def height(self, world):
        return world @ self.normal + self.offset

    def floor_depth(self, rays_world, origin):
        direction = rays_world @ self.normal
        depth = np.divide(-self.height(origin), direction, out=np.full(direction.shape, np.nan),
                          where=direction < -1e-6)
        depth[(depth < 0.2) | (depth > MAX_DEPTH_M)] = np.nan
        return depth


def slerp(before, after, fraction):
    cosine = float(before @ after)
    if cosine < 0:
        after = -after
        cosine = -cosine
    if cosine > 0.9995:
        result = before + fraction * (after - before)
        return result / np.linalg.norm(result)
    angle = np.arccos(np.clip(cosine, -1., 1.))
    return (np.sin((1 - fraction) * angle) * before + np.sin(fraction * angle) * after) / np.sin(angle)


def rotation(quaternion):
    x, y, z, w = quaternion
    return np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
        [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
    ])


class References:
    def __init__(self, bag, *, read_depth):
        self.manifest = json.loads((bag / MANIFEST).read_text(encoding="utf-8"))
        self.k = np.array(self.manifest["k"]).reshape(3, 3)
        self.d = np.array(self.manifest["d"])
        self.pose_stamps = []
        self.poses = []
        self.depth_stamps = []
        self.depth = []
        self.storage_files = []
        self.read_bag(bag, read_depth)

    def read_bag(self, bag, read_depth):
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=str(bag)), rosbag2_py.ConverterOptions())
        try:
            self.storage_files = [bag / name for name in reader.get_metadata().relative_file_paths]
            names = {item.name for item in reader.get_all_topics_and_types()}
            topics = {POSE.topic} if POSE.topic in names else set()
            if read_depth and DEPTH.topic in names:
                topics.add(DEPTH.topic)
            if not topics:
                return
            reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)))
            bridge = CvBridge()
            depth_frames = []
            while reader.has_next():
                topic, data, _ = reader.read_next()
                if topic == POSE.topic:
                    message = deserialize_message(data, POSE.message_type)
                    pos, att = message.pose.position, message.pose.orientation
                    self.pose_stamps.append(stamp_ns(message))
                    self.poses.append((np.array([pos.x, pos.y, pos.z]), np.array([att.x, att.y, att.z, att.w])))
                else:
                    message = deserialize_message(data, DEPTH.message_type)
                    depth_frames.append((stamp_ns(message), bridge.imgmsg_to_cv2(message, "32FC1")))
            depth_frames.sort(key=lambda item: item[0])
            self.depth_stamps = [stamp for stamp, _ in depth_frames]
            self.depth = [frame for _, frame in depth_frames]
        finally:
            reader.close()

    def pose_at(self, stamp):
        index = bisect_left(self.pose_stamps, stamp)
        if index < len(self.poses) and self.pose_stamps[index] == stamp:
            position, quaternion = self.poses[index]
        else:
            if not 0 < index < len(self.poses):
                return None
            left, right = self.pose_stamps[index - 1], self.pose_stamps[index]
            if max(stamp - left, right - stamp) > POSE_TOLERANCE_NS:
                return None
            position0, quaternion0 = self.poses[index - 1]
            position1, quaternion1 = self.poses[index]
            fraction = (stamp - left) / (right - left)
            position = position0 + (position1 - position0) * fraction
            quaternion = slerp(quaternion0, quaternion1, fraction)
        return position, rotation(quaternion)

    def depth_at(self, stamp):
        tolerance = round(self.manifest["depth_tolerance_ms"] * 1_000_000)
        index = nearest_index(self.depth_stamps, stamp, tolerance)
        return self.depth[index] if index is not None else None

    def world_rays(self, pixels, orientation):
        normalized = cv2.undistortPoints(np.asarray(pixels, dtype=float).reshape(-1, 1, 2), self.k, self.d)
        rays = np.column_stack((normalized.reshape(-1, 2), np.ones(len(pixels))))
        return rays @ orientation.T


def fit_floor(points, camera_positions):
    if len(points) < 50:
        raise ValueError("Se requieren al menos 50 puntos válidos de suelo.")
    retained = points
    for _ in range(3):
        center = retained.mean(axis=0)
        _, singular, vectors = np.linalg.svd(retained - center, full_matrices=False)
        if singular[1] < 0.05:
            raise ValueError("La muestra de suelo no cubre dos dimensiones.")
        plane = Plane.from_coefficients([*vectors[-1], -float(vectors[-1] @ center)])
        retained = points[np.abs(plane.height(points)) <= 0.035]
        if len(retained) < max(50, 0.75 * len(points)):
            raise ValueError("Menos del 75% de la muestra apoya un plano de suelo a 3,5 cm.")
    if np.median(plane.height(camera_positions)) < 0:
        plane = Plane(-plane.normal, -plane.offset)
    return plane, len(retained), float(np.sqrt(np.mean(plane.height(retained)**2)))


def estimate_floor(bag, rois, output):
    references = References(bag, read_depth=True)
    manifest = references.manifest
    if manifest["calibration"] != "known":
        raise ValueError("El ajuste del plano requiere calibración conocida.")
    clouds = []
    cameras = []
    for seconds, x0, y0, x1, y1 in rois:
        x0, y0, x1, y1 = map(int, (x0, y0, x1, y1))
        if seconds < 0 or not (0 <= x0 < x1 <= manifest["width"] and 0 <= y0 < y1 <= manifest["height"]):
            raise ValueError("ROI fuera de la imagen o tiempo negativo.")
        stamp = NS + round(seconds * NS)
        index = nearest_index(references.depth_stamps, stamp, NS // 10)
        if index is None:
            raise ValueError(f"Falta profundidad en la ROI alrededor de {seconds} s del bag.")
        pose = references.pose_at(references.depth_stamps[index])
        if pose is None:
            raise ValueError(f"Falta pose en la ROI alrededor de {seconds} s del bag.")
        position, orientation = pose
        ys, xs = np.mgrid[y0:y1:4, x0:x1:4]
        depth = references.depth[index][ys, xs].ravel()
        valid = np.isfinite(depth) & (depth >= 0.2) & (depth <= MAX_DEPTH_M)
        if not valid.any():
            raise ValueError("ROI sin profundidad válida.")
        pixels = np.column_stack((xs.ravel()[valid], ys.ravel()[valid]))
        clouds.append(position + depth[valid, None] * references.world_rays(pixels, orientation))
        cameras.append(position)
    points = np.vstack(clouds)
    plane, inliers, rmse = fit_floor(points, np.array(cameras))
    output.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        "plane": [*plane.normal.tolist(), plane.offset], "samples": len(points),
        "inliers": inliers, "inlier_rmse_m": rmse, "roi_bag_time_xyxy": rois,
        "camera_height_m_at_rois": plane.height(np.array(cameras)).round(4).tolist(),
    }
    output.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    return payload

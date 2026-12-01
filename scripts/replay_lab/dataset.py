"""Importa vídeo y secuencias RGB(-D) indexadas a rosbag2."""

import json
import math
import shutil
from bisect import bisect_left
from collections import Counter
from decimal import Decimal, InvalidOperation
from pathlib import Path
from tempfile import TemporaryDirectory

import cv2
import numpy as np
import rosbag2_py
from cv_bridge import CvBridge
from rclpy.serialization import serialize_message
from sensor_msgs.msg import CameraInfo

from .bag import DEPTH, IMAGE, IMU, INFO, POSE

NS = 1_000_000_000
MANIFEST = "dataset.json"
OPTICAL_FRAME = "camera_optical_frame"
TUM_INTRINSICS = {
    "freiburg1": ((517.3, 516.5, 318.6, 255.3), (0.2624, -0.9531, -0.0054, 0.0026, 1.1633)),
    "freiburg2": ((520.9, 521.0, 325.1, 249.7), (0.2312, -0.7849, -0.0011, -0.0003, 0.9172)),
    "freiburg3": ((535.4, 539.2, 320.1, 247.6), (0.,) * 5),
}


def seconds_ns(value):
    try:
        ns = Decimal(str(value)) * NS
        return int(round(ns))
    except (InvalidOperation, ValueError, OverflowError) as exc:
        raise ValueError(f"Timestamp inválido: {value}") from exc


def read_index(path, count, parse, *, discard_ambiguous=False):
    rows = []
    with path.open(encoding="utf-8-sig") as file:
        for line_no, line in enumerate(file, 1):
            fields = line.partition("#")[0].split()
            if not fields:
                continue
            try:
                if len(fields) != count + 1:
                    raise ValueError(f"se esperaban {count + 1} columnas")
                rows.append((seconds_ns(fields[0]), parse(fields[1:])))
            except ValueError as exc:
                raise ValueError(f"{path}:{line_no}: {exc}") from exc
    rows.sort(key=lambda row: row[0])
    duplicates = {stamp for stamp, count in Counter(stamp for stamp, _ in rows).items() if count > 1}
    if duplicates:
        if not discard_ambiguous:
            raise ValueError(f"{path}: timestamps duplicados.")
        rows = [row for row in rows if row[0] not in duplicates]
        print(f"{path.name}: {len(duplicates)} timestamps ambiguos de pose omitidos.")
    return rows


def numeric(fields):
    values = tuple(map(float, fields))
    if not all(map(math.isfinite, values)):
        raise ValueError("se requieren valores finitos")
    return values


def nearest_index(stamps, target, tolerance):
    index = bisect_left(stamps, target)
    neighbors = range(max(0, index - 1), min(len(stamps), index + 1))
    best = min(neighbors, key=lambda i: abs(stamps[i] - target), default=None)
    return best if best is not None and abs(stamps[best] - target) <= tolerance else None


def stamped(message, stamp_ns, frame):
    message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp_ns, NS)
    message.header.frame_id = frame
    return message


def camera_info(width, height, intrinsics, distortion):
    fx, fy, cx, cy = intrinsics
    info = CameraInfo(width=width, height=height, distortion_model="plumb_bob", d=list(distortion))
    info.k = [fx, 0., cx, 0., fy, cy, 0., 0., 1.]
    info.r = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
    info.p = [fx, 0., cx, 0., 0., fy, cy, 0., 0., 0., 1., 0.]
    return info


def pose_message(stamp, values, frame):
    pose = POSE.message_type()
    pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = values[:3]
    norm = math.hypot(*values[3:])
    if norm <= 1e-9:
        raise ValueError("La pose de referencia contiene un cuaternión nulo.")
    pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w = (
        value / norm for value in values[3:]
    )
    return stamped(pose, stamp, frame)


def imu_message(stamp, values, frame):
    imu = IMU.message_type()
    imu.orientation_covariance[0] = -1.
    if len(values) == 6:
        imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = values[:3]
    else:
        imu.angular_velocity_covariance[0] = -1.
    imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = values[-3:]
    return stamped(imu, stamp, frame)


def image_from_file(path, flag):
    image = cv2.imread(str(path), flag)
    if image is None:
        raise ValueError(f"No se pudo leer {path}.")
    return image


class FrameSelection:
    def __init__(self, args):
        self.start = seconds_ns(args.start)
        self.end = self.start + seconds_ns(args.seconds) if args.seconds is not None else None
        self.period = seconds_ns(1 / args.fps) if args.fps else None
        if self.period == 0:
            raise ValueError("--fps excede la resolución de timestamps.")
        self.next_frame = self.start
        self.limit = args.max_frames

    def select(self, frames):
        origin = None
        selected = 0
        for stamp, frame in frames:
            if origin is None:
                origin = stamp
            elapsed = stamp - origin
            if elapsed < self.start:
                continue
            if (self.end is not None and elapsed >= self.end) or selected >= self.limit:
                break
            if self.period:
                if elapsed < self.next_frame:
                    continue
                self.next_frame += ((elapsed - self.next_frame) // self.period + 1) * self.period
            yield stamp, frame
            selected += 1


def video_frames(path, source_fps, timestamp_file):
    capture = cv2.VideoCapture(str(path))
    if not capture.isOpened():
        raise ValueError(f"No se pudo abrir {path} como vídeo.")
    previous = None
    times = None
    try:
        if timestamp_file is not None:
            times = [seconds_ns(line.strip()) for line in timestamp_file.read_text(encoding="utf-8").splitlines()]
        index = 0
        while capture.grab():
            if times is not None:
                if index >= len(times):
                    raise ValueError("El archivo de timestamps tiene menos filas que el vídeo.")
                stamp = times[index]
            else:
                stamp = seconds_ns(index / source_fps if source_fps else capture.get(cv2.CAP_PROP_POS_MSEC) / 1000.)
            if previous is not None and stamp <= previous:
                raise ValueError("PTS de vídeo no crecientes. Usa --video-timestamps o --source-fps si es CFR.")
            yield stamp, capture
            previous = stamp
            index += 1
        if times is not None and index != len(times):
            raise ValueError("El archivo de timestamps tiene más filas que el vídeo.")
    finally:
        capture.release()


def indexed_source(args):
    path = args.input
    intrinsics = args.intrinsics
    distortion = args.distortion
    if args.format == "tum":
        if not args.tum_camera:
            raise ValueError("Selecciona --tum-camera para importar TUM.")
        default_k, default_d = TUM_INTRINSICS[args.tum_camera]
        intrinsics = intrinsics or default_k
        distortion = default_d if distortion is None else distortion
    elif args.format == "eth3d":
        if intrinsics is None:
            intrinsics = numeric((path / "calibration.txt").read_text().split())
    pose_path = args.pose_file or path / "groundtruth.txt"
    imu_path = args.imu_file or path / "imu.txt"
    accel_only = False
    if not args.imu_file and args.format == "tum":
        imu_path = path / "accelerometer.txt"
        accel_only = True
    elif args.imu_format == "accel":
        accel_only = True

    def optional(file, count, parse, required=False, discard_ambiguous=False):
        if required or file.is_file():
            return read_index(file, count, parse, discard_ambiguous=discard_ambiguous)
        return []

    rgb = read_index(path / "rgb.txt", 1, lambda row: path / row[0])
    depth = optional(path / "depth.txt", 1, lambda row: path / row[0])
    poses = optional(pose_path, 7, numeric, required=args.pose_file is not None, discard_ambiguous=True)
    imu = optional(imu_path, 3 if accel_only else 6, numeric, required=args.imu_file is not None)
    if intrinsics is not None and len(intrinsics) != 4:
        raise ValueError("La calibración requiere cuatro intrínsecos fx fy cx cy.")
    if intrinsics is None and distortion is not None:
        raise ValueError("--distortion requiere intrínsecos conocidos.")
    if depth and args.depth_scale is None and args.format == "indexed":
        raise ValueError("Indica --depth-scale (unidades por metro) para las imágenes de profundidad.")
    return rgb, depth, poses, imu, intrinsics, distortion


def import_dataset(args):
    path = args.input.resolve()
    if args.format == "auto":
        args.format = "indexed" if path.is_dir() else "video"
    is_video = args.format == "video"
    if args.bag.exists() or args.bag.is_symlink():
        raise ValueError(f"El destino ya existe: {args.bag}.")
    if is_video and any((args.pose_file, args.imu_file, args.tum_camera, args.depth_scale)):
        raise ValueError("Las referencias externas requieren una secuencia indexada.")
    if not is_video and (args.source_fps is not None or args.video_timestamps is not None):
        raise ValueError("--source-fps y --video-timestamps se aplican a vídeo.")
    if args.distortion is not None and is_video and args.intrinsics is None:
        raise ValueError("--distortion requiere intrínsecos conocidos.")
    if args.max_frames < 1 or not math.isfinite(args.start) or args.start < 0:
        raise ValueError("--max-frames debe ser positivo y --start finito y no negativo.")

    if is_video:
        frames = video_frames(path, args.source_fps, args.video_timestamps)
        depth, poses, imu = [], [], []
        intrinsics, distortion = args.intrinsics, args.distortion
    else:
        frames, depth, poses, imu, intrinsics, distortion = indexed_source(args)

    scale = args.depth_scale or 5000.
    tolerance = seconds_ns(args.depth_tolerance_ms / 1000.)
    selected = FrameSelection(args).select(iter(frames))
    bridge = CvBridge()
    counts = {stream.option: 0 for stream in (IMAGE, INFO, DEPTH, POSE, IMU)}
    streams = [INFO, IMAGE]
    if depth:
        streams.append(DEPTH)
    if poses:
        streams.append(POSE)
    if imu:
        streams.append(IMU)
    args.bag.parent.mkdir(parents=True, exist_ok=True)
    # A failed conversion leaves the requested output path available for retry.
    try:
        with TemporaryDirectory(prefix=".import-", dir=args.bag.parent) as temp:
            bag = Path(temp) / args.bag.name
            writer = rosbag2_py.SequentialWriter()
            writer.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="sqlite3"),
                        rosbag2_py.ConverterOptions())
            try:
                for index, stream in enumerate(streams):
                    writer.create_topic(rosbag2_py.TopicMetadata(
                        id=index, name=stream.topic, type=stream.ros_type, serialization_format="cdr"
                    ))

                def write(stream, message, header_ns, frame, receive_ns=None):
                    stamped(message, header_ns, frame)
                    writer.write(stream.topic, serialize_message(message),
                                 header_ns if receive_ns is None else receive_ns)
                    counts[stream.option] += 1

                first, last, info, association = write_frames(
                    selected, is_video, intrinsics, distortion, depth, poses, imu,
                    tolerance, scale, args, bridge, write,
                )
            finally:
                writer.close()
            manifest = {
                "version": 1, "source": path.name, "format": args.format,
                "calibration": "approximate" if intrinsics is None else "known",
                "width": info.width, "height": info.height, "k": list(info.k), "d": list(info.d),
                "first_source_ns": first, "last_source_ns": last,
                "first_bag_ns": NS, "start_s": args.start, "seconds": args.seconds,
                "max_frames": args.max_frames, "sampling_fps": args.fps, "source_fps_override": args.source_fps,
                "video_timestamps_supplied": args.video_timestamps is not None,
                "counts": counts, "depth_tolerance_ms": args.depth_tolerance_ms,
                "depth_scale_units_per_m": scale if depth else None,
                "depth_matches": association, "world_frame": args.world_frame, "imu_frame": args.imu_frame,
            }
            (bag / MANIFEST).write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
            shutil.move(bag, args.bag)
            return manifest
    finally:
        selected.close()
        if is_video:
            frames.close()


def write_frames(selected, is_video, intrinsics, distortion, depth, poses, imu,
                 tolerance, scale, args, bridge, write):
    first = last = info = None
    depth_stamps = [stamp for stamp, _ in depth]
    used_depth = set()
    matches = 0
    references = sorted([(stamp, POSE, values) for stamp, values in poses]
                        + [(stamp, IMU, values) for stamp, values in imu], key=lambda item: item[0])
    ref_index = 0

    def write_refs(through):
        nonlocal ref_index
        while ref_index < len(references) and references[ref_index][0] <= through:
            stamp, stream, values = references[ref_index]
            ref_index += 1
            if stamp < first - min(NS - 10, max(tolerance, NS // 10)):
                continue
            relative = stamp - first + NS
            if stream == POSE:
                frame = args.world_frame
                message = pose_message(relative, values, frame)
            else:
                frame = args.imu_frame
                message = imu_message(relative, values, frame)
            write(stream, message, relative, frame)

    for stamp, frame in selected:
        if is_video:
            ok, image = frame.retrieve()
            if not ok:
                raise ValueError("No se pudo decodificar un fotograma seleccionado.")
        else:
            image = image_from_file(frame, cv2.IMREAD_COLOR)
        height, width = image.shape[:2]
        if info is None:
            first = stamp
            if args.format == "tum" and args.intrinsics is None and (width, height) != (640, 480):
                raise ValueError("Los intrínsecos TUM incorporados corresponden a 640×480.")
            effective_k = intrinsics or (float(max(width, height)),) * 2 + ((width - 1) / 2, (height - 1) / 2)
            if min(effective_k[:2]) <= 0:
                raise ValueError("Las distancias focales deben ser positivas.")
            info = camera_info(width, height, effective_k, distortion or (0.,) * 5)
        elif (width, height) != (info.width, info.height):
            raise ValueError("La secuencia requiere resolución constante.")
        last = stamp
        relative = stamp - first + NS
        write_refs(stamp)
        write(INFO, info, relative, OPTICAL_FRAME)
        write(IMAGE, bridge.cv2_to_imgmsg(image, encoding="bgr8"), relative, OPTICAL_FRAME, relative + 1)
        if (index := nearest_index(depth_stamps, stamp, tolerance)) is not None:
            matches += 1
            if index not in used_depth:
                used_depth.add(index)
                depth_stamp, depth_file = depth[index]
                raw = image_from_file(depth_file, cv2.IMREAD_UNCHANGED)
                if raw.dtype != np.uint16 or raw.shape != (height, width):
                    raise ValueError("Se requiere profundidad PNG uint16 registrada a la imagen RGB.")
                meters = raw.astype(np.float32) / scale
                meters[raw == 0] = np.nan
                write(DEPTH, bridge.cv2_to_imgmsg(meters, encoding="32FC1"),
                      depth_stamp - first + NS, OPTICAL_FRAME, relative + 2)
    if info is None:
        raise ValueError("El recorte no contiene imágenes.")
    write_refs(last + max(tolerance, NS // 10))
    return first, last, info, matches

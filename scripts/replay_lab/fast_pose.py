"""Fixture de rotación física alrededor del centro óptico y control experimental."""

import csv
from dataclasses import replace
import json
import math
import os
import time

import cv2
from cv_bridge import CvBridge
import numpy as np
import rosbag2_py
from rclpy.serialization import serialize_message

from anda_ar_lines.proyeccion_ar import compute_frustum_tangents
from anda_ar_perception.taxonomy import CLASS_FLOOR
from anda_ar_v02.adaptive_planner import AnchoredLine
from anda_ar_v02.fast_projection import (
    GROUND_FRAME, FloorMaskWarp, ProjectionScene, ground_homography, prepare_projection, visual_pose,
)
from anda_ar_v02.ground_geometry import build_initial_homography, project_ground_points_to_px
from anda_ar_v02.pose_provider import (
    GyroPoseProvider, GyroSample, PoseEstimate, PoseState, RigidTransform, from_rotation_vector, multiply,
)
from anda_ar_v02.v02_renderer import build_perception_masks, render_v02_augmented_frame

from .bag import IMAGE, IMU, INFO, MASK
from .dataset import camera_info, imu_message, stamped
from .synthetic import room

NS = 1_000_000_000
CAMERA = "camera_optical_frame"
WIDTH, HEIGHT = 640, 480
INTRINSICS = (530., 530., 320., 240.)
K = np.array([[530., 0., 320.], [0., 530., 240.], [0., 0., 1.]])
MASK_DELAY_NS = 160_000_000
VISUAL_DELAY_NS = 30_000_000
GYRO_STEP_NS = 5_000_000
FRAME_COUNT = 168
TURN_START = 0.9
AMPLITUDE = 0.24
FREQUENCY = 2.0 * math.pi * 1.35


def seconds(stamp):
    return (stamp - NS) / NS


def angle(t):
    return 0. if t <= TURN_START else AMPLITUDE * math.sin(FREQUENCY * (t - TURN_START))


def occluded(t):
    return 2.18 <= t < 2.65


def gyro_available(t):
    return not 3.94 <= t < 4.20


def mask_available(t):
    return not 3.10 <= t < 3.86


def annotated_floor(t):
    return not (occluded(t) or 4.65 <= t < 4.99)


class HeldVisual:
    """Control que conserva la última pose visual recibida y aplica el mismo límite de edad."""

    def __init__(self):
        self.sample = None

    def estimate(self, stamp_ns):
        pose = self.sample
        if pose is None:
            return PoseEstimate(PoseState.LOST, None, reason="no_anchor")
        if stamp_ns - pose.stamp_ns > 100_000_000:
            return PoseEstimate(PoseState.LOST, None, reason="anchor_expired")
        return PoseEstimate(PoseState.TRACKED, replace(pose, stamp_ns=stamp_ns), pose.stamp_ns)


class Fixture:
    def __init__(self):
        self.image = room()
        self.base_mask = np.zeros((HEIGHT, WIDTH), dtype=np.uint8)
        self.base_mask[164:] = CLASS_FLOOR
        self.base_mask[255:322, 475:542] = 0
        H, _ = build_initial_homography(1.2, 30.)
        pose = visual_pose(NS, CAMERA, H, np.zeros(2), np.array([0., 1.]))
        self.base_pose = replace(pose, source="synthetic_visual_control")
        self.H_ground = ground_homography(self.base_pose)
        self.H_to_ground = np.linalg.inv(self.H_ground)
        self.K_inv = np.linalg.inv(K)
        self.lines = tuple(
            AnchoredLine(i, np.array([0., depth]), np.array([1., 0.]), np.array([0., 1.]),
                         .38, .38, .07, 1., "active", 0., 0.)
            for i, depth in enumerate((1.7, 2.3, 2.9, 3.5))
        )
        self.center = self.lines[1].center_xy
        self.stamps = [NS + round(index * NS / 30) for index in range(FRAME_COUNT)]
        self.gyros = [
            (stamp, self.angular_rate(stamp))
            for stamp in range(NS, self.stamps[-1] + 1, GYRO_STEP_NS) if gyro_available(seconds(stamp))
        ]
        self.masks = [stamp for stamp in self.stamps[::3] if mask_available(seconds(stamp))]

    def pose(self, stamp):
        delta = from_rotation_vector((0., angle(seconds(stamp)), 0.))
        return replace(self.base_pose, stamp_ns=stamp, orientation_xyzw=multiply(self.base_pose.orientation_xyzw, delta))

    def view_transform(self, stamp):
        return K @ ground_homography(self.pose(stamp)) @ self.H_to_ground @ self.K_inv

    def angular_rate(self, stamp):
        t = seconds(stamp)
        return 0. if t <= TURN_START else AMPLITUDE * FREQUENCY * math.cos(FREQUENCY * (t - TURN_START))

    def frame(self, stamp):
        if occluded(seconds(stamp)):
            return np.full_like(self.image, (102, 102, 102))
        return cv2.warpPerspective(self.image, self.view_transform(stamp), (WIDTH, HEIGHT))

    def mask(self, stamp):
        if not annotated_floor(seconds(stamp)):
            return np.zeros_like(self.base_mask)
        return cv2.warpPerspective(self.base_mask, self.view_transform(stamp), (WIDTH, HEIGHT),
                                   flags=cv2.INTER_NEAREST)

    def scene(self, stamp):
        _, _, safe_u8 = build_perception_masks(self.mask(stamp), floor_erode_px=4,
                                               obstacle_dilate_px=4, unknown_dilate_px=2)
        return ProjectionScene(GROUND_FRAME, CAMERA, self.lines, stamp, safe_u8,
                               np.linalg.inv(ground_homography(self.pose(stamp))))


def write_bag(path, fixture):
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="sqlite3"), rosbag2_py.ConverterOptions())
    try:
        for index, stream in enumerate((INFO, IMAGE, IMU, MASK)):
            writer.create_topic(rosbag2_py.TopicMetadata(id=index, name=stream.topic,
                                                        type=stream.ros_type, serialization_format="cdr"))
        bridge = CvBridge()
        bag_size = (WIDTH // 2, HEIGHT // 2)
        info = camera_info(*bag_size, [value / 2. for value in INTRINSICS], [0.] * 5)
        events = [(stamp, INFO, stamp, None) for stamp in fixture.stamps]
        events += [(stamp + 1_000_000, IMAGE, stamp, None) for stamp in fixture.stamps]
        events += [(stamp, IMU, stamp, rate) for stamp, rate in fixture.gyros]
        events += [(stamp + MASK_DELAY_NS, MASK, stamp, None) for stamp in fixture.masks]
        for arrival, stream, stamp, rate in sorted(events, key=lambda event: event[0]):
            if stream is INFO:
                message = stamped(info, stamp, CAMERA)
            elif stream is IMU:
                message = imu_message(stamp, (0., rate, 0., 0., 0., 0.), CAMERA)
                message.linear_acceleration_covariance[0] = -1.
            elif stream is IMAGE:
                frame = cv2.resize(fixture.frame(stamp), bag_size, interpolation=cv2.INTER_AREA)
                message = stamped(bridge.cv2_to_imgmsg(frame, "bgr8"), stamp, CAMERA)
            else:
                mask = cv2.resize(fixture.mask(stamp), bag_size, interpolation=cv2.INTER_NEAREST)
                message = stamped(bridge.cv2_to_imgmsg(mask, "mono8"), stamp, CAMERA)
            writer.write(stream.topic, serialize_message(message), arrival)
    finally:
        writer.close()


def summarize(rows):
    report = {}
    for key in ("visual", "fast"):
        vis = [row for row in rows if row[f"{key}_visible"]]
        angular = [row[f"{key}_error_deg"] for row in rows if row[f"{key}_error_deg"] is not None]
        delta = [
            row[f"{key}_center_px_error"] for row in vis if row[f"{key}_center_px_error"] is not None
        ]
        crossing = next(row["t_s"] for row in rows if row["truth_angle_deg"] >= 8.)
        first = next((row["t_s"] for row in rows if row["t_s"] >= crossing
                      and row[f"{key}_angle_deg"] is not None and row[f"{key}_angle_deg"] >= 8.), None)
        continuity = [
            row for row in rows if 1.10 <= row["t_s"] < 2.16 and row["floor_age_ms"] >= 200.
        ]
        report[key] = {
            "angular_rmse_deg": round(float(np.sqrt(np.mean(np.square(angular)))), 3),
            "angular_samples": len(angular),
            "first_8deg_crossing_lag_ms": round((first - crossing) * 1e3, 1) if first is not None else None,
            "center_error_p95_px": round(float(np.percentile(delta, 95)), 3),
            "orientation_input_age_p95_ms": round(float(np.percentile(
                [row[f"{key}_input_age_ms"] for row in rows if row[f"{key}_input_age_ms"] is not None], 95,
            )), 1),
            "projection_and_render_p95_ms": round(float(np.percentile(
                [row[f"{key}_compute_ms"] for row in rows if row[f"{key}_visible"]], 95,
            )), 3),
            "frames_projected": len(vis),
            "frames_projected_with_200ms_old_mask": sum(bool(row[f"{key}_visible"]) for row in continuity),
            "frames_with_200ms_old_mask": len(continuity),
            "frames_projected_during_visual_loss": sum(bool(row[f"{key}_visible"]) for row in rows
                                                       if row["visual_lost"]),
            "frames_projected_with_expired_mask": sum(bool(row[f"{key}_visible"]) for row in rows
                                                      if row["floor_age_ms"] > 350.),
            "first_projection_after_visual_recovery_s": next(
                (row["t_s"] for row in vis if row["t_s"] >= 2.65), None,
            ),
            "frames_hidden_by_gyro_gap": sum(row[f"{key}_status"] == "gyro_gap" for row in rows),
        }
    return report


def write_panels(out, images):
    rows = []
    for title, left, right in images:
        tiles = []
        for label, image in (("Control visual", left), ("Puente con giroscopio", right)):
            tile = cv2.resize(image, (440, 330), interpolation=cv2.INTER_AREA)
            cv2.rectangle(tile, (0, 0), (440, 49), (30, 25, 23), -1)
            for y, line in ((20, title), (40, label)):
                cv2.putText(tile, line, (10, y), cv2.FONT_HERSHEY_SIMPLEX, .48, (235, 237, 239), 1, cv2.LINE_AA)
            tiles.append(tile)
        rows.append(np.hstack(tiles))
    if not cv2.imwrite(str(out / "comparacion.png"), np.vstack(rows)):
        raise OSError("No se pudo escribir la comparación visual")


def run(out, bag):
    out.mkdir(parents=True, exist_ok=False)
    cv2.setNumThreads(1)
    fixture = Fixture()
    fast = GyroPoseProvider(GROUND_FRAME, RigidTransform(CAMERA, CAMERA))
    visual = HeldVisual()
    warp = FloorMaskWarp(K, None, WIDTH, HEIGHT)
    frustum = compute_frustum_tangents(K, None, WIDTH, HEIGHT)
    visual_stamps = iter(fixture.stamps[::2])
    gyro_stamps = iter(fixture.gyros)
    masks = iter(fixture.masks)
    gyro = next(gyro_stamps, None)
    correction = next(visual_stamps, None)
    mask = next(masks, None)
    scene = None
    rows = []
    images = []
    selections = {
        30: "Giro con semantica retrasada",
        105: "Mascara de suelo caducada",
        123: "Interrupcion del giroscopio",
        160: "Recuperacion",
    }

    for index, stamp in enumerate(fixture.stamps):
        while gyro is not None and gyro[0] <= stamp:
            fast.add_gyro(GyroSample(gyro[0], CAMERA, (0., gyro[1], 0.)))
            gyro = next(gyro_stamps, None)
        while correction is not None and correction + VISUAL_DELAY_NS <= stamp:
            if occluded(seconds(correction)):
                fast.invalidate(correction)
                visual.sample = None
            else:
                visual.sample = fixture.pose(correction)
                fast.correct(visual.sample)
            correction = next(visual_stamps, None)
        while mask is not None and mask + MASK_DELAY_NS <= stamp:
            scene = fixture.scene(mask)
            mask = next(masks, None)

        # El fixture inyecta la pérdida conocida al llegar la primera corrección visual que la detecta.
        truth = fixture.pose(stamp)
        true_angle = angle(seconds(stamp))
        center_truth, _ = project_ground_points_to_px(fixture.center, ground_homography(truth), K, None)
        bgr = fixture.frame(stamp)
        row = {
            "t_s": round(seconds(stamp), 6), "truth_angle_deg": math.degrees(true_angle),
            "floor_age_ms": (stamp - scene.floor_stamp_ns) / 1e6 if scene else -1.,
            "visual_lost": visual.sample is None and seconds(stamp) >= 2.18,
        }
        rendered = []
        for label, provider in (("visual", visual), ("fast", fast)):
            estimate = provider.estimate(stamp)
            started = time.perf_counter()
            projection = prepare_projection(provider, scene, stamp, CAMERA, warp)
            image, visible = render_v02_augmented_frame(
                bgr, fixture.lines, projection.safe_mask is not None, projection.H_ground_to_camera,
                K, None, safe_render_mask=projection.safe_mask, show_hud=False, frustum_bounds=frustum,
            )
            row[f"{label}_compute_ms"] = (time.perf_counter() - started) * 1e3
            row[f"{label}_visible"] = visible
            row[f"{label}_status"] = projection.reason
            row[f"{label}_angle_deg"] = None
            row[f"{label}_error_deg"] = None
            row[f"{label}_input_age_ms"] = None
            row[f"{label}_center_px_error"] = None
            if estimate.pose is not None:
                base = fixture.base_pose.orientation_xyzw
                conjugate = (-base[0], -base[1], -base[2], base[3])
                delta = multiply(conjugate, estimate.pose.orientation_xyzw)
                angle_deg = math.degrees(2. * math.atan2(delta[1], delta[3]))
                row[f"{label}_angle_deg"] = angle_deg
                row[f"{label}_error_deg"] = angle_deg - row["truth_angle_deg"]
                source_stamp = estimate.gyro_stamp_ns or estimate.position_stamp_ns
                row[f"{label}_input_age_ms"] = (stamp - source_stamp) / 1e6
            if visible:
                center, _ = project_ground_points_to_px(fixture.center, projection.H_ground_to_camera, K, None)
                row[f"{label}_center_px_error"] = float(np.linalg.norm(center - center_truth))
            rendered.append(image)
        if index in selections:
            images.append((selections[index], *rendered))
        rows.append(row)

    summary = summarize(rows)
    for label, outcome in summary.items():
        if outcome["frames_projected_during_visual_loss"] or outcome["frames_projected_with_expired_mask"]:
            raise RuntimeError(f"La reproducción retuvo líneas tras una pérdida conocida: {label}")
        if outcome["first_projection_after_visual_recovery_s"] is None:
            raise RuntimeError(f"La reproducción no recuperó la proyección: {label}")
    if summary["fast"]["angular_rmse_deg"] >= summary["visual"]["angular_rmse_deg"]:
        raise RuntimeError("La reproducción no muestra una mejora angular")
    metadata = {
        "control": "orientación y pose visuales sintéticas, sin estimar desde RGB",
        "gyro_hz": 200, "visual_hz": 15, "camera_hz": 30,
        "visual_delay_ms": VISUAL_DELAY_NS / 1e6, "semantic_delay_ms": MASK_DELAY_NS / 1e6,
        "frames": len(rows), "analysis_resolution_px": [WIDTH, HEIGHT],
        "git_commit": os.getenv("ANDA_REPLAY_GIT_COMMIT"), "comparison": summary,
    }
    (out / "resumen.json").write_text(json.dumps(metadata, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    with (out / "fotogramas.csv").open("w", newline="", encoding="utf-8") as file:
        csv_writer = csv.DictWriter(file, fieldnames=list(rows[0]))
        csv_writer.writeheader()
        csv_writer.writerows(rows)
    write_panels(out, images)
    if bag is not None:
        write_bag(bag, fixture)

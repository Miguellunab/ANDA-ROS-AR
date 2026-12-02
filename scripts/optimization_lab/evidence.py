"""Evidencia por timestamp; las imágenes de referencia se leen tras el replay."""

from bisect import bisect_left
from collections import Counter
import csv

import cv2
import numpy as np
import rosbag2_py
from cv_bridge import CvBridge
from rclpy.serialization import deserialize_message

from replay_lab.bag import IMAGE
from replay_lab.evaluate import evaluate_run
from replay_lab.metrics import p95, percentage, stamp_ns
from replay_lab.reference import Plane, References
from replay_lab.report import csv_rows
from replay_lab.evaluate import timeline

from optimization_lab.annotations import raster_mask, read_annotations, validate_masks
from optimization_lab.common import NS, read_json


def frames(bag):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag)), rosbag2_py.ConverterOptions())
    try:
        reader.set_filter(rosbag2_py.StorageFilter(topics=[IMAGE.topic]))
        while reader.has_next():
            _, data, _ = reader.read_next()
            yield deserialize_message(data, IMAGE.message_type)
    finally:
        reader.close()


class Evidence:
    def __init__(self, folder):
        self.bag = folder / "bag"
        self.annotations = read_annotations(folder)
        validate_masks(self.annotations["masks"])
        plane_path = folder / "plane.json"
        self.plane_payload = read_json(plane_path) if plane_path.is_file() else None
        self.plane = Plane.from_coefficients(self.plane_payload["plane"]) if self.plane_payload else None
        self.references = References(self.bag, read_depth=self.plane is not None)
        manifest = self.references.manifest
        if self.plane is not None and (manifest["calibration"] != "known" or not self.references.poses):
            raise ValueError("Hace falta calibración conocida y pose óptica para usar el plano.")
        self.size = (manifest["height"], manifest["width"])
        self.stamps = [stamp_ns(message) for message in frames(self.bag)]
        if not self.stamps or any(right <= left for left, right in zip(self.stamps, self.stamps[1:])):
            raise ValueError(f"El bag necesita timestamps de imagen únicos y crecientes: {self.bag}")
        self.masks = self.make_masks()
        self.events = self.match_events()

    def seconds(self, stamp):
        return (stamp - self.stamps[0]) / NS

    def make_masks(self):
        entries = self.annotations["masks"]
        if not entries and self.plane is None:
            return {}
        ys, xs = np.indices(self.size)
        camera_rays = None
        if self.plane is not None and self.references.depth:
            pixels = np.column_stack((xs.ravel(), ys.ravel())).astype(float)
            norm = cv2.undistortPoints(pixels, self.references.k, self.references.d).reshape(-1, 2)
            camera_rays = np.column_stack((norm, np.ones(len(norm))))
        result = {}
        for stamp in self.stamps:
            mask = raster_mask(entries, self.seconds(stamp), self.size)
            if mask is None and camera_rays is not None:
                pose = self.references.pose_at(stamp)
                depth = self.references.depth_at(stamp)
                if pose is not None and depth is not None:
                    origin, orientation = pose
                    up_camera = orientation.T @ self.plane.normal
                    vertical = np.einsum("ij,j->i", camera_rays, up_camera).reshape(self.size)
                    height = self.plane.height(origin) + depth * vertical
                    measurable = np.isfinite(depth) & (depth >= 0.2) & (depth <= 8.)
                    mask = np.full(self.size, 255, dtype=np.uint8)
                    mask[measurable & (height >= 0.10)] = 3
                    mask[measurable & (np.abs(height) <= 0.045)] = 1
            if mask is not None:
                result[stamp] = mask
        return result

    def match_events(self):
        result = {}
        for event in self.annotations["events"]:
            start = self.stamps[0] + round(event["start_s"] * NS)
            end = self.stamps[0] + round(event["end_s"] * NS)
            index = bisect_left(self.stamps, start)
            indices = [i for i in range(index, len(self.stamps)) if self.stamps[i] <= end]
            if not indices:
                candidates = [i for i in (index - 1, index) if 0 <= i < len(self.stamps)]
                indices = [min(candidates, key=lambda i: abs(self.stamps[i] - start))]
            for i in indices:
                result.setdefault(self.stamps[i], []).append(event)
        return result


def semantic_counts(mask, reference):
    observed = reference != 255
    target = reference == 1
    predicted = mask == 1
    return {
        "floor_tp": int(np.count_nonzero(observed & target & predicted)),
        "floor_fp": int(np.count_nonzero(observed & ~target & predicted)),
        "floor_fn": int(np.count_nonzero(observed & target & ~predicted)),
        "semantic_pixels": int(np.count_nonzero(observed)),
    }


def overlay_counts(lines, reference):
    pixels = {(x, y) for line in lines for x, y in line["pixels"]}
    checked = [int(reference[y, x]) for x, y in pixels if reference[y, x] != 255]
    return {
        "overlay_checked": len(checked), "overlay_samples": len(pixels),
        "overlay_nonfloor": sum(label != 1 for label in checked),
        "overlay_obstacle": sum(label in (3, 4) for label in checked),
    }


def assess(evidence, rows, replay_csv, masks, split, output, exact):
    with replay_csv.open(newline="", encoding="utf-8") as file:
        replay_rows = list(csv.DictReader(file))
    if evidence.plane is None:
        geometry, measurements = [{} for _ in rows], timeline(replay_rows)
    else:
        geometry, measurements = evaluate_run(evidence.references, evidence.plane, replay_rows)
    details = []
    totals = Counter()
    previous_visible = None
    for row, geom in zip(rows, geometry, strict=True):
        s = row["stamp_ns"]
        v02 = row["v02"]
        item = {**geom, "frame": row["frame"], "stamp_ns": s, "time_s": evidence.seconds(s),
                "visible": v02.get("visible_lines"), "planned": v02.get("planned_lines"),
                "status": v02.get("status"), "reason": v02.get("reason"),
                "augmented": row["augmented_latency_ms"] is not None}
        visible = bool(item["visible"]) if item["visible"] is not None else None
        ref = evidence.masks.get(s)
        mask = masks.get(s)
        if ref is not None:
            if mask is not None and mask.shape == ref.shape:
                counts = semantic_counts(mask, ref)
                totals.update(counts)
                totals["semantic_matched_frames"] += 1
                item.update(counts)
            if "visible_line_geometry" in v02:
                counts = overlay_counts(v02["visible_line_geometry"], ref)
                item.update(counts)
                totals.update(counts)
                totals["overlay_checked_frames"] += int(counts["overlay_checked"] > 0)
        flags = []
        totals["observable_lines"] += int(visible is not None)
        if split == "negative" and visible:
            totals["negative_line_frames"] += 1
            flags.append("negative_lines")
        if item.get("overlay_obstacle") or item.get("occluded_pixels"):
            totals["potential_obstacle_frames"] += 1
            flags.append("possible_obstacle")
        elif item.get("overlay_nonfloor"):
            flags.append("off_floor")
        if not item["augmented"]:
            flags.append("missing_output")
        if v02.get("tracking_state") == "LOST":
            flags.append("tracking_lost")
        if v02.get("status") == "active" and item["planned"] and not visible:
            totals["active_planned_invisible_frames"] += 1
            flags.append("planned_not_rendered")
        if previous_visible is not None and visible is not None and visible != previous_visible:
            flags.append("visibility_toggle")
        previous_visible = visible
        item["flags"] = flags
        item["annotations"] = evidence.events.get(s, [])
        details.append(item)
    tp, fp, fn = (totals[key] for key in ("floor_tp", "floor_fp", "floor_fn"))
    metrics = {
        **measurements, **totals, "reference_mask_frames": len(evidence.masks),
        "floor_iou_pct": percentage(tp, tp + fp + fn),
        "floor_precision_pct": percentage(tp, tp + fp),
        "floor_recall_pct": percentage(tp, tp + fn),
        "off_floor_overlay_pct": percentage(totals["overlay_nonfloor"], totals["overlay_checked"]),
        "obstacle_overlay_pct": percentage(totals["overlay_obstacle"], totals["overlay_checked"]),
        "negative_line_pct": percentage(totals["negative_line_frames"], totals["observable_lines"]) if split == "negative" else None,
        "geometry_telemetry": not exact,
    }
    csv_rows(output / "diagnostic_frames.csv", details)
    return details, metrics


class Augmented:
    def __init__(self, folder):
        self.folder = folder
        self.folder.mkdir()
        self.bridge = CvBridge()

    def write(self, message):
        image = self.bridge.imgmsg_to_cv2(message, "bgr8")
        if not cv2.imwrite(str(self.folder / f"{stamp_ns(message)}.jpg"), image, [cv2.IMWRITE_JPEG_QUALITY, 94]):
            raise RuntimeError("No se pudo guardar el fotograma aumentado.")

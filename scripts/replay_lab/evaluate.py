"""Evalúa salidas de Replay Lab contra señales independientes del dataset."""

import csv
import json
import math

import cv2
import numpy as np

from .compare import file_hash
from .dataset import NS
from .metrics import p95, percentage
from .reference import MAX_DEPTH_M, Plane, References
from .report import csv_rows, markdown_table

MIN_OBSTACLE_HEIGHT_M = 0.10
MIN_OCCLUSION_GAP_M = 0.15
MIN_DEPTH_M = 0.20


def timeline(rows):
    """Cuenta pérdidas observables y marca intervalos cortados por falta de telemetría."""
    completed = []
    lower_bounds = []
    loss_start = None
    saw_valid = False
    left_censored = False
    right_censored = 0
    for row in rows:
        state = row.get("v02_tracking_state")
        stamp = int(row["stamp_ns"])
        if not state:
            right_censored += int(loss_start is not None)
            loss_start = None
            saw_valid = False
        elif row["v02_tracking_valid"] == "True":
            if loss_start is not None:
                durations = lower_bounds if left_censored else completed
                durations.append((stamp - loss_start) / NS)
                loss_start = None
            saw_valid = True
        elif state == "LOST" and loss_start is None:
            loss_start = stamp
            left_censored = not saw_valid
    right_censored += int(loss_start is not None)
    return {"loss_events": len(completed) + len(lower_bounds) + right_censored,
            "recoveries": len(completed), "censored_losses": right_censored + len(lower_bounds),
            "recovery_p95_s": p95(completed), "recovery_s": completed,
            "recovery_lower_bound_s": lower_bounds}


def occlusion_counts(references, plane, pose, depth, pixels):
    # A ray must hit the reference floor within sensor range. Missing Z is unknown.
    position, orientation = pose
    xs, ys = pixels.T
    measured_z = depth[ys, xs]
    rays = references.world_rays(pixels, orientation)
    expected_z = plane.floor_depth(rays, position)
    valid = np.isfinite(expected_z) & (measured_z >= MIN_DEPTH_M) & (measured_z <= MAX_DEPTH_M)
    rays = rays[valid]
    seen_z = measured_z[valid]
    height = plane.height(position + seen_z[:, None] * rays)
    occludes = (height >= MIN_OBSTACLE_HEIGHT_M) & (expected_z[valid] - seen_z >= MIN_OCCLUSION_GAP_M)
    return int(np.count_nonzero(valid)), int(np.count_nonzero(occludes))


class CameraDrift:
    """Alinea una vez por rumbo y traslación de la primera pareja válida, sin reescalar."""

    def __init__(self, plane):
        self.plane = plane
        self.alignment = None

    def observe(self, row, pose):
        data = row.get("v02_camera_position_m")
        yaw = row.get("v02_camera_yaw_deg")
        if row.get("v02_tracking_valid") != "True" or data in ("null", "", None) or yaw in ("", None):
            return {}
        position, orientation = pose
        forward = orientation[:, 2].copy()
        normal = self.plane.normal
        forward -= normal * (forward @ normal)
        norm = np.linalg.norm(forward)
        # Heading becomes ill-conditioned when the camera is looking vertically at the ground.
        if norm < 0.15:
            return {}
        forward /= norm
        estimate = json.loads(data)
        xy = np.array([estimate["x"], estimate["y"]])
        yaw = float(yaw)
        if self.alignment is None:
            right = np.cross(forward, normal)
            basis = np.vstack([right, forward])
            angle = math.radians(90. - yaw)
            c, s = math.cos(angle), math.sin(angle)
            self.alignment = (position, xy, yaw, basis, np.array([[c, -s], [s, c]]))
        origin, origin_xy, initial_yaw, basis, rotate = self.alignment
        reference_delta = basis @ (position - origin)
        estimate_delta = rotate @ (xy - origin_xy)
        direction = basis @ forward
        yaw_ref = math.degrees(math.atan2(direction[1], direction[0])) - 90.
        yaw_error = abs((yaw - initial_yaw - yaw_ref + 180.) % 360. - 180.)
        return {
            "camera_horizontal_error_m": float(np.linalg.norm(estimate_delta - reference_delta)),
            "camera_height_error_m": abs(estimate["z"] - float(self.plane.height(position))),
            "camera_yaw_error_deg": yaw_error,
        }


def geometry_for_row(references, plane, pose, depth, lines, anchors, previous):
    position, orientation = pose
    current = {}
    drift, jitter, reprojection = [], [], []
    for line in lines:
        if (pixel := line["center_px"]) is None:
            continue
        ray = references.world_rays([pixel], orientation)
        z = plane.floor_depth(ray, position)[0]
        if not np.isfinite(z):
            continue
        point = position + z * ray[0]
        key = line["id"], line["created_s"]
        current[key] = point
        if key in anchors:
            original = anchors[key]
            drift.append(float(np.linalg.norm(point - original)))
            anchor_camera = orientation.T @ (original - position)
            if anchor_camera[2] > 0.2:
                predicted, _ = cv2.projectPoints(anchor_camera.reshape(1, 3), np.zeros(3), np.zeros(3),
                                                 references.k, references.d)
                reprojection.append(float(np.linalg.norm(predicted.ravel() - pixel)))
        else:
            anchors[key] = point
        if key in previous:
            jitter.append(float(np.linalg.norm(point - previous[key])))
    pixels = sorted({tuple(pixel) for line in lines for pixel in line["pixels"]})
    checked, occluded = 0, 0
    if depth is not None and pixels:
        checked, occluded = occlusion_counts(references, plane, pose, depth, np.asarray(pixels))
    result = {
        "centers": len(current), "drift_m": drift, "step_m": jitter, "anchor_residual_px": reprojection,
        "overlay_sample_pixels": len(pixels), "depth_checked_pixels": checked, "occluded_pixels": occluded,
    }
    return current, result


def evaluate_run(references, plane, rows):
    frame_metrics = []
    anchors = {}
    previous_centers = {}
    previous_ids = None
    geometry_frames = observable_pose = churn_pairs = churn = 0
    camera = CameraDrift(plane)
    for row in rows:
        stamp = int(row["stamp_ns"])
        result = {"frame": int(row["frame"]), "stamp_ns": stamp}
        lines = row.get("v02_visible_line_geometry")
        pose = references.pose_at(stamp)
        observable_pose += int(pose is not None)
        current_centers = {}
        if lines:
            geometry_frames += 1
            lines = json.loads(lines)
            ids = {(line["id"], line["created_s"]) for line in lines}
            if previous_ids is not None:
                churn_pairs += 1
                churn += int(ids != previous_ids)
            previous_ids = ids
            if pose is not None and plane is not None:
                current_centers, geometry = geometry_for_row(
                    references, plane, pose, references.depth_at(stamp), lines, anchors, previous_centers
                )
                result.update(geometry)
        else:
            previous_ids = None
        if pose is not None and plane is not None:
            result.update(camera.observe(row, pose))
        previous_centers = current_centers
        frame_metrics.append(result)

    summary = {
        **timeline(rows),
        "geometry_frames": geometry_frames, "reference_pose_frames": observable_pose,
        "id_change_pct": percentage(churn, churn_pairs), "id_change_pairs": churn_pairs,
        "anchor_tracks": len(anchors),
    }
    for field in ("drift_m", "step_m", "anchor_residual_px"):
        samples = [sample for frame in frame_metrics for sample in frame.get(field, [])]
        summary[f"line_{field}_p95"] = p95(samples)
        summary[f"line_{field}_samples"] = len(samples)
    for field in ("camera_horizontal_error_m", "camera_height_error_m", "camera_yaw_error_deg"):
        samples = [frame[field] for frame in frame_metrics if field in frame]
        summary[f"{field}_p95"] = p95(samples)
        summary[f"{field}_samples"] = len(samples)
    for field in ("overlay_sample_pixels", "depth_checked_pixels", "occluded_pixels"):
        summary[field] = sum(frame.get(field, 0) for frame in frame_metrics)
    checked_frames = sum(frame.get("depth_checked_pixels", 0) > 0 for frame in frame_metrics)
    hits = sum(frame.get("occluded_pixels", 0) > 0 for frame in frame_metrics)
    summary.update(
        depth_checked_frames=checked_frames,
        occluded_frames=hits,
        depth_pixel_coverage_pct=percentage(summary["depth_checked_pixels"], summary["overlay_sample_pixels"]),
        occluded_pixel_pct=percentage(summary["occluded_pixels"], summary["depth_checked_pixels"]),
        occluded_frame_pct=percentage(hits, checked_frames),
    )
    return frame_metrics, summary


def evaluate(bag, results, plane_payload=None):
    references = References(bag, read_depth=plane_payload is not None)
    manifest = references.manifest
    known = manifest["calibration"] == "known"
    if plane_payload is not None and (not known or not references.poses):
        raise ValueError("El plano métrico requiere calibración conocida y poses ópticas de referencia.")
    plane = Plane.from_coefficients(plane_payload["plane"]) if plane_payload is not None else None
    mode = "metric_reference" if plane is not None else ("calibrated_visual" if known else "approximate_visual")
    replay = json.loads((results / "results.json").read_text(encoding="utf-8"))
    if replay["recording"]["storage_sha256"] != [file_hash(path) for path in references.storage_files]:
        raise ValueError("Los resultados de Replay Lab corresponden a un bag distinto.")
    runs = []
    for run in replay["runs"]:
        profile = run["profile"]
        if run.get("error"):
            runs.append({"profile": profile, "error": run["error"]})
            continue
        with (results / profile / "frames.csv").open(newline="", encoding="utf-8") as file:
            reader = csv.DictReader(file)
            if plane is not None and "v02_visible_line_geometry" not in (reader.fieldnames or ()):
                raise ValueError("Repite compare con --reference-geometry para evaluar el plano.")
            frame_metrics, summary = evaluate_run(references, plane, list(reader))
        csv_rows(results / profile / "dataset_frames.csv", frame_metrics)
        runs.append({"profile": profile, **summary})
    document = {"mode": mode, "dataset": manifest, "floor_reference": plane_payload, "runs": runs}
    (results / "dataset_metrics.json").write_text(json.dumps(document, indent=2) + "\n", encoding="utf-8")
    headings = ["Perfil", "Pérdidas", "Recup.", "Deriva línea p95 [m]", "Paso p95 [m]",
                "Cámara XY p95 [m]", "Píxeles evaluados", "Posible invasión [%]"]
    table = markdown_table(headings, [
        [run.get(key) for key in ("profile", "loss_events", "recoveries", "line_drift_m_p95", "line_step_m_p95",
                                  "camera_horizontal_error_m_p95", "depth_checked_pixels", "occluded_pixel_pct")]
        for run in runs
    ])
    (results / "dataset_report.md").write_text(
        "\n".join(["# ANDA Dataset Lab", "", f"Modo `{mode}`.", "",
                   *table, "", "Los denominadores y las pérdidas censuradas están en `dataset_metrics.json`.", ""]),
        encoding="utf-8",
    )
    return document

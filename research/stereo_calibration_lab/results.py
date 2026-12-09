"""Save calibration attempts and render independent validation examples."""
from contextlib import ExitStack
from pathlib import Path

import cv2 as cv
import numpy as np

from research.multisensor_benchmark.loader import MultisensorSession
from .acquisition import Acquisition, MODE_CAMERAS, NAMES, utc_now, write_json
from .calibrate import PAIRS, common_corners, normalized, solve, validation_points


def image_for(reader, name, observation):
    sequence = observation["sequence"]
    return reader.decode_rgb(sequence) if name == "rgb" else reader.decode_stereo(sequence)[name]


def save_image(path, image):
    if not cv.imwrite(str(path), image):
        raise OSError(f"No se pudo guardar {path}")


def maps(optics, rotation, projection, size):
    function = cv.fisheye.initUndistortRectifyMap if optics["model"] == "fisheye" else cv.initUndistortRectifyMap
    return function(optics["K"], optics["D"], rotation, projection, size, cv.CV_16SC2)


def undistorted(image, optics, rotation=None, projection=None, size=None):
    rotation = np.eye(3) if rotation is None else rotation
    projection = optics["K"] if projection is None else projection
    size = optics["size_px"] if size is None else size
    return cv.remap(image, *maps(optics, rotation, projection, size), cv.INTER_LINEAR)


def rectified_points(xy, optics, rotation, projection):
    rays = np.column_stack((normalized(xy, optics), np.ones(len(xy))))
    points = rays @ rotation.T @ projection[:, :3].T
    return points[:, :2] / points[:, 2:]


def rectification(out, result, reserved, corners, read_image):
    transform = result["transforms"]["left0_a_right0"]
    a, b = "left0", "right0"
    A, B = result["optics"][a], result["optics"][b]
    size = A["size_px"]
    # Both optical models first map rays to a shared, distortion-free virtual imager.
    K = A["K"].copy()
    R1, R2, P1, P2, Q, _, _ = cv.stereoRectify(
        K, None, K, None, size, transform["R"], transform["t_m"], flags=cv.CALIB_ZERO_DISPARITY, alpha=0)
    axis = 1 if abs(P2[0, 3]) >= abs(P2[1, 3]) else 0
    errors = []
    example = None
    for record in reserved:
        if [a, b] not in record["pairs"] and (a, b) not in record["pairs"]:
            continue
        left, right = [Acquisition.unpack(record["views"][name]) for name in (a, b)]
        common = common_corners(left, right, corners)
        if common is None:
            continue
        ids, ia, ib = common
        lp = rectified_points(left.xy[ia], A, R1, P1)
        rp = rectified_points(right.xy[ib], B, R2, P2)
        errors.extend(np.abs(lp[:, axis]-rp[:, axis]))
        if example is None or len(ids) > example[0]:
            example = len(ids), record
    if example is None or not np.isfinite(errors).all():
        raise ValueError("No se pudo medir la alineación sobre las poses de validación.")
    record = example[1]
    panels = []
    for name, optics, rotation, projection in ((a, A, R1, P1), (b, B, R2, P2)):
        img = undistorted(read_image(record, name), optics, rotation, projection, size)
        img = cv.cvtColor(img, cv.COLOR_GRAY2BGR) if img.ndim == 2 else img
        for pos in range(30, size[axis], max(20, size[axis]//10)):
            start, end = ((0, pos), (size[0]-1, pos)) if axis == 1 else ((pos, 0), (pos, size[1]-1))
            cv.line(img, start, end, (95, 185, 110), 1)
        cv.putText(img, NAMES[name], (12, 25), cv.FONT_HERSHEY_SIMPLEX, .75, (80, 245, 120), 2)
        panels.append(img)
    save_image(out / "estereo_rectificado.png", np.hstack(panels))
    p95 = float(np.percentile(errors, 95))
    result["rectification"] = {"size_px": size, "R1": R1, "R2": R2, "P1": P1, "P2": P2, "Q": Q,
                               "cross_axis": "y" if axis == 1 else "x", "p50_px": np.median(errors),
                               "p95_px": p95, "corner_count": len(errors), "preview_pose_id": record["id"]}
    if p95 > 1:
        result["warnings"].append("L0–R0: desalineación p95 superior a 1 px. Añade poses comunes por los bordes.")
    if axis != 1:
        result["warnings"].append("L0–R0: revisa la orientación del montaje. La disparidad resultó vertical.")


def calibrate_attempt(root: Path, captures, config, target, revision, mode="rig"):
    cameras = MODE_CAMERAS[mode]
    pairs = tuple(pair for pair in PAIRS if all(name in cameras for name in pair))
    scoped = []
    for record in captures:
        views = {name: value for name, value in record["views"].items() if name in cameras}
        if views:
            scoped.append(record | {"views": views, "pairs": [pair for pair in record["pairs"] if tuple(pair) in pairs]})
    captures = scoped
    out = root / "intentos" / datetime_slug()
    out.mkdir()
    write_json(out / "poses.json", captures)
    observations = {record["id"]: {name: Acquisition.unpack(view) for name, view in record["views"].items()}
                    for record in captures}
    splits = {record["id"]: record["partition"] for record in captures}
    pair_data = {pair: {record["id"]: observations[record["id"]] for record in captures
                        if pair in map(tuple, record["pairs"])} for pair in pairs}
    result = solve(observations, target, ("pinhole", "fisheye"), splits=splits, pair_observations=pair_data, cameras=cameras)
    reserved = [record for record in captures if record["partition"] == "test"]
    result.update({"session": config, "mode": mode, "solver_commit": revision, "opencv_version": cv.__version__,
                   "created_utc": utc_now(), "validation_pose_ids": [record["id"] for record in reserved],
                   "convention": "OpenCV optical axes +X right, +Y down, +Z forward. p_to=R*p_from+t_m"})
    closure = result["diagnostics"].get("closure")
    if closure and (closure["rotation_deg"] > 1 or closure["translation_m"] > .010):
        result["warnings"].append("Cierre entre las tres cámaras elevado. Añade poses visibles en las tres vistas.")
    corners = target.getChessboardCorners()
    with ExitStack() as stack:
        readers = {}
        result["sources"] = {}

        def read_image(record, name):
            source = record["source"]
            if source not in readers:
                reader = stack.enter_context(MultisensorSession(root / source, live=True))
                readers[source] = reader
                result["sources"][source] = reader.metadata
            image = image_for(readers[source], name, record["views"][name])
            if image is None:
                raise ValueError(f"Falta la imagen original de {NAMES[name]} en pose {record['id']}.")
            return image

        for source in sorted({record["source"] for record in captures}):
            reader = stack.enter_context(MultisensorSession(root / source, live=True))
            readers[source] = reader
            result["sources"][source] = reader.metadata

        for name, optics in result["optics"].items():
            candidates = [record for record in reserved if name in record["views"]]
            try:
                scores = []
                for record in candidates:
                    view = observations[record["id"]][name]
                    points = validation_points(view, corners, optics)
                    if points is not None:
                        measured, predicted = points
                        rms = float(np.sqrt(np.mean(np.sum((predicted-measured)**2, axis=1))))
                        scores.append((record["id"], rms))
                result["diagnostics"][name]["validation_pose_rms_px"] = dict(scores)
                record = max(candidates, key=lambda item: len(item["views"][name]["ids"]))
                img = read_image(record, name)
                fixed = undistorted(img, optics)
                save_image(out / f"{name}_comparacion.png", np.hstack((img, fixed)))
                measured, predicted = validation_points(observations[record["id"]][name], corners, optics)
                overlay = cv.cvtColor(img, cv.COLOR_GRAY2BGR) if img.ndim == 2 else img.copy()
                for m, p in zip(measured, predicted):
                    xy, estimate = tuple(np.rint(m).astype(int)), tuple(np.rint(p).astype(int))
                    cv.circle(overlay, xy, 4, (110, 235, 100), 1)
                    cv.drawMarker(overlay, estimate, (40, 105, 255), cv.MARKER_CROSS, 7, 1)
                save_image(out / f"{name}_reproyeccion.png", overlay)
            except (cv.error, ValueError, OSError) as error:
                result["warnings"].append(f"{NAMES[name]}: revisión visual incompleta ({error})")
        if "left0_a_right0" in result["transforms"]:
            try:
                rectification(out, result, reserved, corners, read_image)
            except (cv.error, ValueError, OSError) as error:
                result["warnings"].append(f"L0–R0: revisión rectificada incompleta ({error})")
    result["passes_quality_checks"] = result["complete"] and not result["warnings"]
    write_json(out / "rig.json", result)
    return out, result


def datetime_slug():
    from datetime import datetime, timezone
    return datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")

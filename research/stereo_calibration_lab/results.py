"""Save calibration attempts and render independent validation examples."""
from contextlib import ExitStack
from pathlib import Path

import cv2 as cv
import numpy as np

from research.multisensor_benchmark.loader import MultisensorSession
from .acquisition import Acquisition, MODE_CAMERAS, NAMES, distinct, utc_now, write_json
from .calibrate import PAIRS, common_corners, normalized, solve, validation_points
from .priors import load_prior_poses, optics_dict_from_prior

# Informational physical reference measurements (never used as solver constraints).
PHYSICAL_REFERENCES = {
    "left0_a_right0": {
        "label": "L0 → R0 (estéreo)",
        "physical_baseline_mm": 140.0,
        "physical_dy_mm": 0.0,
        "codex_indirect_baseline_mm": 134.0,
        "note": "Medición física aprox.: 140 mm a la misma altura (ref. indirecta Codex: 134 mm)",
    },
    "left0_a_rgb": {
        "label": "L0 → RGB",
        "physical_baseline_mm": 70.0,
        "physical_dy_mm": 10.0,
        "physical_pitch_deg_range": (20.0, 25.0),
        "codex_indirect_baseline_mm": 68.0,
        "codex_indirect_dy_mm": 8.0,
        "note": "Medición física aprox.: ~70 mm, RGB ~10 mm abajo, mono ~20–25° hacia abajo",
    },
    "right0_a_rgb": {
        "label": "R0 → RGB",
        "physical_baseline_mm": 70.0,
        "physical_dy_mm": 10.0,
        "physical_pitch_deg_range": (20.0, 25.0),
        "codex_indirect_baseline_mm": 66.0,
        "codex_indirect_dy_mm": 8.0,
        "note": "Medición física aprox.: ~70 mm, RGB ~10 mm abajo, mono ~20–25° hacia abajo",
    },
}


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


def physical_reference_comparison(transforms):
    """Build a purely informational comparison against physical unit measurements."""
    comparison = {}
    for key, tr in transforms.items():
        ref = PHYSICAL_REFERENCES.get(key)
        if not ref:
            continue
        baseline_mm = float(tr.get("baseline_mm", 1000.0 * np.linalg.norm(tr["t_m"])))
        pos_mm = np.asarray(tr.get("pos_to_in_from_mm", -np.asarray(tr["R"]).T @ np.asarray(tr["t_m"]) * 1000.0), float)
        rot = tr.get("rotation_deg", {})
        entry = {
            "label": ref["label"],
            "estimated_baseline_mm": round(baseline_mm, 2),
            "physical_ref_baseline_mm": ref["physical_baseline_mm"],
            "delta_vs_physical_mm": round(baseline_mm - ref["physical_baseline_mm"], 2),
            "estimated_pos_to_in_from_mm": [round(float(v), 2) for v in pos_mm],
            "note": ref["note"],
        }
        if "codex_indirect_baseline_mm" in ref:
            entry["codex_indirect_baseline_mm"] = ref["codex_indirect_baseline_mm"]
        if "physical_dy_mm" in ref:
            entry["estimated_dy_mm"] = round(float(pos_mm[1]), 2)
            entry["physical_ref_dy_mm"] = ref["physical_dy_mm"]
        if "physical_pitch_deg_range" in ref and "pitch" in rot:
            entry["estimated_pitch_deg"] = round(float(rot["pitch"]), 2)
            entry["physical_ref_pitch_deg_range"] = list(ref["physical_pitch_deg_range"])
        comparison[key] = entry
    return comparison


def _draw_epipolar_guides(canvas, size, axis):
    step = max(24, size[axis] // 14)
    total_w = canvas.shape[1]
    total_h = canvas.shape[0]
    for idx, pos in enumerate(range(step, size[axis], step)):
        color = (85, 225, 115) if idx % 2 == 0 else (235, 210, 65)
        if axis == 1:
            cv.line(canvas, (0, pos), (total_w - 1, pos), color, 1, cv.LINE_AA)
            cv.putText(canvas, f"y={pos}", (size[0] + 6, pos - 3), cv.FONT_HERSHEY_SIMPLEX, 0.34, color, 1, cv.LINE_AA)
        else:
            cv.line(canvas, (pos, 0), (pos, total_h - 1), color, 1, cv.LINE_AA)
    if axis == 1:
        cv.line(canvas, (size[0], 0), (size[0], total_h - 1), (220, 235, 235), 1)
    else:
        cv.line(canvas, (0, size[1]), (total_w - 1, size[1]), (220, 235, 235), 1)


def _with_header(image, text):
    header_h = 34
    header = np.full((header_h, image.shape[1], 3), (24, 42, 46), dtype=np.uint8)
    cv.putText(header, text, (12, 23), cv.FONT_HERSHEY_SIMPLEX, 0.54, (235, 248, 245), 1, cv.LINE_AA)
    return np.vstack((header, image))


def rectification(out, result, reserved, corners, read_image):
    transform = result["transforms"]["left0_a_right0"]
    a, b = "left0", "right0"
    A, B = result["optics"][a], result["optics"][b]
    size = A["size_px"]
    # Both optical models first map rays to a shared, distortion-free virtual imager.
    R1, R2, P1, P2, Q, _, _ = cv.stereoRectify(
        A["K"],
        None,
        B["K"],
        None,
        size,
        transform["R"],
        transform["t_m"],
        flags=cv.CALIB_ZERO_DISPARITY,
        alpha=0,
    )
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
        errors.extend(np.abs(lp[:, axis] - rp[:, axis]))
        if example is None or len(ids) > example[0]:
            example = len(ids), record, lp, rp
    if example is None or not np.isfinite(errors).all():
        raise ValueError("No se pudo medir la alineación sobre las poses de validación.")
    _, record, lp_ex, rp_ex = example
    p50 = float(np.median(errors))
    p95 = float(np.percentile(errors, 95))
    baseline_mm = float(transform.get("baseline_mm", 1000.0 * np.linalg.norm(transform["t_m"])))

    raw_panels = []
    for name, optics, rotation, projection in ((a, A, R1, P1), (b, B, R2, P2)):
        img = undistorted(read_image(record, name), optics, rotation, projection, size)
        img = cv.cvtColor(img, cv.COLOR_GRAY2BGR) if img.ndim == 2 else img
        cv.putText(img, f"{NAMES[name]} rectificada", (12, 26), cv.FONT_HERSHEY_SIMPLEX, 0.65, (80, 245, 130), 2, cv.LINE_AA)
        raw_panels.append(img)

    combined = np.hstack(raw_panels) if axis == 1 else np.vstack(raw_panels)
    _draw_epipolar_guides(combined, size, axis)
    header_txt = (
        f"L0-R0 Rectificado · Separacion {baseline_mm:.1f} mm · "
        f"Error vertical ({'Y' if axis == 1 else 'X'}) p50 {p50:.2f} px / p95 {p95:.2f} px · Pose #{record['id']}"
    )
    save_image(out / "estereo_rectificado.png", _with_header(combined, header_txt))

    corners_img = np.hstack(raw_panels) if axis == 1 else np.vstack(raw_panels)
    _draw_epipolar_guides(corners_img, size, axis)
    offset = np.array([size[0], 0]) if axis == 1 else np.array([0, size[1]])
    for p_l, p_r in zip(lp_ex, rp_ex):
        q_l = tuple(np.rint(p_l).astype(int))
        q_r = tuple(np.rint(p_r + offset).astype(int))
        cv.circle(corners_img, q_l, 4, (90, 250, 140), 1, cv.LINE_AA)
        cv.circle(corners_img, q_r, 4, (90, 250, 140), 1, cv.LINE_AA)
        cv.drawMarker(corners_img, (q_r[0], q_l[1]) if axis == 1 else (q_l[0], q_r[1]), (255, 225, 60), cv.MARKER_CROSS, 8, 1)
    save_image(
        out / "estereo_rectificado_esquinas.png",
        _with_header(corners_img, f"{header_txt} · Circulo=detectada, Cruz=linea epipolar L0"),
    )

    result["rectification"] = {
        "size_px": size,
        "R1": R1,
        "R2": R2,
        "P1": P1,
        "P2": P2,
        "Q": Q,
        "cross_axis": "y" if axis == 1 else "x",
        "p50_px": p50,
        "p95_px": p95,
        "corner_count": len(errors),
        "preview_pose_id": record["id"],
    }
    if p95 > 1:
        result["warnings"].append("L0–R0: desalineación p95 superior a 1 px. Añade poses comunes por los bordes.")
    if axis != 1:
        result["warnings"].append("L0–R0: revisa la orientación del montaje. La disparidad resultó vertical.")


def calibrate_attempt(
    root: Path,
    captures,
    config,
    target,
    revision,
    mode="rig",
    *,
    prior_intrinsics=None,
    intrinsics_policy="preserve",
    runs_root=None,
):
    cameras = MODE_CAMERAS[mode]
    pairs = tuple(pair for pair in PAIRS if all(name in cameras for name in pair))
    optional_cameras = ("rgb",) if mode == "stereo_rgb" else ()

    scoped = []
    for record in captures:
        views = {name: value for name, value in record["views"].items() if name in cameras}
        if views:
            scoped.append(record | {"views": views, "pairs": [pair for pair in record["pairs"] if tuple(pair) in pairs]})
    captures = scoped
    out = root / "intentos" / datetime_slug()
    out.mkdir()
    write_json(out / "poses.json", captures)

    observations = {
        record["id"]: {name: Acquisition.unpack(view) for name, view in record["views"].items()}
        for record in captures
    }
    splits = {record["id"]: record["partition"] for record in captures}
    pair_data = {
        pair: {
            record["id"]: {name: observations[record["id"]][name] for name in pair}
            for record in captures
            if pair in map(tuple, record["pairs"])
        }
        for pair in pairs
    }

    fixed_optics = None
    priors_used = {}
    prior_intrinsics = prior_intrinsics or {}
    if intrinsics_policy == "preserve" and prior_intrinsics:
        fixed_optics = {}
        for cam in cameras:
            entry = prior_intrinsics.get(cam)
            if entry:
                fixed_optics[cam] = optics_dict_from_prior(entry)
                priors_used[cam] = {
                    "session": entry["session"],
                    "attempt": entry["attempt"],
                    "rig_relpath": entry["rig_relpath"],
                    "held_out_p95_px": entry["held_out_p95_px"],
                }
    elif intrinsics_policy == "refine" and prior_intrinsics and runs_root is not None:
        synth_id = -1
        for cam in cameras:
            entry = prior_intrinsics.get(cam)
            if not entry:
                continue
            prior_poses = load_prior_poses(runs_root, entry, cam)
            if not prior_poses:
                continue
            existing_descs = [
                np.asarray(r["views"][cam]["descriptor"], dtype=np.float32)
                for r in captures
                if cam in r["views"]
            ]
            expected_size = tuple(int(v) for v in entry["size_px"])
            added = 0
            for item in prior_poses:
                if item["view"].size != expected_size:
                    continue
                if all(distinct(item["descriptor"], ed) for ed in existing_descs):
                    observations[synth_id] = {cam: item["view"]}
                    splits[synth_id] = item["partition"]
                    existing_descs.append(item["descriptor"])
                    synth_id -= 1
                    added += 1
            priors_used[cam] = {
                "session": entry["session"],
                "attempt": entry["attempt"],
                "rig_relpath": entry["rig_relpath"],
                "prior_held_out_p95_px": entry["held_out_p95_px"],
                "reused_poses": added,
            }

    result = solve(
        observations,
        target,
        ("pinhole", "fisheye"),
        splits=splits,
        pair_observations=pair_data,
        cameras=cameras,
        fixed_optics=fixed_optics,
        optional_cameras=optional_cameras,
    )
    if intrinsics_policy == "refine" and priors_used:
        for cam, info in priors_used.items():
            if cam in result["optics"] and cam in result["diagnostics"]:
                new_p95 = float(result["optics"][cam]["held_out_p95_px"])
                old_p95 = float(info["prior_held_out_p95_px"])
                result["diagnostics"][cam]["prior_comparison"] = {
                    "prior_p95_px": old_p95,
                    "refined_p95_px": new_p95,
                    "delta_p95_px": new_p95 - old_p95,
                    "reused_poses": info["reused_poses"],
                }

    reserved = [record for record in captures if record["partition"] == "test"]
    result.update(
        {
            "session": config,
            "mode": mode,
            "intrinsics_policy": intrinsics_policy if priors_used else "scratch",
            "priors_used": priors_used,
            "physical_reference": physical_reference_comparison(result["transforms"]),
            "solver_commit": revision,
            "opencv_version": cv.__version__,
            "created_utc": utc_now(),
            "validation_pose_ids": [record["id"] for record in reserved],
            "convention": "OpenCV optical axes +X right, +Y down, +Z forward. p_to=R*p_from+t_m",
        }
    )
    closure = result["diagnostics"].get("closure")
    if closure and (closure["rotation_deg"] > 1 or closure["translation_m"] > 0.010):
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
            if not candidates:
                continue
            try:
                scores = []
                for record in candidates:
                    view = observations[record["id"]][name]
                    points = validation_points(view, corners, optics)
                    if points is not None:
                        measured, predicted = points
                        rms = float(np.sqrt(np.mean(np.sum((predicted - measured) ** 2, axis=1))))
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

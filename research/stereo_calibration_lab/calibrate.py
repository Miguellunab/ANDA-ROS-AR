"""Estimate camera optics and relative transforms from static ChArUco holds."""
import argparse
import csv
from dataclasses import dataclass
from itertools import combinations
import json
from pathlib import Path

import cv2 as cv
import numpy as np

from research.multisensor_benchmark.loader import MultisensorSession
from .boards import SQUARE_MM, board

CAMERAS = ("left0", "right0", "rgb")
PAIRS = tuple(combinations(CAMERAS, 2))
MIN_TRAIN, MIN_HELD_OUT = 9, 3
CRITERIA = (cv.TERM_CRITERIA_EPS | cv.TERM_CRITERIA_COUNT, 80, 1e-9)
VIRTUAL_K = np.array([[320., 0, 320.], [0, 320., 240.], [0, 0, 1.]])
VIRTUAL_SIZE = (640, 480)


@dataclass
class View:
    ids: np.ndarray
    xy: np.ndarray
    size: tuple


def detect(image, detector, target):
    if image is None:
        return None
    gray = cv.cvtColor(image, cv.COLOR_BGR2GRAY) if image.ndim == 3 else image
    corners, ids, _, _ = detector.detectBoard(gray)
    if ids is None or len(ids) < 8 or target.checkCharucoCornersCollinear(ids):
        return None
    return View(ids.ravel(), corners.reshape(-1, 2), gray.shape[::-1])


def read_holds(path):
    with path.open(newline="") as stream:
        holds = [(float(row["inicio_s"]), float(row["fin_s"])) for row in csv.DictReader(stream)]
    for i, (a, b) in enumerate(holds):
        if not np.isfinite([a, b]).all() or a < 0 or b-a < .4 or (i and a < holds[i-1][1]):
            raise ValueError(f"Pausa {i+1}: requiere al menos 0.4 s, sin solapamiento y en orden")
    return holds


def collect(session, holds, target, out):
    detector = cv.aruco.CharucoDetector(target)
    stereo, rgb = session.load_stereo_index(), session.load_rgb_index()
    observations = {}
    with (out / "capturas.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["pausa", "inicio_s", "fin_s", "estereo_s", "rgb_s", "brecha_host_ms", *CAMERAS])
        for i, (start, end) in enumerate(holds):
            mid = (start+end)/2
            # One independent pose per hold; central samples avoid the motion between poses.
            scan = [m for m in stereo if start+.1 <= m.t_s <= end-.1 and m.mask & 3 == 3]
            subset = sorted(scan, key=lambda m: abs(m.t_s-mid))[:7]
            rgb_subset = [m for m in rgb if start+.1 <= m.t_s <= end-.1]
            candidates = []
            rgb_views = {}
            for s in subset or [None]:
                reference = s.t_s if s is not None else mid
                nearest = min(rgb_subset, key=lambda m: abs(m.t_s-reference), default=None)
                if nearest and abs(nearest.t_s-reference) > .10:
                    nearest = None
                planes = session.decode_stereo(s.sequence) if s is not None else {}
                if nearest:
                    if nearest.sequence not in rgb_views:
                        rgb_views[nearest.sequence] = detect(session.decode_rgb(nearest.sequence), detector, target)
                views = {name: (rgb_views.get(nearest.sequence) if nearest else None)
                         if name == "rgb" else detect(planes.get(name), detector, target) for name in CAMERAS}
                views = {name: view for name, view in views.items() if view is not None}
                score = (len(views), sum(len(v.ids) for v in views.values()), -abs(reference-mid))
                candidates.append((score, s, nearest, views))
            _, s, nearest, views = max(candidates, key=lambda item: item[0])
            observations[i] = views
            writer.writerow([i+1, start, end, s.t_s if s else "", nearest.t_s if nearest else "",
                             round(1000*abs(nearest.t_s-s.t_s), 2) if s and nearest else "",
                             *(len(views[name].ids) if name in views else 0 for name in CAMERAS)])
    return observations


def train_optics(views, corners, model):
    size, = {view.size for view in views}
    objs = [corners[v.ids].reshape(-1, 1, 3) for v in views]
    imgs = [v.xy.reshape(-1, 1, 2) for v in views]
    if model == "fisheye":
        flags = cv.fisheye.CALIB_RECOMPUTE_EXTRINSIC | cv.fisheye.CALIB_CHECK_COND | cv.fisheye.CALIB_FIX_SKEW
        rms, K, D, _, _ = cv.fisheye.calibrate(objs, imgs, size, None, None, flags=flags, criteria=CRITERIA)
    else:
        rms, K, D, _, _ = cv.calibrateCamera(objs, imgs, size, None, None, criteria=CRITERIA)
    if not np.isfinite(K).all() or not np.isfinite(D).all() or min(K[0, 0], K[1, 1]) <= 0:
        raise ValueError("Parámetros ópticos no finitos o inválidos")
    return {"model": model, "K": K, "D": D, "size_px": size, "train_rms_px": rms}


def normalized(xy, optics):
    undistort = cv.fisheye.undistortPoints if optics["model"] == "fisheye" else cv.undistortPoints
    return undistort(xy.reshape(-1, 1, 2), optics["K"], optics["D"]).reshape(-1, 2)


def pose(obj, xy, optics):
    norm = normalized(xy, optics)
    ok, r, t = cv.solvePnP(obj, norm, np.eye(3), None)
    if not ok or not np.isfinite(t).all() or t[2, 0] <= 0:
        raise ValueError("Pose del patrón inválida")
    return r, t


def project(obj, r, t, optics):
    project_points = cv.fisheye.projectPoints if optics["model"] == "fisheye" else cv.projectPoints
    return project_points(obj.reshape(-1, 1, 3), r, t, optics["K"], optics["D"])[0].reshape(-1, 2)


def validation_points(view, corners, optics):
    obj, xy = corners[view.ids], view.xy
    # Recover pose from a subset, score different corners on the reserved hold.
    keep = ((view.ids % 4) + (view.ids // 4)) % 2 == 0
    if min(keep.sum(), (~keep).sum()) < 4:
        return None
    r, t = pose(obj[keep], xy[keep], optics)
    return xy[~keep], project(obj[~keep], r, t, optics)


def optical_scores(views, corners, optics):
    errors, per_view = [], []
    for view in views:
        points = validation_points(view, corners, optics)
        if points is None:
            continue
        measured, predicted = points
        residuals = np.linalg.norm(predicted-measured, axis=1)
        errors.extend(residuals)
        per_view.append(float(np.sqrt(np.mean(residuals**2))))
    if len(errors) < 12 or not np.isfinite(errors).all():
        raise ValueError("Validación óptica insuficiente")
    return {"held_out_corner_count": len(errors), "held_out_p50_px": np.median(errors),
            "held_out_p95_px": np.percentile(errors, 95), "held_out_per_view_rms_px": per_view}


def virtual(xy, optics):
    return (normalized(xy, optics)*320 + [320, 240]).astype(np.float32)


def common_corners(a, b, corners):
    ids, ia, ib = np.intersect1d(a.ids, b.ids, return_indices=True)
    if len(ids) >= 8 and np.linalg.matrix_rank(corners[ids, :2] - corners[ids[0], :2]) == 2:
        return ids, ia, ib
    return None


def transform_geometry(R, t_m):
    """Compute intuitive baseline, 3D offset of `to` in `from` frame, and Euler/axis angles."""
    t_vec = np.asarray(t_m, dtype=np.float64).reshape(3, 1)
    R_mat = np.asarray(R, dtype=np.float64)
    pos_to_in_from_mm = (-R_mat.T @ t_vec).ravel() * 1000.0
    baseline_mm = float(1000.0 * np.linalg.norm(t_vec))
    rot_total_deg = float(np.degrees(np.linalg.norm(cv.Rodrigues(R_mat)[0])))
    pitch_deg = float(np.degrees(np.arctan2(R_mat[1, 2], R_mat[2, 2])))
    yaw_deg = float(np.degrees(np.arctan2(R_mat[0, 2], R_mat[2, 2])))
    roll_deg = float(np.degrees(np.arctan2(R_mat[1, 0], R_mat[0, 0])))
    return {
        "baseline_mm": baseline_mm,
        "pos_to_in_from_mm": pos_to_in_from_mm,
        "rotation_deg": {
            "total": rot_total_deg,
            "pitch": pitch_deg,
            "yaw": yaw_deg,
            "roll": roll_deg,
        },
    }


def solve_pair(name_a, name_b, train, test, corners, optics):
    A, B = optics[name_a], optics[name_b]
    obj, img_a, img_b = [], [], []
    for entry in train:
        if name_a not in entry or name_b not in entry:
            continue
        a, b = entry[name_a], entry[name_b]
        common = common_corners(a, b, corners)
        if common is None:
            continue
        ids, ia, ib = common
        obj.append(corners[ids])
        img_a.append(virtual(a.xy[ia], A))
        img_b.append(virtual(b.xy[ib], B))
    test_pairs = [(row[name_a], row[name_b]) for row in test if name_a in row and name_b in row]
    if len(obj) < MIN_TRAIN or len(test_pairs) < MIN_HELD_OUT:
        raise ValueError(f"Faltan pausas comunes: {len(obj)} de ajuste y {len(test_pairs)} de validación")
    zero = np.zeros(5)
    rms, _, _, _, _, R, T, _, _ = cv.stereoCalibrate(
        obj, img_a, img_b, VIRTUAL_K.copy(), zero.copy(), VIRTUAL_K.copy(), zero.copy(),
        VIRTUAL_SIZE, flags=cv.CALIB_FIX_INTRINSIC, criteria=CRITERIA)
    if not np.isfinite(R).all() or not np.isfinite(T).all() or np.linalg.norm(T) == 0:
        raise ValueError("Transformación no finita o sin separación")
    errors = []
    for a, b in test_pairs:
        r, t = pose(corners[a.ids], a.xy, A)
        pred = project(corners[b.ids], cv.Rodrigues(R @ cv.Rodrigues(r)[0])[0], R @ t+T, B)
        errors.extend(np.linalg.norm(pred-b.xy, axis=1))
    if not np.isfinite(errors).all():
        raise ValueError("Error de validación no finito")
    geom = transform_geometry(R, T)
    return {
        "from": name_a,
        "to": name_b,
        "R": R,
        "t_m": T.ravel(),
        "baseline_mm": geom["baseline_mm"],
        "pos_to_in_from_mm": geom["pos_to_in_from_mm"],
        "rotation_deg": geom["rotation_deg"],
        "train_holds": len(obj),
        "validation_holds": len(test_pairs),
        "train_rms_virtual_px": rms,
        "validation_transfer_p50_px": np.median(errors),
        "validation_transfer_p95_px": np.percentile(errors, 95),
    }


def solve(
    observations,
    target,
    model_options,
    *,
    splits=None,
    pair_observations=None,
    cameras=CAMERAS,
    fixed_optics=None,
    optional_cameras=(),
):
    """Use explicit capture partitions when provided, preserving the offline CLI defaults."""
    corners = target.getChessboardCorners()
    if splits is None:
        splits = {i: "train" if i % 4 != 3 else "test" for i in observations}

    def partition(rows, name):
        return [views for i, views in rows.items() if splits[i] == name]

    train, validation, test = [partition(observations, group) for group in ("train", "tune", "test")]
    optics, transformations, diagnostics, warnings = {}, {}, {}, []
    active_pairs = tuple(combinations(cameras, 2))
    fixed_optics = fixed_optics or {}
    optional_set = set(optional_cameras)

    for name in cameras:
        is_optional = name in optional_set
        a, b = [[v[name] for v in group if name in v] for group in (train, test)]
        diagnostics[name] = {"train_holds": len(a), "validation_holds": len(b), "models": {}}

        if name in fixed_optics:
            opt = dict(fixed_optics[name])
            opt["K"] = np.asarray(opt["K"], dtype=np.float64)
            opt["D"] = np.asarray(opt["D"], dtype=np.float64)
            opt["size_px"] = tuple(int(v) for v in opt["size_px"])
            all_views = a + b
            if all_views and len({v.size for v in all_views} | {opt["size_px"]}) != 1:
                msg = f"{name}: resolución incompatible con los intrínsecos previos"
                if is_optional:
                    diagnostics[name]["optional_skipped"] = msg
                else:
                    warnings.append(msg)
                continue
            diagnostics[name]["source"] = "prior_preserved"
            diagnostics[name]["validated_on_new_poses"] = False
            if b:
                try:
                    score = optical_scores(b, corners, opt)
                    opt = opt | score
                    diagnostics[name]["validated_on_new_poses"] = True
                except (cv.error, ValueError):
                    pass
            diagnostics[name]["models"][opt["model"]] = {"held_out_p95_px": opt["held_out_p95_px"]}
            optics[name] = opt
            continue

        candidates = []
        if len(a) < MIN_TRAIN or len(b) < MIN_HELD_OUT:
            if is_optional:
                diagnostics[name]["optional_skipped"] = True
            else:
                warnings.append(f"{name}: faltan pausas con detecciones (mínimo 9 ajuste, 3 validación)")
            continue
        if len({v.size for v in a + b}) != 1:
            if is_optional:
                diagnostics[name]["optional_skipped"] = True
            else:
                warnings.append(f"{name}: resolución variable; repetir con un solo modo")
            continue
        observed = np.vstack([v.xy for v in a])
        size = a[0].size
        span = np.ptp(observed, axis=0) / size
        diagnostics[name]["observed_span_fraction_xy"] = span
        if min(span) < 0.65:
            warnings.append(f"{name}: cobertura escasa; añadir vistas cerca de los bordes")
        tuning = [v[name] for v in validation if name in v]
        independent = bool(validation)
        if independent and len(tuning) < MIN_HELD_OUT:
            if is_optional:
                diagnostics[name]["optional_skipped"] = True
            else:
                warnings.append(f"{name}: faltan vistas para comparar modelos")
            continue
        for model in model_options:
            try:
                optical = train_optics(a, corners, model)
                score = optical_scores(tuning if independent else b, corners, optical)
                diagnostics[name]["models"][model] = score
                candidates.append(optical | score)
            except (cv.error, ValueError) as error:
                diagnostics[name]["models"][model] = str(error)
        if candidates:
            selected = min(candidates, key=lambda model: model["held_out_p95_px"])
            try:
                optics[name] = selected | optical_scores(b, corners, selected) if independent else selected
            except (cv.error, ValueError) as error:
                warnings.append(f"{name}: validación independiente fallida ({error})")
                continue
            if optics[name]["held_out_p95_px"] > 2:
                warnings.append(f"{name}: error p95 óptico superior a 2 px; revisar capturas")
        else:
            warnings.append(f"{name}: ningún modelo válido")

    for a, b in active_pairs:
        if a not in optics or b not in optics:
            continue
        pair_optional = a in optional_set or b in optional_set
        pair_train, pair_test = train, test
        if pair_observations is not None:
            rows = pair_observations[a, b]
            pair_train, pair_test = partition(rows, "train"), partition(rows, "test")
        if pair_optional:
            n_train = sum(
                1 for row in pair_train
                if a in row and b in row and common_corners(row[a], row[b], corners) is not None
            )
            n_test = sum(1 for row in pair_test if a in row and b in row)
            if n_train < MIN_TRAIN or n_test < MIN_HELD_OUT:
                diagnostics.setdefault("optional_pairs", {})[f"{a}_a_{b}"] = {
                    "train_holds": n_train,
                    "validation_holds": n_test,
                    "skipped": True,
                }
                continue
        try:
            transform = solve_pair(a, b, pair_train, pair_test, corners, optics)
            transformations[f"{a}_a_{b}"] = transform
            if transform["validation_transfer_p95_px"] > 3:
                warnings.append(f"{a}→{b}: error de transferencia p95 superior a 3 px")
        except (cv.error, ValueError) as error:
            if pair_optional:
                diagnostics.setdefault("optional_pairs", {})[f"{a}_a_{b}"] = {
                    "skipped": True,
                    "reason": str(error),
                }
            else:
                warnings.append(f"{a}→{b}: {error}")

    if len(transformations) == 3:
        lr, lc, rc = [transformations[k] for k in ("left0_a_right0", "left0_a_rgb", "right0_a_rgb")]
        drift = lc["R"].T @ rc["R"] @ lr["R"]
        diagnostics["closure"] = {
            "rotation_deg": np.degrees(np.linalg.norm(cv.Rodrigues(drift)[0])),
            "translation_m": np.linalg.norm(rc["R"] @ lr["t_m"] + rc["t_m"] - lc["t_m"]),
        }

    required_cameras = [c for c in cameras if c not in optional_set]
    required_pairs = tuple(combinations(required_cameras, 2))
    complete = (
        all(c in optics for c in required_cameras)
        and all(f"{a}_a_{b}" in transformations for a, b in required_pairs)
    )
    return {
        "optics": optics,
        "transforms": transformations,
        "diagnostics": diagnostics,
        "warnings": warnings,
        "complete": complete,
    }


def serializable(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    raise TypeError(type(value))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument("--holds", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True, help="Carpeta nueva, sin sobreescritura")
    parser.add_argument("--pattern", choices=SQUARE_MM, required=True)
    parser.add_argument("--measured-100mm", type=float, required=True,
                        help="Longitud medida entre las marcas del PDF")
    parser.add_argument("--model", choices=("auto", "pinhole", "fisheye"), default="auto")
    args = parser.parse_args()
    if not .99 <= args.measured_100mm/100 <= 1.01:
        parser.error("La barra difiere más del 1 %; reimprime al tamaño real")
    holds = read_holds(args.holds)
    square_mm = SQUARE_MM[args.pattern]*args.measured_100mm/100
    target = board(square_mm)
    args.out.mkdir(parents=True, exist_ok=False)
    models = ("pinhole", "fisheye") if args.model == "auto" else (args.model,)
    with MultisensorSession(args.session) as session:
        observations = collect(session, holds, target, args.out)
    result = solve(observations, target, models)
    result.update({"square_mm": square_mm, "pattern": args.pattern,
                   "convention": "OpenCV optical axes +X right, +Y down, +Z forward. p_to=R*p_from+t_m"})
    (args.out / "rig.json").write_text(json.dumps(result, ensure_ascii=False, indent=2,
                                                  default=serializable, allow_nan=False)+"\n")
    print(f"Cámaras {len(result['optics'])}/3; transformaciones {len(result['transforms'])}/3. {args.out}")
    for warning in result["warnings"]:
        print(warning)
    return 0 if result["complete"] else 2


if __name__ == "__main__":
    raise SystemExit(main())

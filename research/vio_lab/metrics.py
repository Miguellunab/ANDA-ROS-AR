"""Compare position estimates in EuRoC CSV format on shared supported timestamps."""

import argparse
import csv
import json
from pathlib import Path

import numpy as np

MS = 1_000_000


def series(path, values=0):
    with path.open(newline="") as source:
        rows = [row for row in csv.reader(source) if row and not row[0].lstrip().startswith("#")]
    ns = np.asarray([int(row[0]) for row in rows], dtype=np.int64)
    data = np.asarray([row[1:1 + values] for row in rows], dtype=float)
    if len(ns) < 2 or np.any(np.diff(ns) <= 0) or not np.isfinite(data).all():
        raise ValueError(f"Serie insuficiente, desordenada o inválida: {path}")
    return ns, data


def nearest(stamps, queries):
    right = np.searchsorted(stamps, queries).clip(1, len(stamps) - 1)
    left = right - 1
    return np.where(queries - stamps[left] <= stamps[right] - queries, left, right)


def ground_truth_positions(stamps, positions, queries):
    right = np.searchsorted(stamps, queries, side="right").clip(1, len(stamps) - 1)
    left = right - 1
    span = stamps[right] - stamps[left]
    fraction = (queries - stamps[left]) / span
    valid = (fraction >= 0) & (fraction <= 1) & ((span <= 30 * MS) | (fraction == 0) | (fraction == 1))
    return positions[left] + fraction[:, None] * (positions[right] - positions[left]), valid


def rigid_align(estimate, reference):
    estimate_center = estimate.mean(axis=0)
    reference_center = reference.mean(axis=0)
    centered = estimate - estimate_center
    u, singular, vh = np.linalg.svd(centered.T @ (reference - reference_center))
    if singular[1] <= 1e-12:
        raise ValueError("El tramo común necesita movimiento en al menos dos ejes para el ajuste SE(3)")
    reflection = np.diag([1.0, 1.0, np.linalg.det(u @ vh)])
    return centered @ u @ reflection @ vh + reference_center


def compare(dataset, runs):
    mav = dataset / "mav0"
    camera, _ = series(mav / "cam0/data.csv")
    right, _ = series(mav / "cam1/data.csv")
    if not np.array_equal(camera, right):
        raise ValueError("Los índices de los dos sensores estéreo difieren")
    gt_path = next((mav / name / "data.csv" for name in ("state_groundtruth_estimate0", "gt", "mocap0")
                    if (mav / name / "data.csv").is_file()), None)
    if gt_path is None:
        raise ValueError("El dataset carece de referencia de posición")
    gt_ns, gt_xyz = series(gt_path, 3)
    tracks = []
    common = np.arange(len(camera))
    for run in runs:
        stamp, estimate = series(run / "trajectory.csv", 3)
        index = nearest(camera, stamp)
        if np.max(np.abs(camera[index] - stamp)) > 20 * MS or np.any(np.diff(index) <= 0):
            raise ValueError(f"Poses sin correspondencia estéreo unívoca en {run}")
        reference, valid = ground_truth_positions(gt_ns, gt_xyz, stamp)
        tracks.append((run, index, estimate, reference))
        common = np.intersect1d(common, index[valid], assume_unique=True)
    if len(common) < 3:
        raise ValueError("Menos de tres poses comunes con referencia")

    common_ns = camera[common]
    later = nearest(common_ns, common_ns + 1000 * MS)
    one_second = np.abs(common_ns[later] - common_ns - 1000 * MS) <= 25 * MS
    duration = (camera[-1] - camera[0]) / 1e9
    results = {"stereo_pairs": len(camera), "dataset_duration_s": duration,
               "common_poses": len(common), "gt": str(gt_path.relative_to(dataset)), "runs": {}}
    for run, index, est, gt in tracks:
        timing = dict(line.split("=", 1) for line in (run / "time.txt").read_text().splitlines())
        wall, user, system, rss = (float(timing[key]) for key in ("wall_s", "user_s", "system_s", "peak_rss_kib"))
        selection = np.searchsorted(index, common)
        error = rigid_align(est[selection], gt[selection]) - gt[selection]
        ate = np.linalg.norm(error, axis=1)
        displacement = np.linalg.norm((error[later] - error)[one_second], axis=1)
        gaps = np.diff(camera[index]) / 1e9
        results["runs"][run.name] = {
            "wall_s": wall, "cpu_s": user + system, "cpu_ms_per_input_pair": (user + system) * 1000 / len(camera),
            "dataset_seconds_per_wall_second": duration / wall, "peak_rss_mib": rss / 1024,
            "poses": len(index), "coverage_pct": 100 * len(index) / len(camera),
            "first_pose_s": (camera[index[0]] - camera[0]) / 1e9,
            "trailing_without_pose_s": (camera[-1] - camera[index[-1]]) / 1e9,
            "pose_gaps_over_100ms": int((gaps > 0.100).sum()), "max_pose_gap_s": float(gaps.max()),
            "ate_rmse_m": float(np.sqrt(np.mean(ate**2))), "ate_p95_m": float(np.percentile(ate, 95)),
            "displacement_error_1s_p95_m": float(np.percentile(displacement, 95)) if displacement.size else None,
        }
    return results


def self_check():
    gt = np.array([[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]])
    rotated = gt[:, [1, 2, 0]] + [3., 5., 2.]
    np.testing.assert_allclose(rigid_align(rotated, gt), gt, atol=1e-12)
    assert not np.allclose(rigid_align(rotated * 2, gt), gt)
    ns = np.array([0, 10, 80, 90]) * MS
    np.testing.assert_array_equal(nearest(ns, np.array([0, 7, 85, 92]) * MS), [0, 1, 2, 3])
    interp, valid = ground_truth_positions(ns, gt, np.array([-1, 5, 20, 80, 90, 91]) * MS)
    np.testing.assert_array_equal(valid, [False, True, False, True, True, False])
    np.testing.assert_allclose(interp[1], [0.5, 0., 0.])


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("dataset", type=Path, nargs="?")
    cli.add_argument("runs", type=Path, nargs="*")
    cli.add_argument("--self-check", action="store_true")
    args = cli.parse_args()
    if args.self_check:
        self_check()
    elif args.dataset and len(args.runs) >= 2 and len({run.name for run in args.runs}) == len(args.runs):
        print(json.dumps(compare(args.dataset, args.runs), indent=2, allow_nan=False))
    else:
        cli.error("Indique un dataset y al menos dos directorios de corrida con nombres distintos")

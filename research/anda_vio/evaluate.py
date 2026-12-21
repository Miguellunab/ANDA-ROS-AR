#!/usr/bin/env python3
"""Métricas de la pose causal frente a la referencia. Uso: evaluate.py DATASET CORRIDA...

Con varias corridas, la precisión se mide además en el tramo válido común (clave "common")."""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "vio_lab"))
from metrics import ground_truth_positions, rigid_align, series  # noqa: E402


def rotations(q):
    """Cuaterniones Hamilton wxyz -> matrices."""
    w, x, y, z = (q / np.linalg.norm(q, axis=1, keepdims=True)).T
    return np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
                     2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
                     2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], 1).reshape(-1, 3, 3)


def angle(r):
    return np.degrees(np.arccos(np.clip((np.trace(r, axis1=1, axis2=2) - 1) / 2, -1, 1)))


def gt_rotations(stamps, q, queries):
    q = q.copy()
    flips = np.cumprod(np.r_[1, np.where(np.sum(q[1:] * q[:-1], 1) < 0, -1, 1)])
    q *= flips[:, None]
    return rotations(np.stack([np.interp(queries - stamps[0], stamps - stamps[0], q[:, i]) for i in range(4)], 1))


def evaluate(dataset, run, only=None):
    """`only`: marcas de tiempo a las que limitar la precisión (tramo común entre corridas)."""
    mav = Path(dataset) / "mav0"
    gt_path = next(p for p in (mav / n / "data.csv" for n in ("state_groundtruth_estimate0", "mocap0")) if p.is_file())
    gt_ns, gt = series(gt_path, 7)
    camera, _ = series(mav / "cam0/data.csv")
    stamps, data = series(Path(run) / "trajectory.csv", 8)
    stats = {k: float(v) for k, v in (line.split("=") for name in ("stats.txt", "time.txt")
                                      for line in (Path(run) / name).read_text().split())}
    reference, supported = ground_truth_positions(gt_ns, gt[:, :3], stamps)
    valid = supported & (data[:, 7] == 1) & (stamps >= camera[0])
    total = stats["duration_s"]
    cpu = stats["cpu_vision_s"] + stats["cpu_imu_s"]
    result = {"cpu_vio_pct_core": 100 * cpu / total, "cpu_vision_s": stats["cpu_vision_s"],
              "cpu_imu_s": stats["cpu_imu_s"], "cpu_decode_s": stats["cpu_decode_s"],
              "rss_mib": stats["peak_rss_kib"] / 1024, "visual_hz": stats["updates"] / total,
              "update_ms_p95": stats["update_ms_p95"], "first_valid_s": stats["first_valid_s"],
              "valid_pct": 100 * np.sum((data[:, 7] == 1) & (stamps >= camera[0]))
              * np.median(np.diff(stamps)) / (camera[-1] - camera[0])}
    result["valid_stamps"] = stamps[valid]
    if only is not None:
        valid &= np.isin(stamps, only)
    if valid.sum() < 100:
        return result
    ns, pos, ref = stamps[valid], data[valid, :3], reference[valid]
    estimate_r = rotations(data[valid, 3:7])
    reference_r = gt_rotations(gt_ns, gt[:, 3:7], ns)
    aligned = rigid_align(pos, ref)
    error = aligned - ref
    # Rotación mundo estimado -> mundo referencia (la del ajuste de posición).
    a, b = pos - pos.mean(0), aligned - aligned.mean(0)
    u, _, vh = np.linalg.svd(a.T @ b)
    world = (u @ np.diag([1, 1, np.linalg.det(u @ vh)]) @ vh).T
    orientation = angle(np.transpose(reference_r, (0, 2, 1)) @ world @ estimate_r)
    # Inclinación respecto a la gravedad: lo que hace que una línea se despegue del suelo.
    up_est = estimate_r[:, 2, :]
    up = np.einsum("nij,nj->i", reference_r, up_est)
    up_ref = np.einsum("nij,i->nj", reference_r, up / np.linalg.norm(up))
    tilt = np.degrees(np.arccos(np.clip(np.sum(up_ref * up_est, 1), -1, 1)))
    # Saltos: cambio del error entre muestras de salida consecutivas (lo que se ve temblar).
    consecutive = np.diff(ns) < 7_500_000
    jump = 1000 * np.linalg.norm(np.diff(error, axis=0), axis=1)[consecutive]
    later = np.searchsorted(ns, ns + 1_000_000_000).clip(0, len(ns) - 1)
    pair = np.abs(ns[later] - ns - 1_000_000_000) < 10_000_000
    drift = np.linalg.norm(error[later] - error, axis=1)[pair]
    rms = lambda v: float(np.sqrt(np.mean(v ** 2)))
    step = angle(np.transpose(estimate_r[:-1], (0, 2, 1)) @ estimate_r[1:])
    truth = angle(np.transpose(reference_r[:-1], (0, 2, 1)) @ reference_r[1:])
    result["rot_jump_p99_deg"] = float(np.percentile(np.abs(step - truth)[consecutive], 99))
    result.update(ate_m=rms(np.linalg.norm(error, axis=1)), ori_deg=rms(orientation), tilt_deg=rms(tilt),
                  drift_1s_p95_m=float(np.percentile(drift, 95)), jump_p99_mm=float(np.percentile(jump, 99)),
                  jump_max_mm=float(jump.max()), worst_error_m=float(np.linalg.norm(error, axis=1).max()))
    return result


def compare(dataset, runs):
    results = {Path(r).name: evaluate(dataset, r) for r in runs}
    stamps = [r.pop("valid_stamps", np.array([], np.int64)) for r in results.values()]
    if len(runs) > 1:
        common = stamps[0]
        for other in stamps[1:]:
            common = np.intersect1d(common, other)
        for run, result in zip(runs, results.values()):
            full = evaluate(dataset, run, common)
            result["common"] = {k: full[k] for k in ("ate_m", "ori_deg", "tilt_deg", "drift_1s_p95_m") if k in full}
    return results


if __name__ == "__main__":
    print(json.dumps(compare(sys.argv[1], sys.argv[2:]), indent=1))

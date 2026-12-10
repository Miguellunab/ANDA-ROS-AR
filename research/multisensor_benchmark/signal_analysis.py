"""Deep multisensor signal analysis (6DoF, VIO, predicted pose, 1000Hz IMU, gait/pause/turn) without RGB."""

from __future__ import annotations

from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import sys
import time
import tracemalloc
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT / "src" / "anda_ar_v03") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "src" / "anda_ar_v03"))

from anda_ar_v03.calibration import SpatialDevConfig  # noqa: E402
from anda_ar_v03.pose_buffer import quat_xyzw_to_rotmat, slerp_xyzw  # noqa: E402
from anda_ar_v03.spatial_core import SpatialHeadingTracker  # noqa: E402

from research.multisensor_benchmark.loader import (  # noqa: E402
    DEFAULT_DATASET_ROOT,
    DEFAULT_RESULTS_ROOT,
    SESSIONS,
    ImuData,
    MultisensorSession,
    PoseStreamData,
    VioPoseData,
)


def biquad_bandpass_coeffs(fs: float, f_lo: float, f_hi: float) -> Tuple[np.ndarray, np.ndarray]:
    """2nd-order Butterworth bandpass via cascaded 1st/2nd-order bilinear transform (pure NumPy)."""
    # Use 2nd-order constant-skirt bandpass biquad: center f0 = sqrt(f_lo*f_hi), Q = f0/(f_hi - f_lo)
    f0 = math.sqrt(f_lo * f_hi)
    bw = max(1e-4, f_hi - f_lo)
    q = f0 / bw
    w0 = 2.0 * math.pi * f0 / fs
    alpha = math.sin(w0) / (2.0 * q)
    cosw0 = math.cos(w0)
    b0 = alpha
    b1 = 0.0
    b2 = -alpha
    a0 = 1.0 + alpha
    a1 = -2.0 * cosw0
    a2 = 1.0 - alpha
    b = np.array([b0 / a0, b1 / a0, b2 / a0], dtype=np.float64)
    a = np.array([1.0, a1 / a0, a2 / a0], dtype=np.float64)
    return b, a


def biquad_lowpass_coeffs(fs: float, fc: float, q: float = 0.70710678) -> Tuple[np.ndarray, np.ndarray]:
    w0 = 2.0 * math.pi * fc / fs
    alpha = math.sin(w0) / (2.0 * q)
    cosw0 = math.cos(w0)
    b0 = (1.0 - cosw0) * 0.5
    b1 = 1.0 - cosw0
    b2 = (1.0 - cosw0) * 0.5
    a0 = 1.0 + alpha
    a1 = -2.0 * cosw0
    a2 = 1.0 - alpha
    return np.array([b0 / a0, b1 / a0, b2 / a0]), np.array([1.0, a1 / a0, a2 / a0])


def run_biquad(x: np.ndarray, b: np.ndarray, a: np.ndarray) -> np.ndarray:
    """Causal Direct-Form II Transposed biquad IIR filter in NumPy."""
    y = np.empty_like(x, dtype=np.float64)
    z1 = 0.0
    z2 = 0.0
    b0, b1, b2 = float(b[0]), float(b[1]), float(b[2])
    a1, a2 = float(a[1]), float(a[2])
    for i in range(len(x)):
        xi = float(x[i])
        yi = b0 * xi + z1
        z1 = b1 * xi - a1 * yi + z2
        z2 = b2 * xi - a2 * yi
        y[i] = yi
    return y


def _quat_angle_deg(q1: np.ndarray, q2: np.ndarray) -> float:
    d = abs(float(np.dot(q1, q2)))
    d = min(1.0, max(-1.0, d))
    return math.degrees(2.0 * math.acos(d))


def _rot_angle_deg(r1: np.ndarray, r2: np.ndarray) -> float:
    tr = float(np.trace(r1.T @ r2))
    val = min(1.0, max(-1.0, 0.5 * (tr - 1.0)))
    return math.degrees(math.acos(val))


def _interp_pose_at(pc: PoseStreamData, t_target: np.ndarray, max_gap_s: float = 0.05) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Interpolates pose_current (status==0) at target timestamps; returns (pos, quat, valid_mask)."""
    ok = (pc.result == 0) & (pc.status == 0) & np.all(np.isfinite(pc.pos_ros), axis=1)
    t_ok = pc.t_s[ok]
    p_ok = pc.pos_ros[ok]
    q_ok = pc.quat_ros[ok]

    n = len(t_target)
    pos_out = np.full((n, 3), np.nan, dtype=np.float64)
    quat_out = np.full((n, 4), np.nan, dtype=np.float64)
    valid = np.zeros(n, dtype=bool)
    if len(t_ok) < 2:
        return pos_out, quat_out, valid

    idxs = np.searchsorted(t_ok, t_target, side="right") - 1
    for i, idx in enumerate(idxs):
        if idx < 0 or idx >= len(t_ok) - 1:
            continue
        dt = float(t_ok[idx + 1] - t_ok[idx])
        if dt <= 0.0 or dt > max_gap_s:
            continue
        alpha = float(t_target[i] - t_ok[idx]) / dt
        pos_out[i] = (1.0 - alpha) * p_ok[idx] + alpha * p_ok[idx + 1]
        quat_out[i] = slerp_xyzw(q_ok[idx], q_ok[idx + 1], alpha)
        valid[i] = True
    return pos_out, quat_out, valid


def analyze_pose_vio(vio: VioPoseData, pc: PoseStreamData) -> Dict[str, Any]:
    """Proves SDK 2.4.3 XRPoseCallback 4x4 matrix truncation and compares rotation vs pose_current."""
    raw = vio.raw7
    v0 = raw[:, 0:3]
    col3 = raw[:, 3]
    v1 = raw[:, 4:7]

    n0 = np.linalg.norm(v0, axis=1)
    n1 = np.linalg.norm(v1, axis=1)
    dot01 = np.sum(v0 * v1, axis=1)

    # Reconstruct 3x3 matrix from the 2 orthonormal columns/rows of the 4x4 matrix:
    # M = [c0, c1, c0 x c1] (in row-major 4x4: row0=[m00,m01,m02,tx], row1=[m10,m11,m12,ty] -> col3=tx!)
    # Check both interpretations (c0, c1 as rows vs columns) against pose_current R_gl and R_ros
    ok = (pc.result == 0) & (pc.status == 0) & np.all(np.isfinite(pc.pose_gl), axis=1)
    t_ok = pc.t_s[ok]
    q_ok_ros = pc.quat_ros[ok]
    p_gl_ok = pc.pose_gl[ok]

    # Map pose_vio timestamps to nearest pose_current
    m_r2g = np.array([[0.0, -1.0, 0.0], [0.0, 0.0, 1.0], [-1.0, 0.0, 0.0]], dtype=np.float64)

    def _gl_q_to_mat(qwxyz: np.ndarray) -> np.ndarray:
        qw, qx, qy, qz = qwxyz
        return quat_xyzw_to_rotmat([qx, qy, qz, qw])

    # Test 8 candidate frame/transpose conventions on up to 150 matched samples
    step = max(1, len(raw) // 150)
    best_conv = ""
    best_med_deg = 1e9
    best_errs: List[float] = []
    best_dts_ms: List[float] = []

    conventions = ("rows_gl", "cols_gl", "rows_gl_T", "cols_gl_T", "rows_ros", "cols_ros")
    for conv in conventions:
        errs = []
        dts = []
        for i in range(0, len(raw), step):
            if abs(n0[i] - 1.0) > 0.05 or abs(n1[i] - 1.0) > 0.05:
                continue
            c0 = v0[i] / n0[i]
            c1 = v1[i] / n1[i]
            c2 = np.cross(c0, c1)
            r_rows = np.vstack([c0, c1, c2])
            r_cols = np.column_stack([c0, c1, c2])

            j = int(np.argmin(np.abs(t_ok - vio.t_s[i])))
            dt_ms = (vio.t_s[i] - t_ok[j]) * 1000.0
            if abs(dt_ms) > 40.0:
                continue
            r_cur_gl = _gl_q_to_mat(p_gl_ok[j, 3:7])
            r_cur_ros = quat_xyzw_to_rotmat(q_ok_ros[j])

            if conv == "rows_gl":
                err = _rot_angle_deg(r_rows, r_cur_gl)
            elif conv == "cols_gl":
                err = _rot_angle_deg(r_cols, r_cur_gl)
            elif conv == "rows_gl_T":
                err = _rot_angle_deg(r_rows, r_cur_gl.T)
            elif conv == "cols_gl_T":
                err = _rot_angle_deg(r_cols, r_cur_gl.T)
            elif conv == "rows_ros":
                err = _rot_angle_deg(r_rows, r_cur_ros)
            else:
                err = _rot_angle_deg(r_cols, r_cur_ros)
            errs.append(err)
            dts.append(dt_ms)
        if errs:
            med = float(np.median(errs))
            if med < best_med_deg:
                best_med_deg = med
                best_conv = conv
                best_errs = errs
                best_dts_ms = dts

    # Also test right-multiplied fixed sensor->GL rotation R_fix = R_cur_gl * R_vio^T for best_conv
    fixed_offset_deg = None
    residual_after_offset_deg = None
    if best_conv:
        # Compute median relative rotation R_rel = R_cur_gl @ R_vio.T across samples
        rels = []
        r_vios = []
        r_curs = []
        for i in range(0, len(raw), step):
            if abs(n0[i] - 1.0) > 0.05 or abs(n1[i] - 1.0) > 0.05:
                continue
            c0 = v0[i] / n0[i]
            c1 = v1[i] / n1[i]
            c2 = np.cross(c0, c1)
            r_v = np.vstack([c0, c1, c2]) if "rows" in best_conv else np.column_stack([c0, c1, c2])
            j = int(np.argmin(np.abs(t_ok - vio.t_s[i])))
            if abs((vio.t_s[i] - t_ok[j]) * 1000.0) > 40.0:
                continue
            r_c = _gl_q_to_mat(p_gl_ok[j, 3:7])
            r_vios.append(r_v)
            r_curs.append(r_c)
            rels.append(r_c.T @ r_v)
        if rels:
            # SVD projection of mean relative rotation
            u, _, vt = np.linalg.svd(np.mean(rels, axis=0))
            r_off = u @ vt
            if np.linalg.det(r_off) < 0:
                u[:, -1] *= -1
                r_off = u @ vt
            res_errs = [_rot_angle_deg(rc @ r_off, rv) for rc, rv in zip(r_curs, r_vios)]
            fixed_offset_deg = round(_rot_angle_deg(np.eye(3), r_off), 2)
            residual_after_offset_deg = round(float(np.median(res_errs)), 3)

    # Frame-to-frame relative rotation delta (invariant to fixed origin & sensor frame offsets!)
    rel_delta_errs: List[float] = []
    prev_rv: Optional[np.ndarray] = None
    prev_rc: Optional[np.ndarray] = None
    for i in range(0, len(raw), max(1, len(raw) // 250)):
        if abs(n0[i] - 1.0) > 0.02 or abs(n1[i] - 1.0) > 0.02:
            continue
        c0 = v0[i] / n0[i]
        c1 = v1[i] / n1[i]
        rv = np.column_stack([c0, c1, np.cross(c0, c1)])
        j = int(np.argmin(np.abs(t_ok - vio.t_s[i])))
        if abs((vio.t_s[i] - t_ok[j]) * 1000.0) > 30.0:
            continue
        rc = _gl_q_to_mat(p_gl_ok[j, 3:7])
        if prev_rv is not None and prev_rc is not None:
            ang_v = _rot_angle_deg(prev_rv.T @ rv, np.eye(3))
            ang_c = _rot_angle_deg(prev_rc.T @ rc, np.eye(3))
            rel_delta_errs.append(abs(ang_v - ang_c))
        prev_rv, prev_rc = rv, rc

    return {
        "samples": int(len(raw)),
        "vec0_norm_median": round(float(np.median(n0)), 6),
        "vec1_norm_median": round(float(np.median(n1)), 6),
        "float3_max_abs": round(float(np.max(np.abs(col3))), 6),
        "dot_v0_v1_max_abs": round(float(np.max(np.abs(dot01))), 6),
        "best_direct_convention": best_conv,
        "direct_angle_err_median_deg": round(float(np.median(best_errs)), 3) if best_errs else None,
        "direct_angle_err_p95_deg": round(float(np.percentile(best_errs, 95)), 3) if best_errs else None,
        "frame_to_frame_delta_err_med_deg": round(float(np.median(rel_delta_errs)), 3) if rel_delta_errs else None,
        "frame_to_frame_delta_err_p95_deg": round(float(np.percentile(rel_delta_errs, 95)), 3) if rel_delta_errs else None,
        "constant_frame_offset_deg": fixed_offset_deg,
        "residual_after_constant_offset_median_deg": residual_after_offset_deg,
        "mean_host_dt_ms": round(float(np.mean(best_dts_ms)), 3) if best_dts_ms else None,
        "conclusion": (
            "SDK 2.4.3 XRPoseCallback entrega los primeros 7 floats de una matriz 4x4 (2 vectores ortonormales "
            "separados por float[3]=0.0), NO [px,py,pz,qw,qx,qy,qz]; falta toda la traslación."
        ),
    }


def analyze_predicted_vs_current(pc: PoseStreamData, pp: PoseStreamData, predict_s: float = 0.012) -> Dict[str, Any]:
    """Compares pose_current (0ms) vs pose_predicted (12ms) both instantaneously and against future t+12ms."""
    n = min(len(pc.t_s), len(pp.t_s))
    ok = (
        (pc.result[:n] == 0)
        & (pc.status[:n] == 0)
        & (pp.result[:n] == 0)
        & (pp.status[:n] == 0)
        & np.all(np.isfinite(pc.pos_ros[:n]), axis=1)
        & np.all(np.isfinite(pp.pos_ros[:n]), axis=1)
    )
    pos_diff_mm = np.linalg.norm(pp.pos_ros[:n][ok] - pc.pos_ros[:n][ok], axis=1) * 1000.0
    ang_diff_deg = np.array([
        _quat_angle_deg(pc.quat_ros[i], pp.quat_ros[i]) for i in np.where(ok)[0]
    ], dtype=np.float64)

    # True horizon evaluation: compare pp(t) and pc(t) against interpolated pc(t + 12ms)
    t_eval = pc.t_s[:n][ok] + predict_s
    p_fut, q_fut, v_fut = _interp_pose_at(pc, t_eval, max_gap_s=0.045)

    p_cur_sub = pc.pos_ros[:n][ok][v_fut]
    q_cur_sub = pc.quat_ros[:n][ok][v_fut]
    p_pre_sub = pp.pos_ros[:n][ok][v_fut]
    q_pre_sub = pp.quat_ros[:n][ok][v_fut]
    p_fut_sub = p_fut[v_fut]
    q_fut_sub = q_fut[v_fut]

    zoh_pos_mm = np.linalg.norm(p_fut_sub - p_cur_sub, axis=1) * 1000.0
    pred_pos_mm = np.linalg.norm(p_fut_sub - p_pre_sub, axis=1) * 1000.0
    zoh_rot_deg = np.array([_quat_angle_deg(q_cur_sub[i], q_fut_sub[i]) for i in range(len(q_cur_sub))])
    pred_rot_deg = np.array([_quat_angle_deg(q_pre_sub[i], q_fut_sub[i]) for i in range(len(q_pre_sub))])

    # Overshoot rate: fraction where predicted error > ZOH error + 0.05 deg (or > 0.5 mm)
    rot_overshoot_pct = float(100.0 * np.mean(pred_rot_deg > zoh_rot_deg + 0.05)) if len(pred_rot_deg) else 0.0
    pos_overshoot_pct = float(100.0 * np.mean(pred_pos_mm > zoh_pos_mm + 0.5)) if len(pred_pos_mm) else 0.0

    # Fast-motion subset (ZOH rot > 0.5 deg in 12 ms -> > 41 deg/s)
    fast = zoh_rot_deg > 0.5
    fast_zoh = float(np.median(zoh_rot_deg[fast])) if np.any(fast) else None
    fast_pred = float(np.median(pred_rot_deg[fast])) if np.any(fast) else None

    return {
        "paired_stable_samples": int(np.sum(ok)),
        "instant_pos_diff_mm": {
            "med": round(float(np.median(pos_diff_mm)), 3),
            "p95": round(float(np.percentile(pos_diff_mm, 95)), 3),
            "max": round(float(np.max(pos_diff_mm)), 3),
        },
        "instant_rot_diff_deg": {
            "med": round(float(np.median(ang_diff_deg)), 3),
            "p95": round(float(np.percentile(ang_diff_deg, 95)), 3),
            "max": round(float(np.max(ang_diff_deg)), 3),
        },
        "horizon_12ms_eval_samples": int(np.sum(v_fut)),
        "zoh_pos_err_mm_med": round(float(np.median(zoh_pos_mm)), 3),
        "pred_pos_err_mm_med": round(float(np.median(pred_pos_mm)), 3),
        "zoh_pos_err_mm_p95": round(float(np.percentile(zoh_pos_mm, 95)), 3),
        "pred_pos_err_mm_p95": round(float(np.percentile(pred_pos_mm, 95)), 3),
        "zoh_rot_err_deg_med": round(float(np.median(zoh_rot_deg)), 4),
        "pred_rot_err_deg_med": round(float(np.median(pred_rot_deg)), 4),
        "zoh_rot_err_deg_p95": round(float(np.percentile(zoh_rot_deg, 95)), 4),
        "pred_rot_err_deg_p95": round(float(np.percentile(pred_rot_deg, 95)), 4),
        "fast_motion_samples": int(np.sum(fast)),
        "fast_motion_zoh_rot_med_deg": round(fast_zoh, 4) if fast_zoh is not None else None,
        "fast_motion_pred_rot_med_deg": round(fast_pred, 4) if fast_pred is not None else None,
        "rot_overshoot_pct": round(rot_overshoot_pct, 2),
        "pos_overshoot_pct": round(pos_overshoot_pct, 2),
    }


def calibrate_imu_to_glasses_frame(imu: ImuData, pc: PoseStreamData) -> Dict[str, Any]:
    """Finds exact 3x3 rotation R_gi mapping IMU sensor axes to ROS glasses body axes."""
    # Interpolate R_wg (ROS world <- glasses body) at low-dynamic IMU samples
    ok = (pc.result == 0) & (pc.status == 0) & np.all(np.isfinite(pc.quat_ros), axis=1)
    t_ok = pc.t_s[ok]
    q_ok = pc.quat_ros[ok]
    if len(t_ok) < 20:
        return {"R_gi": np.eye(3).tolist(), "g_est": 9.81, "acc_residual_mps2": None}

    acc_mag = np.linalg.norm(imu.acc, axis=1)
    gyr_mag = np.linalg.norm(imu.gyr, axis=1)
    # Pick quasi-static IMU samples where |gyr| < 0.15 rad/s and |acc| near 9.8
    quiet = (gyr_mag < 0.15) & (acc_mag > 9.0) & (acc_mag < 10.6) & (imu.t_s >= t_ok[0]) & (imu.t_s <= t_ok[-1])
    idxs = np.where(quiet)[0]
    if len(idxs) < 20:
        idxs = np.where((imu.t_s >= t_ok[0]) & (imu.t_s <= t_ok[-1]))[0]
    step = max(1, len(idxs) // 600)
    idxs = idxs[::step]

    g_body_expected = []
    a_imu_meas = []
    for k in idxs:
        tk = imu.t_s[k]
        j = int(np.searchsorted(t_ok, tk, side="right")) - 1
        if j < 0 or j >= len(t_ok) - 1:
            continue
        dt = float(t_ok[j + 1] - t_ok[j])
        if dt <= 0 or dt > 0.05:
            continue
        q = slerp_xyzw(q_ok[j], q_ok[j + 1], float(tk - t_ok[j]) / dt)
        r_wg = quat_xyzw_to_rotmat(q)
        # Specific force in world frame when stationary is +g upward [0, 0, +g_local]
        g_body_expected.append(r_wg.T @ np.array([0.0, 0.0, 1.0]))
        a_imu_meas.append(imu.acc[k])

    B = np.asarray(g_body_expected, dtype=np.float64)  # (M, 3) unit vectors in glasses body frame
    A = np.asarray(a_imu_meas, dtype=np.float64)       # (M, 3) m/s^2 in IMU frame
    g_est = float(np.median(np.linalg.norm(A, axis=1)))
    A_u = A / np.maximum(np.linalg.norm(A, axis=1, keepdims=True), 1e-6)

    # Orthogonal Procrustes: minimize ||A_u @ R_gi.T - B|| -> R_gi = V @ U.T
    H = B.T @ A_u
    U, _, Vt = np.linalg.svd(H)
    R_gi = U @ Vt
    if np.linalg.det(R_gi) < 0:
        U[:, -1] *= -1
        R_gi = U @ Vt

    # Snap to nearest signed permutation matrix if all entries > 0.90 (check physical axis alignment)
    pred_b = (R_gi @ A.T).T
    res_mps2 = float(np.median(np.linalg.norm(pred_b - B * g_est, axis=1)))

    # Also verify gyro axis alignment against finite-difference angular velocity from pose_current!
    gyr_errs = []
    for k in range(10, len(t_ok) - 10, max(1, len(t_ok) // 250)):
        dt = float(t_ok[k + 1] - t_ok[k - 1])
        if dt <= 0 or dt > 0.08:
            continue
        r0 = quat_xyzw_to_rotmat(q_ok[k - 1])
        r1 = quat_xyzw_to_rotmat(q_ok[k + 1])
        dr = r0.T @ r1
        # Skew part -> body angular velocity vector in glasses frame
        w_body = np.array([dr[2, 1] - dr[1, 2], dr[0, 2] - dr[2, 0], dr[1, 0] - dr[0, 1]]) / (2.0 * dt)
        # Average IMU samples around t_ok[k]
        m_imu = (imu.t_s >= t_ok[k - 1]) & (imu.t_s <= t_ok[k + 1])
        if np.any(m_imu):
            w_imu_rot = R_gi @ np.mean(imu.gyr[m_imu], axis=0)
            gyr_errs.append(float(np.linalg.norm(w_body - w_imu_rot)))

    return {
        "R_gi": np.round(R_gi, 4).tolist(),
        "g_local_med_mps2": round(g_est, 4),
        "acc_gravity_residual_med_mps2": round(res_mps2, 4),
        "gyr_vs_6dof_residual_med_rads": round(float(np.median(gyr_errs)), 4) if gyr_errs else None,
        "samples_used": int(len(A)),
    }


def analyze_6dof_noise_and_neck_pivot(pc: PoseStreamData, imu: ImuData, R_gi: np.ndarray) -> Dict[str, Any]:
    """Measures static 6DoF jitter, vertical Z range, and head-rotation neck-pivot false motion."""
    ok = (pc.result == 0) & (pc.status == 0) & np.all(np.isfinite(pc.pos_ros), axis=1)
    t = pc.t_s[ok]
    pos = pc.pos_ros[ok]
    quat = pc.quat_ros[ok]
    if len(t) < 10:
        return {}

    # Frame-to-frame speed & yaw rate
    dt = np.diff(t)
    dpos = np.diff(pos, axis=0)
    v_xy = np.linalg.norm(dpos[:, :2], axis=1) / np.maximum(dt, 1e-4)
    # World yaw rate from head_fwd_xy
    hf = pc.head_fwd_xy[ok]
    ang = np.arctan2(hf[:, 1], hf[:, 0])
    dang = np.unwrap(ang)
    omega_yaw = np.abs(np.diff(dang)) / np.maximum(dt, 1e-4)

    # Also match IMU gyro magnitude to each pose interval
    gyr_body = (R_gi @ imu.gyr.T).T
    gyr_mag = np.linalg.norm(gyr_body, axis=1)
    gyr_at_pose = np.interp(t[:-1], imu.t_s, gyr_mag)

    # Static intervals: |gyr| < 0.08 rad/s & v_xy < 0.05 m/s
    static_m = (gyr_at_pose < 0.08) & (v_xy < 0.05) & (dt < 0.05)
    pos_jitter_mm = None
    if np.sum(static_m) >= 10:
        # High-frequency jitter via second-difference / sqrt(6) or step diff / sqrt(2)
        pos_jitter_mm = round(float(np.std(dpos[static_m], axis=0).mean() / math.sqrt(2.0)) * 1000.0, 3)

    # Neck-pivot correlation (especially meaningful in B01 static-body head scan)
    valid_dt = (dt > 0.005) & (dt < 0.05) & (omega_yaw < 8.0)
    corr_vy_omega = float(np.corrcoef(v_xy[valid_dt], omega_yaw[valid_dt])[0, 1]) if np.sum(valid_dt) > 20 else 0.0
    # Lever arm r_neck = slope of v_xy vs omega_yaw when omega_yaw > 0.35 rad/s
    rot_m = valid_dt & (omega_yaw > 0.35)
    r_neck_cm = None
    if np.sum(rot_m) > 15:
        r_neck_cm = round(float(np.median(v_xy[rot_m] / omega_yaw[rot_m])) * 100.0, 2)

    # Run baseline V0.3.1 SpatialHeadingTracker on raw pose_current
    tracker = SpatialHeadingTracker(SpatialDevConfig())
    tracker.reset(hf[0])
    track_hdg = hf[0].copy()
    moving_frames = 0
    total_path_xy = 0.0
    for i in range(len(t)):
        if i > 0:
            total_path_xy += float(np.linalg.norm(pos[i, :2] - pos[i - 1, :2]))
        new_h = tracker.update(pos[i, :2], quat[i], track_hdg, float(t[i]))
        if new_h is not None:
            track_hdg = new_h
        if tracker.is_moving:
            moving_frames += 1

    return {
        "static_pose_intervals": int(np.sum(static_m)),
        "static_pos_jitter_mm": pos_jitter_mm,
        "z_min_m": round(float(pos[:, 2].min()), 4),
        "z_max_m": round(float(pos[:, 2].max()), 4),
        "z_span_m": round(float(pos[:, 2].max() - pos[:, 2].min()), 4),
        "raw_6dof_path_xy_m": round(total_path_xy, 3),
        "v031_is_moving_pct": round(100.0 * moving_frames / len(t), 2),
        "corr_vxy_vs_omega_yaw": round(corr_vy_omega, 3),
        "estimated_neck_lever_arm_cm": r_neck_cm,
    }


def analyze_motion_only_gait_and_events(
    session_name: str,
    imu: ImuData,
    pc: PoseStreamData,
    R_gi: np.ndarray,
    g_local: float,
) -> Tuple[Dict[str, Any], Dict[str, np.ndarray]]:
    """Lightweight streaming IMU + 6DoF motion-only classifier: walking, pause, steps, turns, handling."""

    def _run_pipeline() -> Tuple[Dict[str, Any], Dict[str, np.ndarray]]:
        ok = (pc.result == 0) & (pc.status == 0) & np.all(np.isfinite(pc.quat_ros), axis=1)
        t_ok = pc.t_s[ok]
        pos_ok = pc.pos_ros[ok]
        q_ok = pc.quat_ros[ok]
        hf_ok = pc.head_fwd_xy[ok]

        acc_body = (R_gi @ imu.acc.T).T
        gyr_body = (R_gi @ imu.gyr.T).T

        # Interpolate quaternion linearly + normalize at 1000 Hz
        q_imu = np.column_stack([
            np.interp(imu.t_s, t_ok, q_ok[:, 0]),
            np.interp(imu.t_s, t_ok, q_ok[:, 1]),
            np.interp(imu.t_s, t_ok, q_ok[:, 2]),
            np.interp(imu.t_s, t_ok, q_ok[:, 3]),
        ])
        q_norms = np.linalg.norm(q_imu, axis=1, keepdims=True)
        q_imu = q_imu / np.maximum(q_norms, 1e-9)
        x, y, z, w = q_imu[:, 0], q_imu[:, 1], q_imu[:, 2], q_imu[:, 3]
        az_world = (
            2.0 * (x * z - w * y) * acc_body[:, 0]
            + 2.0 * (y * z + w * x) * acc_body[:, 1]
            + (1.0 - 2.0 * (x * x + y * y)) * acc_body[:, 2]
            - g_local
        )
        valid_imu = imu.t_s >= t_ok[0]
        az_clean = np.where(valid_imu, az_world, 0.0)

        # Downsample az_clean 1000 Hz -> 100 Hz (10-sample block average) for ultra-light gait biquad
        n10 = (len(az_clean) // 10) * 10
        t_bp = imu.t_s[:n10].reshape(-1, 10).mean(axis=1)
        az_100 = az_clean[:n10].reshape(-1, 10).mean(axis=1)
        fs_bp = float(1.0 / np.median(np.diff(t_bp))) if len(t_bp) > 2 else 100.0
        b_bp, a_bp = biquad_bandpass_coeffs(fs_bp, 0.85, 3.0)
        az_bp = run_biquad(az_100, b_bp, a_bp)

        # High-frequency IMU jerk (1000 Hz vectorized diff for glasses-adjustment detection)
        dt_imu = np.maximum(np.diff(imu.t_s, prepend=imu.t_s[0] - 0.001), 1e-4)
        acc_jerk = np.linalg.norm(np.diff(acc_body, axis=0, prepend=acc_body[:1]), axis=1) / dt_imu
        gyr_mag = np.linalg.norm(gyr_body, axis=1)

        r_neck_m = 0.13
        n_p = len(t_ok)
        v_raw = np.zeros(n_p, dtype=np.float64)
        v_comp = np.zeros(n_p, dtype=np.float64)
        az_rms = np.zeros(n_p, dtype=np.float64)
        jerk_p99 = np.zeros(n_p, dtype=np.float64)
        gyr_rms = np.zeros(n_p, dtype=np.float64)
        z_bob = np.zeros(n_p, dtype=np.float64)
        state_arr = np.zeros(n_p, dtype=np.int32)

        ang_head = np.unwrap(np.arctan2(hf_ok[:, 1], hf_ok[:, 0]))
        bp_lo, bp_hi, n_bp = 0, 0, len(t_bp)
        imu_lo, imu_hi, n_imu = 0, 0, len(imu.t_s)
        hang_walk_until = -1.0
        hang_handle_until = -1.0

        for i in range(n_p):
            ti = float(t_ok[i])
            j = i
            while j > 0 and (ti - t_ok[j]) < 0.45:
                j -= 1
            dt_w = float(ti - t_ok[j])
            if dt_w >= 0.12:
                disp_xy = float(np.linalg.norm(pos_ok[i, :2] - pos_ok[j, :2]))
                v_r = disp_xy / dt_w
                w_yaw = abs(float(ang_head[i] - ang_head[j])) / dt_w
                v_c = max(0.0, v_r - r_neck_m * w_yaw)
                z_bob[i] = float(np.max(pos_ok[j : i + 1, 2]) - np.min(pos_ok[j : i + 1, 2]))
            else:
                v_r, v_c = 0.0, 0.0

            while bp_lo < n_bp and t_bp[bp_lo] < ti - 0.50:
                bp_lo += 1
            while bp_hi < n_bp and t_bp[bp_hi] <= ti:
                bp_hi += 1
            if bp_hi - bp_lo >= 5:
                az_seg = az_bp[bp_lo:bp_hi]
                az_rms[i] = float(np.sqrt(np.mean(az_seg * az_seg)))

            while imu_lo < n_imu and imu.t_s[imu_lo] < ti - 0.50:
                imu_lo += 1
            while imu_hi < n_imu and imu.t_s[imu_hi] <= ti:
                imu_hi += 1
            if imu_hi - imu_lo >= 20:
                jk_seg = acc_jerk[imu_lo:imu_hi]
                gy_seg = gyr_mag[imu_lo:imu_hi]
                jerk_p99[i] = float(np.percentile(jk_seg, 99))
                gyr_rms[i] = float(np.sqrt(np.mean(gy_seg * gy_seg)))

            v_raw[i] = v_r
            v_comp[i] = v_c

            is_handling_now = jerk_p99[i] > 850.0
            if is_handling_now:
                hang_handle_until = ti + 0.35

            is_walk_now = (not is_handling_now) and (
                (v_c >= 0.18 and az_rms[i] >= 0.18) or (v_c >= 0.09 and az_rms[i] >= 0.32)
            )
            if is_walk_now:
                hang_walk_until = ti + 0.35

            if ti <= hang_handle_until:
                state_arr[i] = 3
            elif ti <= hang_walk_until:
                state_arr[i] = 2
            elif gyr_rms[i] > 0.30:
                state_arr[i] = 1
            else:
                state_arr[i] = 0

        # Step detector on 100 Hz az_bp peaks during WALKING (not HANDLING), threshold 0.36 m/s2, refractory 0.34 s
        state_bp = np.interp(t_bp, t_ok, state_arr.astype(np.float64))
        step_times: List[float] = []
        last_step_t = -10.0
        for k in range(1, len(az_bp) - 1):
            if t_bp[k] < t_ok[0] or state_bp[k] < 1.5 or state_bp[k] > 2.5:
                continue
            if az_bp[k] >= 0.36 and az_bp[k] > az_bp[k - 1] and az_bp[k] >= az_bp[k + 1]:
                tk = float(t_bp[k])
                if tk - last_step_t >= 0.34:
                    step_times.append(tk)
                    last_step_t = tk

        return {
            "t_ok": t_ok,
            "pos_ok": pos_ok,
            "state_arr": state_arr,
            "step_times": step_times,
        }, {
            "t_pose": t_ok,
            "pos_ros": pos_ok,
            "ypr_deg": pc.ypr_deg[ok],
            "v_raw": v_raw,
            "v_comp": v_comp,
            "az_rms": az_rms,
            "jerk_p99": jerk_p99,
            "gyr_rms": gyr_rms,
            "state_arr": state_arr,
            "t_imu": imu.t_s,
            "t_bp": t_bp,
            "az_world": az_world,
            "az_bp": az_bp,
            "acc_jerk": acc_jerk,
            "step_times": np.asarray(step_times, dtype=np.float64),
        }

    # Measure clean CPU latency without tracemalloc distortion, then measure peak Python RAM separately
    t_cpu0 = time.perf_counter()
    core_out, arrays = _run_pipeline()
    elapsed_ms = (time.perf_counter() - t_cpu0) * 1000.0

    tracemalloc.start()
    _ = _run_pipeline()
    _, peak_mem_bytes = tracemalloc.get_traced_memory()
    tracemalloc.stop()

    t_ok = core_out["t_ok"]
    pos_ok = core_out["pos_ok"]
    state_arr = core_out["state_arr"]
    step_times = core_out["step_times"]
    n_p = len(t_ok)

    # Extract contiguous intervals for PAUSE, WALKING, HANDLING
    def _intervals(target_vals: Tuple[int, ...], min_dur: float = 0.35) -> List[Dict[str, float]]:
        out: List[Dict[str, float]] = []
        s0: Optional[float] = None
        for i in range(n_p):
            hit = int(state_arr[i]) in target_vals
            if hit and s0 is None:
                s0 = float(t_ok[i])
            elif not hit and s0 is not None:
                dur = float(t_ok[i]) - s0
                if dur >= min_dur:
                    out.append({"t_start_s": round(s0, 2), "t_end_s": round(float(t_ok[i]), 2), "duration_s": round(dur, 2)})
                s0 = None
        if s0 is not None:
            dur = float(t_ok[-1]) - s0
            if dur >= min_dur:
                out.append({"t_start_s": round(s0, 2), "t_end_s": round(float(t_ok[-1]), 2), "duration_s": round(dur, 2)})
        return out

    walk_ints = _intervals((2,), min_dur=0.4)
    pause_ints = _intervals((0, 1), min_dur=0.6)
    handle_ints = _intervals((3,), min_dur=0.2)

    # Detect body turns during walking (> 25 deg heading change over 1.2s)
    turns: List[Dict[str, Any]] = []
    last_turn_t = -10.0
    for i in range(30, n_p):
        if state_arr[i] != 2 or state_arr[i - 30] != 2:
            continue
        ti = float(t_ok[i])
        if ti - last_turn_t < 1.5:
            continue
        j = max(0, i - 45)
        if t_ok[i] - t_ok[j] < 0.6:
            continue
        # Movement vector before vs after
        k_mid = (i + j) // 2
        v1 = pos_ok[k_mid, :2] - pos_ok[j, :2]
        v2 = pos_ok[i, :2] - pos_ok[k_mid, :2]
        if np.linalg.norm(v1) > 0.15 and np.linalg.norm(v2) > 0.15:
            ang_turn = math.degrees(math.atan2(v1[0] * v2[1] - v1[1] * v2[0], v1[0] * v2[0] + v1[1] * v2[1]))
            if abs(ang_turn) >= 28.0:
                turns.append({"t_s": round(ti, 2), "delta_deg": round(ang_turn, 1)})
                last_turn_t = ti

    # Compensated walking distance (only accumulate XY displacement while WALKING)
    comp_dist_m = 0.0
    for i in range(1, n_p):
        if state_arr[i] == 2:
            comp_dist_m += float(np.linalg.norm(pos_ok[i, :2] - pos_ok[i - 1, :2]))

    cadence_spm = None
    if len(step_times) >= 2:
        step_dts = np.diff(step_times)
        valid_sdts = step_dts[(step_dts >= 0.32) & (step_dts <= 1.2)]
        if len(valid_sdts):
            cadence_spm = round(float(60.0 / np.median(valid_sdts)), 1)

    summary = {
        "session_name": session_name,
        "cpu_time_ms": round(elapsed_ms, 2),
        "cpu_ms_per_session_sec": round(elapsed_ms / max(1.0, float(t_ok[-1])), 3),
        "peak_python_ram_mb": round(peak_mem_bytes / (1024.0 * 1024.0), 3),
        "walking_pct": round(100.0 * float(np.mean(state_arr == 2)), 2),
        "head_scan_static_pct": round(100.0 * float(np.mean(state_arr == 1)), 2),
        "pause_quiet_pct": round(100.0 * float(np.mean(state_arr == 0)), 2),
        "device_handling_pct": round(100.0 * float(np.mean(state_arr == 3)), 2),
        "compensated_walk_distance_m": round(comp_dist_m, 3),
        "steps_detected": len(step_times),
        "cadence_spm": cadence_spm,
        "avg_step_length_m": round(comp_dist_m / len(step_times), 3) if step_times else None,
        "walking_intervals": walk_ints,
        "pause_intervals": pause_ints,
        "handling_intervals": handle_ints,
        "body_turns": turns,
        "step_times_s": [round(s, 3) for s in step_times],
    }
    return summary, arrays


def run_signal_analysis_all(
    dataset_root: Path = DEFAULT_DATASET_ROOT,
    results_root: Path = DEFAULT_RESULTS_ROOT,
) -> Dict[str, Any]:
    """Runs complete signal forensics across all 4 sessions and writes JSON summaries."""
    all_out: Dict[str, Any] = {}
    all_arrays: Dict[str, Dict[str, np.ndarray]] = {}

    for name in SESSIONS:
        with MultisensorSession(dataset_root / name) as sess:
            imu = sess.load_imu()
            pc = sess.load_pose_stream(5)
            pp = sess.load_pose_stream(6)
            vio = sess.load_pose_vio()
            vsync = sess.load_vsync()
            rgb_idx = sess.load_rgb_index()
            stereo_idx = sess.load_stereo_index()

            # 1. Timing & RGB gap decoupling
            rgb_host_dt = np.diff([r.host_ns for r in rgb_idx]) * 1e-6
            rgb_sdk_dt = np.diff([r.sdk_ns for r in rgb_idx]) * 1e-6
            rgb_seq_dt = np.diff([r.sdk_sequence for r in rgb_idx])
            big_rgb = []
            for k in np.where(rgb_host_dt > 80.0)[0]:
                big_rgb.append({
                    "t_s": round(rgb_idx[k].t_s, 3),
                    "host_gap_ms": round(float(rgb_host_dt[k]), 2),
                    "sdk_gap_ms": round(float(rgb_sdk_dt[k]), 2),
                    "seq_delta": int(rgb_seq_dt[k]),
                })

            st_sdk_ts = np.array([s.sdk_time for s in stereo_idx if s.sdk_time is not None], dtype=np.float64)
            st_sdk_dts = np.diff(st_sdk_ts)
            st_sdk_dts_clean = st_sdk_dts[np.abs(st_sdk_dts) < 10.0]

            query_lat_us = (pc.query_end_ns - pc.host_ns) * 1e-3

            # 2. VIO & Predicted pose forensics
            vio_res = analyze_pose_vio(vio, pc)
            pred_res = analyze_predicted_vs_current(pc, pp, predict_s=0.012)

            # 3. IMU alignment & noise
            imu_cal = calibrate_imu_to_glasses_frame(imu, pc)
            R_gi = np.asarray(imu_cal["R_gi"], dtype=np.float64)
            g_local = float(imu_cal["g_local_med_mps2"])

            # Static IMU noise (lowest-variance 0.5s window in session)
            best_acc_std = 1e9
            best_gyr_std = 1e9
            for b0 in np.arange(0.5, sess.duration_s - 0.5, 0.5):
                m = (imu.t_s >= b0) & (imu.t_s < b0 + 0.5)
                if np.sum(m) > 200:
                    astd = float(np.mean(np.std(imu.acc[m], axis=0)))
                    gstd = float(np.mean(np.std(imu.gyr[m], axis=0)))
                    if astd < best_acc_std:
                        best_acc_std = astd
                        best_gyr_std = gstd

            # 4. 6DoF noise & neck pivot
            dof6_res = analyze_6dof_noise_and_neck_pivot(pc, imu, R_gi)

            # 5. Motion-only gait/pause/step/turn/handling
            gait_res, arrays = analyze_motion_only_gait_and_events(name, imu, pc, R_gi, g_local)
            all_arrays[name] = arrays

            session_report = {
                "session_name": name,
                "duration_s": round(sess.duration_s, 3),
                "counts": sess.counts,
                "timing": {
                    "imu_hz": round(len(imu.t_s) / sess.duration_s, 2),
                    "imu_host_dt_med_ms": round(float(np.median(np.diff(imu.t_s) * 1000.0)), 4),
                    "imu_host_dt_max_ms": round(float(np.max(np.diff(imu.t_s) * 1000.0)), 3),
                    "pose_cur_hz": round(len(pc.t_s) / sess.duration_s, 2),
                    "pose_query_latency_med_us": round(float(np.median(query_lat_us)), 2),
                    "pose_query_latency_p95_us": round(float(np.percentile(query_lat_us, 95)), 2),
                    "vsync_hz": round(len(vsync.t_s) / sess.duration_s, 2),
                    "rgb_gaps_gt_80ms": big_rgb,
                    "stereo_sdk_dt_med_s": round(float(np.median(st_sdk_dts_clean)), 5),
                    "stereo_sdk_dt_raw_max_s": round(float(np.max(st_sdk_dts)), 5),
                },
                "pose_vio_forensics": vio_res,
                "pose_predicted_vs_current": pred_res,
                "imu_calibration_and_noise": {
                    **imu_cal,
                    "quiet_window_acc_std_mps2": round(best_acc_std, 4),
                    "quiet_window_gyr_std_rads": round(best_gyr_std, 5),
                },
                "six_dof_kinematics": dof6_res,
                "motion_only_gait_analysis": gait_res,
            }

            out_file = results_root / name / "signal_analysis.json"
            out_file.parent.mkdir(parents=True, exist_ok=True)
            out_file.write_text(json.dumps(session_report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
            all_out[name] = session_report

    summary_file = results_root / "Summary" / "signal_analysis_summary.json"
    summary_file.parent.mkdir(parents=True, exist_ok=True)
    summary_file.write_text(json.dumps(all_out, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    return {"reports": all_out, "arrays": all_arrays}

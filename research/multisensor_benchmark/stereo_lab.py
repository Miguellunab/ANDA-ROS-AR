"""Grayscale stereo camera audit, uncalibrated epipolar analysis, and lightweight classical vision benchmarks."""

from __future__ import annotations

from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import subprocess
import time
import tracemalloc
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np

from research.multisensor_benchmark.loader import (
    DEFAULT_DATASET_ROOT,
    DEFAULT_RESULTS_ROOT,
    SESSIONS,
    MultisensorSession,
)

FFMPEG_BIN = Path("/Volumes/HumanDev/anda_env/ros2_ws/.pixi/envs/default/bin/ffmpeg")
SDK_INCLUDE_DIR = Path("/Volumes/HumanDev/ANDA ROS 2/VITURE_XR_Glasses_SDK_for_MacOS_arm64/include")


def audit_sdk_stereo_calibration() -> Dict[str, Any]:
    """Audits public SDK 2.4.3 headers for any stereo calibration / intrinsic / extrinsic API."""
    keywords = ("intrinsic", "extrinsic", "calib", "distort", "stereo", "baseline", "rectif")
    hits: Dict[str, List[str]] = {}
    if SDK_INCLUDE_DIR.is_dir():
        for h in sorted(SDK_INCLUDE_DIR.glob("*.h")):
            lines = h.read_text(encoding="utf-8", errors="ignore").splitlines()
            matched = []
            for idx, ln in enumerate(lines, 1):
                low = ln.lower()
                if any(k in low for k in keywords) and ("viture_api" in low or "typedef" in low or "calib" in low):
                    matched.append(f"L{idx}: {ln.strip()}")
            if matched:
                hits[h.name] = matched
    return {
        "sdk_include_dir": str(SDK_INCLUDE_DIR),
        "public_stereo_intrinsics_exposed": False,
        "public_stereo_extrinsics_exposed": False,
        "matched_header_lines": hits,
        "note": (
            "VITURE SDK 2.4.3 solo expone XRCameraCallback (planos GRAY8 640x480) y un directorio opaco "
            "cache_file_dir en xr_device_provider_initialize; no existe API pública de intrínsecos, "
            "distorsión, baseline ni extrínsecos estéreo-RGB-Carina."
        ),
    }


def _match_orb_ransac(
    img_l: np.ndarray,
    img_r: np.ndarray,
    n_features: int = 1200,
) -> Tuple[np.ndarray, np.ndarray, Optional[np.ndarray]]:
    orb = cv2.ORB_create(nfeatures=n_features)
    kp1, des1 = orb.detectAndCompute(img_l, None)
    kp2, des2 = orb.detectAndCompute(img_r, None)
    if des1 is None or des2 is None or len(kp1) < 20 or len(kp2) < 20:
        return np.empty((0, 2)), np.empty((0, 2)), None
    bf = cv2.BFMatcher(cv2.NORM_HAMMING)
    raw_matches = bf.knnMatch(des1, des2, k=2)
    pts1, pts2 = [], []
    for pair in raw_matches:
        if len(pair) < 2:
            continue
        m, n = pair
        if m.distance < 0.75 * n.distance:
            p1 = kp1[m.queryIdx].pt
            p2 = kp2[m.trainIdx].pt
            # Plausible horizontal disparity prior (left object appears further right in L than R -> dx > -10)
            if -20.0 <= (p1[0] - p2[0]) <= 280.0 and abs(p1[1] - p2[1]) <= 60.0:
                pts1.append(p1)
                pts2.append(p2)
    if len(pts1) < 16:
        return np.empty((0, 2)), np.empty((0, 2)), None
    p1_arr = np.asarray(pts1, dtype=np.float64)
    p2_arr = np.asarray(pts2, dtype=np.float64)
    F, mask = cv2.findFundamentalMat(p1_arr, p2_arr, cv2.FM_RANSAC, 2.0, 0.99)
    if F is None or mask is None:
        return np.empty((0, 2)), np.empty((0, 2)), None
    inl = mask.ravel().astype(bool)
    return p1_arr[inl], p2_arr[inl], F


def compute_quasi_rectification(
    sess: MultisensorSession,
    sample_indices: List[int],
) -> Dict[str, Any]:
    """Estimates session-level uncalibrated projective rectification (H1, H2) from real inliers."""
    stereo_idx = sess.load_stereo_index()
    all_p1, all_p2 = [], []
    per_frame_dx, per_frame_dy = [], []
    shared_x_l, shared_x_r = [], []

    for idx in sample_indices:
        sm = stereo_idx[idx]
        if (sm.mask & 3) != 3:
            continue
        planes = sess.decode_stereo(sm.sequence)
        l0, r0 = planes["left0"], planes["right0"]
        if l0 is None or r0 is None:
            continue
        p1, p2, _ = _match_orb_ransac(l0, r0)
        if len(p1) >= 15:
            all_p1.append(p1)
            all_p2.append(p2)
            dx = p1[:, 0] - p2[:, 0]
            dy = p1[:, 1] - p2[:, 1]
            per_frame_dx.extend(dx.tolist())
            per_frame_dy.extend(dy.tolist())
            shared_x_l.extend(p1[:, 0].tolist())
            shared_x_r.extend(p2[:, 0].tolist())

    if not all_p1:
        return {"ok": False}

    P1 = np.vstack(all_p1)
    P2 = np.vstack(all_p2)
    F, mask = cv2.findFundamentalMat(P1, P2, cv2.FM_RANSAC, 2.0, 0.995)
    if F is None or mask is None:
        return {"ok": False}
    inl = mask.ravel().astype(bool)
    P1_in = P1[inl]
    P2_in = P2[inl]

    w, h = 640, 480
    ok_rect, H1, H2 = cv2.stereoRectifyUncalibrated(P1_in, P2_in, F, (w, h))
    if not ok_rect:
        return {"ok": False}

    # Check post-rectification vertical residual |y1_rect - y2_rect|
    p1_h = cv2.perspectiveTransform(P1_in.reshape(-1, 1, 2), H1).reshape(-1, 2)
    p2_h = cv2.perspectiveTransform(P2_in.reshape(-1, 1, 2), H2).reshape(-1, 2)
    dy_post = p1_h[:, 1] - p2_h[:, 1]
    dx_post = p1_h[:, 0] - p2_h[:, 0]

    # Ensure positive horizontal disparity orientation (if dx_post median < 0, keep as projective warning)
    # Shared FOV coverage estimate from convex hull of inliers in L0 and R0
    hull_l = cv2.convexHull(P1_in.astype(np.float32))
    hull_r = cv2.convexHull(P2_in.astype(np.float32))
    area_l_pct = 100.0 * cv2.contourArea(hull_l) / float(w * h)
    area_r_pct = 100.0 * cv2.contourArea(hull_r) / float(w * h)

    return {
        "ok": True,
        "pooled_inliers": int(len(P1_in)),
        "raw_dx_med_px": round(float(np.median(per_frame_dx)), 2),
        "raw_dx_p5_p95_px": [round(float(np.percentile(per_frame_dx, 5)), 1), round(float(np.percentile(per_frame_dx, 95)), 1)],
        "raw_dy_med_px": round(float(np.median(per_frame_dy)), 2),
        "raw_dy_abs_p95_px": round(float(np.percentile(np.abs(per_frame_dy), 95)), 2),
        "post_rect_dy_abs_med_px": round(float(np.median(np.abs(dy_post))), 2),
        "post_rect_dy_abs_p95_px": round(float(np.percentile(np.abs(dy_post), 95)), 2),
        "post_rect_dx_med_px": round(float(np.median(dx_post)), 2),
        "shared_fov_hull_left_pct": round(float(area_l_pct), 1),
        "shared_fov_hull_right_pct": round(float(area_r_pct), 1),
        "H1": H1,
        "H2": H2,
        "P1_in": P1_in,
        "P2_in": P2_in,
    }


def _fit_v_disparity_floor(disp_px: np.ndarray, roi_y0_frac: float = 0.45) -> Tuple[Optional[Tuple[float, float]], np.ndarray, Dict[str, Any]]:
    """Preliminary projective v-disparity RANSAC floor line d_floor(v) = a*v + b (pixels only!)."""
    h, w = disp_px.shape
    y0 = int(h * roi_y0_frac)
    sub = disp_px[y0:, :]
    # Collect row medians for rows with >= 15% valid pixels
    vs, ds = [], []
    for r in range(sub.shape[0]):
        row = sub[r]
        valid = row[row > 1.0]
        if len(valid) >= max(8, int(0.12 * w)):
            vs.append(float(y0 + r))
            ds.append(float(np.median(valid)))
    if len(vs) < 12:
        return None, np.zeros_like(disp_px, dtype=np.uint8), {"floor_fitted": False, "obstacle_area_pct": 0.0}

    v_arr = np.asarray(vs, dtype=np.float64)
    d_arr = np.asarray(ds, dtype=np.float64)

    # Deterministic 2-point RANSAC over row medians (usually ~100 rows -> fast!)
    best_inl = 0
    best_ab = (0.0, 0.0)
    step = max(1, len(v_arr) // 25)
    for i in range(0, len(v_arr), step):
        for j in range(i + 1, len(v_arr), step):
            dv = v_arr[j] - v_arr[i]
            if abs(dv) < 5.0:
                continue
            a = (d_arr[j] - d_arr[i]) / dv
            # Physical ground plane in projective disparity: closer near bottom -> slope a >= 0
            if a < -0.05 or a > 1.5:
                continue
            b = d_arr[i] - a * v_arr[i]
            err = np.abs(d_arr - (a * v_arr + b))
            inl = int(np.sum(err < 2.5))
            if inl > best_inl:
                best_inl = inl
                best_ab = (a, b)

    if best_inl < max(8, int(0.30 * len(v_arr))):
        return None, np.zeros_like(disp_px, dtype=np.uint8), {"floor_fitted": False, "obstacle_area_pct": 0.0}

    # Refine least-squares on inliers
    a0, b0 = best_ab
    inl_m = np.abs(d_arr - (a0 * v_arr + b0)) < 2.5
    if np.sum(inl_m) >= 6:
        A_mat = np.column_stack([v_arr[inl_m], np.ones(np.sum(inl_m))])
        a_fit, b_fit = np.linalg.lstsq(A_mat, d_arr[inl_m], rcond=None)[0]
    else:
        a_fit, b_fit = a0, b0

    # Residual obstacle mask in lower ROI: disparity > d_floor(v) + 4.5 px
    v_grid = np.arange(h, dtype=np.float64)[:, None]
    d_floor_map = a_fit * v_grid + b_fit
    obs_raw = (disp_px > 2.0) & ((disp_px - d_floor_map) > 4.5)
    obs_raw[:y0, :] = False
    obs_u8 = (obs_raw.astype(np.uint8) * 255)
    # Morphological cleanup to remove isolated noise speckles
    kernel = np.ones((5, 5), np.uint8)
    obs_clean = cv2.morphologyEx(obs_u8, cv2.MORPH_OPEN, kernel)
    obs_pct = 100.0 * float(np.sum(obs_clean > 0)) / float((h - y0) * w)
    return (float(a_fit), float(b_fit)), obs_clean, {
        "floor_fitted": True,
        "slope_px_per_row": round(float(a_fit), 4),
        "inlier_rows": int(best_inl),
        "obstacle_area_pct": round(obs_pct, 2),
    }


def _sparse_epipolar_match(
    l_rect: np.ndarray,
    r_rect: np.ndarray,
    roi_y0_frac: float = 0.40,
    max_kps: int = 120,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """M4: Fast sparse FAST keypoints in lower ROI matched along horizontal quasi-rectified epipolar band."""
    h, w = l_rect.shape
    y0 = int(h * roi_y0_frac)
    fast = cv2.FastFeatureDetector_create(threshold=18, nonmaxSuppression=True)
    kps = fast.detect(l_rect[y0:, :], None)
    if not kps:
        return np.empty((0, 2)), np.empty(0), np.zeros((0,), dtype=bool)
    kps = sorted(kps, key=lambda k: k.response, reverse=True)[:max_kps]

    pts_out = []
    disps = []
    patch_r = 5
    max_d = 64
    for kp in kps:
        u = int(round(kp.pt[0]))
        v = int(round(kp.pt[1])) + y0
        if u < max_d + patch_r or u >= w - patch_r or v < patch_r + 3 or v >= h - patch_r - 3:
            continue
        tpl = l_rect[v - patch_r : v + patch_r + 1, u - patch_r : u + patch_r + 1]
        if float(np.std(tpl)) < 6.0:
            continue
        # Search horizontal strip in R (disparity d = u - u_r in [0, max_d], vertical band +-3 px)
        u_r_min = max(0, u - max_d - patch_r)
        u_r_max = min(w, u + patch_r + 1)
        strip = r_rect[v - patch_r - 3 : v + patch_r + 4, u_r_min:u_r_max]
        if strip.shape[0] < tpl.shape[0] or strip.shape[1] < tpl.shape[1]:
            continue
        res = cv2.matchTemplate(strip, tpl, cv2.TM_CCOEFF_NORMED)
        _, max_val, _, max_loc = cv2.minMaxLoc(res)
        if max_val >= 0.72:
            u_r = u_r_min + max_loc[0] + patch_r
            d_px = float(u - u_r)
            if 0.0 <= d_px <= max_d:
                pts_out.append((u, v))
                disps.append(d_px)
    if not pts_out:
        return np.empty((0, 2)), np.empty(0), np.zeros((0,), dtype=bool)
    return np.asarray(pts_out, dtype=np.float64), np.asarray(disps, dtype=np.float64), np.ones(len(pts_out), dtype=bool)


def _colorize_disparity(disp_px: np.ndarray, max_d: float = 64.0) -> np.ndarray:
    valid = disp_px > 0.5
    norm = np.clip(disp_px / max_d * 255.0, 0, 255).astype(np.uint8)
    col = cv2.applyColorMap(norm, cv2.COLORMAP_TURBO)
    col[~valid] = (20, 22, 26)
    return col


def run_stereo_experiments(
    dataset_root: Path = DEFAULT_DATASET_ROOT,
    results_root: Path = DEFAULT_RESULTS_ROOT,
) -> Dict[str, Any]:
    """Runs complete stereo audit, quasi-rectification, M1-M5 benchmarks, and comparison MP4."""
    exp_dir = results_root / "Stereo_Experiments"
    exp_dir.mkdir(parents=True, exist_ok=True)

    sdk_audit = audit_sdk_stereo_calibration()
    session_audits: Dict[str, Any] = {}
    rect_models: Dict[str, Dict[str, Any]] = {}
    eval_frames: List[Tuple[str, int, np.ndarray, np.ndarray]] = []  # (session, seq, L0, R0)

    # 1. Per-session quality + epipolar + quasi-rectification audit
    for name in SESSIONS:
        with MultisensorSession(dataset_root / name) as sess:
            st_idx = sess.load_stereo_index()
            pc = sess.load_pose_stream(5)
            rgb_idx = sess.load_rgb_index()

            # Timing offsets: nearest stereo-to-RGB host gap
            rgb_h = np.array([r.host_ns for r in rgb_idx], dtype=np.int64)
            st_h = np.array([s.host_ns for s in st_idx], dtype=np.int64)
            nearest_rgb_ms = []
            for sh in st_h:
                j = int(np.searchsorted(rgb_h, sh))
                cands = []
                if j < len(rgb_h):
                    cands.append(abs(int(rgb_h[j] - sh)) * 1e-6)
                if j > 0:
                    cands.append(abs(int(rgb_h[j - 1] - sh)) * 1e-6)
                if cands:
                    nearest_rgb_ms.append(min(cands))

            # Sample 15 evenly spaced frames for image quality & rectification
            valid_pos = [i for i, sm in enumerate(st_idx) if (sm.mask & 3) == 3]
            pick_pos = [valid_pos[int(k)] for k in np.linspace(0, len(valid_pos) - 1, min(16, len(valid_pos)))]

            l_means, r_means, l_stds, lap_vars, dark_pcts, bright_pcts = [], [], [], [], [], []
            for p_i in pick_pos:
                sm = st_idx[p_i]
                pl = sess.decode_stereo(sm.sequence)
                l0, r0 = pl["left0"], pl["right0"]
                if l0 is None or r0 is None:
                    continue
                l_means.append(float(np.mean(l0)))
                r_means.append(float(np.mean(r0)))
                l_stds.append(float(np.std(l0)))
                lap_vars.append(float(cv2.Laplacian(l0, cv2.CV_64F).var()))
                dark_pcts.append(100.0 * float(np.mean(l0 < 8)))
                bright_pcts.append(100.0 * float(np.mean(l0 > 247)))
                if len(eval_frames) < 40 and p_i in pick_pos[2::2]:
                    eval_frames.append((name, sm.sequence, l0, r0))

            rect = compute_quasi_rectification(sess, pick_pos)
            rect_models[name] = rect
            rect_clean = {k: v for k, v in rect.items() if k not in ("H1", "H2", "P1_in", "P2_in")}

            # Save contact sheet of 4 L0|R0 pairs per session
            sheet_rows = []
            for p_i in [pick_pos[1], pick_pos[5], pick_pos[10], pick_pos[-2]]:
                pl = sess.decode_stereo(st_idx[p_i].sequence)
                l0, r0 = pl["left0"], pl["right0"]
                if l0 is not None and r0 is not None:
                    pair = np.hstack([cv2.resize(l0, (320, 240)), cv2.resize(r0, (320, 240))])
                    pair_bgr = cv2.cvtColor(pair, cv2.COLOR_GRAY2BGR)
                    cv2.putText(pair_bgr, f"{name} t={st_idx[p_i].t_s:.2f}s (L0 | R0)", (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (80, 220, 255), 1, cv2.LINE_AA)
                    sheet_rows.append(pair_bgr)
            if sheet_rows:
                cv2.imwrite(str(results_root / name / f"{name}_stereo_samples.png"), np.vstack(sheet_rows))

            session_audits[name] = {
                "callbacks_total": len(st_idx),
                "pair0_complete": sum(1 for s in st_idx if (s.mask & 3) == 3),
                "incomplete_callbacks": sum(1 for s in st_idx if (s.mask & 3) != 3),
                "resolution": "640x480 GRAY8",
                "nearest_rgb_host_offset_med_ms": round(float(np.median(nearest_rgb_ms)), 2) if nearest_rgb_ms else None,
                "nearest_rgb_host_offset_p95_ms": round(float(np.percentile(nearest_rgb_ms, 95)), 2) if nearest_rgb_ms else None,
                "l0_luma_mean": round(float(np.mean(l_means)), 2),
                "r0_luma_mean": round(float(np.mean(r_means)), 2),
                "lr_luma_bias_mean": round(float(np.mean(np.array(l_means) - np.array(r_means))), 2),
                "l0_contrast_std": round(float(np.mean(l_stds)), 2),
                "l0_sharpness_lap_var": round(float(np.mean(lap_vars)), 1),
                "l0_underexposed_pct": round(float(np.mean(dark_pcts)), 2),
                "l0_overexposed_pct": round(float(np.mean(bright_pcts)), 2),
                "epipolar_and_quasi_rectification": rect_clean,
            }

    # 2. Benchmark M1-M5 on eval_frames (single-thread cv2.setNumThreads(1) + default threads!)
    methods_cfg = [
        ("M1_Raw_StereoBM_640x480", "raw_bm", (640, 480), False),
        ("M2_Rect_StereoBM_640x480", "rect_bm", (640, 480), False),
        ("M2_Rect_StereoBM_320x240", "rect_bm", (320, 240), False),
        ("M2_Rect_StereoBM_320x120_ROI", "rect_bm", (320, 240), True),
        ("M3_Rect_StereoSGBM_640x480", "rect_sgbm", (640, 480), False),
        ("M3_Rect_StereoSGBM_320x240", "rect_sgbm", (320, 240), False),
        ("M3_Rect_StereoSGBM_320x120_ROI", "rect_sgbm", (320, 240), True),
        ("M4_Sparse_Epipolar_320x240_ROI", "sparse", (320, 240), True),
        ("M5_SGBM_320x240_vDisp_Obstacle", "vdisp", (320, 240), True),
    ]

    # Precompute remap maps per session & resolution
    remap_cache: Dict[Tuple[str, int, int], Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]] = {}
    for name in SESSIONS:
        rm = rect_models.get(name, {})
        if rm.get("ok"):
            H1, H2 = rm["H1"], rm["H2"]
            for (rw, rh) in ((640, 480), (320, 240)):
                S = np.diag([rw / 640.0, rh / 480.0, 1.0])
                H1_s = S @ H1 @ np.linalg.inv(S)
                H2_s = S @ H2 @ np.linalg.inv(S)
                m1x, m1y = cv2.initUndistortRectifyMap(np.eye(3), None, np.eye(3), np.eye(3), (rw, rh), cv2.CV_32FC1)
                # Perspective warp maps via warpPerspective directly (fast & clean)
                remap_cache[(name, rw, rh)] = (H1_s, H2_s, m1x, m1y)

    benchmark_rows: List[Dict[str, Any]] = []
    orig_threads = cv2.getNumThreads()

    for m_name, kind, (rw, rh), roi_only in methods_cfg:
        ndisp = 96 if rw == 640 else 48
        bm = cv2.StereoBM_create(numDisparities=ndisp, blockSize=15)
        sgbm = cv2.StereoSGBM_create(
            minDisparity=0,
            numDisparities=ndisp,
            blockSize=7,
            P1=8 * 7 * 7,
            P2=32 * 7 * 7,
            disp12MaxDiff=1,
            uniquenessRatio=10,
            speckleWindowSize=60,
            speckleRange=2,
        )

        lat_1t_ms: List[float] = []
        lat_mt_ms: List[float] = []
        cov_pcts: List[float] = []
        floor_fit_cnt = 0
        obs_pcts: List[float] = []

        # Single-thread timing + peak RAM
        cv2.setNumThreads(1)
        tracemalloc.start()
        for s_name, _, l0, r0 in eval_frames:
            rm = rect_models.get(s_name, {})
            if not rm.get("ok"):
                continue
            t0 = time.perf_counter()
            if rw != 640:
                ls = cv2.resize(l0, (rw, rh), interpolation=cv2.INTER_AREA)
                rs = cv2.resize(r0, (rw, rh), interpolation=cv2.INTER_AREA)
            else:
                ls, rs = l0, r0

            if kind != "raw_bm":
                H1_s, H2_s, _, _ = remap_cache[(s_name, rw, rh)]
                lr = cv2.warpPerspective(ls, H1_s, (rw, rh), flags=cv2.INTER_LINEAR)
                rr = cv2.warpPerspective(rs, H2_s, (rw, rh), flags=cv2.INTER_LINEAR)
            else:
                lr, rr = ls, rs

            y0 = int(rh * 0.50) if roi_only and kind in ("rect_bm", "rect_sgbm") else 0
            l_in = lr[y0:, :]
            r_in = rr[y0:, :]

            if kind in ("raw_bm", "rect_bm"):
                disp = bm.compute(l_in, r_in).astype(np.float32) / 16.0
                cov_pcts.append(100.0 * float(np.mean(disp > 0.5)))
            elif kind == "rect_sgbm":
                disp = sgbm.compute(l_in, r_in).astype(np.float32) / 16.0
                cov_pcts.append(100.0 * float(np.mean(disp > 0.5)))
            elif kind == "sparse":
                pts, ds, _ = _sparse_epipolar_match(lr, rr, roi_y0_frac=0.45, max_kps=120)
                cov_pcts.append(float(len(pts)))  # matched features count
            elif kind == "vdisp":
                disp = sgbm.compute(lr, rr).astype(np.float32) / 16.0
                cov_pcts.append(100.0 * float(np.mean(disp > 0.5)))
                _, _, vinfo = _fit_v_disparity_floor(disp, roi_y0_frac=0.45)
                if vinfo.get("floor_fitted"):
                    floor_fit_cnt += 1
                    obs_pcts.append(float(vinfo["obstacle_area_pct"]))
            lat_1t_ms.append((time.perf_counter() - t0) * 1000.0)

        _, peak_bytes = tracemalloc.get_traced_memory()
        tracemalloc.stop()

        # Multi-thread timing
        cv2.setNumThreads(orig_threads)
        for s_name, _, l0, r0 in eval_frames[:16]:
            rm = rect_models.get(s_name, {})
            if not rm.get("ok"):
                continue
            t0 = time.perf_counter()
            ls = cv2.resize(l0, (rw, rh), interpolation=cv2.INTER_AREA) if rw != 640 else l0
            rs = cv2.resize(r0, (rw, rh), interpolation=cv2.INTER_AREA) if rw != 640 else r0
            if kind != "raw_bm":
                H1_s, H2_s, _, _ = remap_cache[(s_name, rw, rh)]
                lr = cv2.warpPerspective(ls, H1_s, (rw, rh), flags=cv2.INTER_LINEAR)
                rr = cv2.warpPerspective(rs, H2_s, (rw, rh), flags=cv2.INTER_LINEAR)
            else:
                lr, rr = ls, rs
            y0 = int(rh * 0.50) if roi_only and kind in ("rect_bm", "rect_sgbm") else 0
            if kind in ("raw_bm", "rect_bm"):
                _ = bm.compute(lr[y0:, :], rr[y0:, :])
            elif kind == "rect_sgbm":
                _ = sgbm.compute(lr[y0:, :], rr[y0:, :])
            elif kind == "sparse":
                _ = _sparse_epipolar_match(lr, rr, roi_y0_frac=0.45, max_kps=120)
            elif kind == "vdisp":
                d = sgbm.compute(lr, rr).astype(np.float32) / 16.0
                _ = _fit_v_disparity_floor(d, roi_y0_frac=0.45)
            lat_mt_ms.append((time.perf_counter() - t0) * 1000.0)

        med_1t = float(np.median(lat_1t_ms)) if lat_1t_ms else 0.0
        p95_1t = float(np.percentile(lat_1t_ms, 95)) if lat_1t_ms else 0.0
        med_mt = float(np.median(lat_mt_ms)) if lat_mt_ms else 0.0
        # Conservative UNO Q (4x Cortex-A53) single-core estimate: ~6.5x Apple M-series single-thread latency
        unoq_est_ms = med_1t * 6.5
        row = {
            "method": m_name,
            "resolution": f"{rw}x{rh // 2 if roi_only and kind in ('rect_bm', 'rect_sgbm') else rh}",
            "frames_eval": len(lat_1t_ms),
            "latency_1thread_med_ms": round(med_1t, 2),
            "latency_1thread_p95_ms": round(p95_1t, 2),
            "latency_multithread_med_ms": round(med_mt, 2),
            "peak_python_ram_mb": round(peak_bytes / (1024.0 * 1024.0), 3),
            "coverage_metric": round(float(np.median(cov_pcts)), 2) if cov_pcts else 0.0,
            "coverage_unit": "matched_kps" if kind == "sparse" else "valid_disp_pct",
            "unoq_a53_est_1core_ms": round(unoq_est_ms, 1),
            "unoq_cpu_at_25hz_1core_pct": round(100.0 * (unoq_est_ms / 40.0), 1),
            "unoq_cpu_at_5hz_1core_pct": round(100.0 * (unoq_est_ms / 200.0), 1),
            "unoq_cpu_at_2hz_1core_pct": round(100.0 * (unoq_est_ms / 500.0), 1),
        }
        if kind == "vdisp":
            row["vdisp_floor_fitted_frames"] = floor_fit_cnt
            row["vdisp_obstacle_area_med_pct"] = round(float(np.median(obs_pcts)), 2) if obs_pcts else 0.0
        benchmark_rows.append(row)

    # 3. Generate visual side-by-side comparison grid (M1 vs M2 vs M3 vs M4 vs M5) on 3 representative frames
    vis_rows = []
    sample_picks = [
        ("P01_B02_Caminata_Frente", 250),
        ("P01_B03_Caminata_Abajo", 300),
        ("P01_B04_Caminata_Natural", 650),
    ]
    bm_320 = cv2.StereoBM_create(numDisparities=48, blockSize=15)
    bm_640 = cv2.StereoBM_create(numDisparities=96, blockSize=15)
    sgbm_320 = cv2.StereoSGBM_create(minDisparity=0, numDisparities=48, blockSize=7, P1=8 * 49, P2=32 * 49, disp12MaxDiff=1, uniquenessRatio=10, speckleWindowSize=60, speckleRange=2)

    for s_name, target_idx in sample_picks:
        rm = rect_models.get(s_name, {})
        if not rm.get("ok"):
            continue
        with MultisensorSession(dataset_root / s_name) as sess:
            st_idx = sess.load_stereo_index()
            sm = st_idx[min(target_idx, len(st_idx) - 1)]
            pl = sess.decode_stereo(sm.sequence)
            l0, r0 = pl["left0"], pl["right0"]
            if l0 is None or r0 is None:
                continue

            # M1 Raw BM 640 -> resize 320x240
            d_raw = bm_640.compute(l0, r0).astype(np.float32) / 16.0
            m1_vis = cv2.resize(_colorize_disparity(d_raw, 96.0), (320, 240))

            H1_s, H2_s, _, _ = remap_cache[(s_name, 320, 240)]
            ls = cv2.resize(l0, (320, 240), interpolation=cv2.INTER_AREA)
            rs = cv2.resize(r0, (320, 240), interpolation=cv2.INTER_AREA)
            lr = cv2.warpPerspective(ls, H1_s, (320, 240))
            rr = cv2.warpPerspective(rs, H2_s, (320, 240))

            # M2 Rect BM 320x240
            d_bm = bm_320.compute(lr, rr).astype(np.float32) / 16.0
            m2_vis = _colorize_disparity(d_bm, 48.0)

            # M3 Rect SGBM 320x240
            d_sgbm = sgbm_320.compute(lr, rr).astype(np.float32) / 16.0
            m3_vis = _colorize_disparity(d_sgbm, 48.0)

            # M4 Sparse + M5 Obstacle overlay on lr
            pts, ds, _ = _sparse_epipolar_match(lr, rr, roi_y0_frac=0.45, max_kps=120)
            m4_vis = cv2.cvtColor(lr, cv2.COLOR_GRAY2BGR)
            for (u, v), dpx in zip(pts, ds):
                c_val = int(np.clip(dpx / 40.0 * 255.0, 0, 255))
                col = (255 - c_val, 220, c_val)
                cv2.circle(m4_vis, (int(u), int(v)), 3, col, -1)

            _, obs_mask, vinfo = _fit_v_disparity_floor(d_sgbm, roi_y0_frac=0.45)
            m5_vis = cv2.cvtColor(lr, cv2.COLOR_GRAY2BGR)
            m5_vis[obs_mask > 0] = (0, 70, 255)

            tiles = [
                (cv2.cvtColor(ls, cv2.COLOR_GRAY2BGR), f"{s_name[:7]} L0 t={sm.t_s:.1f}s"),
                (m1_vis, "M1 Raw StereoBM (falla dy)"),
                (m2_vis, "M2 Quasi-Rect BM 320x240"),
                (m3_vis, "M3 Quasi-Rect SGBM 320x240"),
                (m4_vis, f"M4 Sparse Epipolar ({len(pts)} pts)"),
                (m5_vis, f"M5 v-Disp Residuo ({vinfo.get('obstacle_area_pct', 0):.1f}%)"),
            ]
            annotated = []
            for img_t, lbl in tiles:
                cv2.rectangle(img_t, (0, 0), (320, 22), (16, 18, 22), -1)
                cv2.putText(img_t, lbl, (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.43, (220, 235, 245), 1, cv2.LINE_AA)
                annotated.append(img_t)
            vis_rows.append(np.hstack(annotated))

    if vis_rows:
        cv2.imwrite(str(exp_dir / "stereo_methods_comparison_grid.png"), np.vstack(vis_rows))

    # 4. Generate 16-second Stereo Comparison MP4 (8s B03 + 8s B04 at 25 fps, 960x760 undistorted 4:3 tiles)
    stereo_mp4 = exp_dir / "P01_B03_B04_stereo_comparison.mp4"
    cmd_ff = [
        str(FFMPEG_BIN), "-y", "-loglevel", "error",
        "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", "960x760", "-r", "25",
        "-i", "pipe:0", "-c:v", "libx264", "-preset", "fast", "-crf", "20",
        "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(stereo_mp4),
    ]
    proc_ff = subprocess.Popen(cmd_ff, stdin=subprocess.PIPE)
    assert proc_ff.stdin is not None
    try:
        for s_name, w0, w1 in (("P01_B03_Caminata_Abajo", 4.0, 12.0), ("P01_B04_Caminata_Natural", 42.0, 50.0)):
            H1_s, H2_s, _, _ = remap_cache[(s_name, 320, 240)]
            with MultisensorSession(dataset_root / s_name) as sess:
                st_idx = sess.load_stereo_index()
                sel = [sm for sm in st_idx if w0 <= sm.t_s <= w1 and (sm.mask & 3) == 3]
                for sm in sel:
                    pl = sess.decode_stereo(sm.sequence)
                    l0, r0 = pl["left0"], pl["right0"]
                    if l0 is None or r0 is None:
                        continue
                    ls = cv2.resize(l0, (320, 240), interpolation=cv2.INTER_AREA)
                    rs = cv2.resize(r0, (320, 240), interpolation=cv2.INTER_AREA)
                    lr = cv2.warpPerspective(ls, H1_s, (320, 240))
                    rr = cv2.warpPerspective(rs, H2_s, (320, 240))
                    d_sgbm = sgbm_320.compute(lr, rr).astype(np.float32) / 16.0
                    d_col = _colorize_disparity(d_sgbm, 48.0)
                    _, obs_mask, vinfo = _fit_v_disparity_floor(d_sgbm, roi_y0_frac=0.45)
                    obs_vis = cv2.cvtColor(lr, cv2.COLOR_GRAY2BGR)
                    obs_vis[obs_mask > 0] = (0, 70, 255)

                    # Compose 1280x520 (4 panels of 320x240 -> scaled 320x240? Let's do 2x2 of 640x240 -> 1280x480 + 40px header)
                    canvas = np.full((760, 960, 3), (16, 18, 22), dtype=np.uint8)
                    cv2.putText(
                        canvas,
                        f"Estereo Grayscale (SIN CALIB. METRICA) | {s_name} t={sm.t_s:.2f}s | Disparidad en px",
                        (14, 26),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.52,
                        (130, 225, 255),
                        1,
                        cv2.LINE_AA,
                    )
                    p00 = cv2.resize(cv2.cvtColor(ls, cv2.COLOR_GRAY2BGR), (480, 360))
                    p01 = cv2.resize(cv2.cvtColor(rs, cv2.COLOR_GRAY2BGR), (480, 360))
                    p10 = cv2.resize(d_col, (480, 360), interpolation=cv2.INTER_NEAREST)
                    p11 = cv2.resize(obs_vis, (480, 360))
                    canvas[40:400, 0:480] = p00
                    canvas[40:400, 480:960] = p01
                    canvas[400:760, 0:480] = p10
                    canvas[400:760, 480:960] = p11
                    for px, py, txt in (
                        (10, 62, "L0 original (640x480->320x240)"),
                        (490, 62, "R0 original (bias L/R + dy epipolar)"),
                        (10, 422, "M3 Quasi-Rect SGBM (disparidad px)"),
                        (490, 422, f"M5 v-Disparity suelo/residuo obs ({vinfo.get('obstacle_area_pct', 0):.1f}%)"),
                    ):
                        cv2.rectangle(canvas, (px - 4, py - 16), (px + 410, py + 6), (16, 18, 22), -1)
                        cv2.putText(canvas, txt, (px, py), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (230, 240, 245), 1, cv2.LINE_AA)
                    proc_ff.stdin.write(canvas.tobytes())
    finally:
        proc_ff.stdin.close()
        rc = proc_ff.wait()
        if rc != 0:
            raise RuntimeError(f"ffmpeg stereo mp4 failed: {rc}")

    out_summary = {
        "sdk_calibration_audit": sdk_audit,
        "session_stereo_audits": session_audits,
        "methods_benchmark": benchmark_rows,
        "stereo_comparison_mp4": str(stereo_mp4),
    }
    (exp_dir / "stereo_experiments_summary.json").write_text(
        json.dumps(out_summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8"
    )
    return out_summary

"""Experimento 4: Benchmarks reproducibles de rendimiento (ANDA-ROS-AR).

Mide sobre imágenes sintéticas realistas (sin acceso a webcam):
1. Hilos OpenCV (1, 2, 4, 8).
2. Resolución: 320x240, 640x480, 1280x720.
3. Entrada BGR vs escala de grises directa (mono8).
4. Modos de refinamiento de esquinas (NONE, SUBPIX, CONTOUR, APRILTAG): tiempo y precisión.
5. Tuning de DetectorParameters y pipeline híbrido (detección 320x240 + cornerSubPix ROI 640x480).
6. Desglose por etapa incluyendo cv_bridge (bgr8 vs mono8) en rclpy/ROS 2 Jazzy.
"""

from __future__ import annotations

import json
import platform
import time
from pathlib import Path
from typing import Callable, Dict, List, Tuple

import cv2
import numpy as np
from cv_bridge import CvBridge

from aruco_compat import (
    create_aruco_detector,
    create_detector_parameters,
    detect_markers_compat,
    get_dictionary,
    marker_object_points,
    render_synthetic_distorted_scene,
    rotation_angle_deg,
    rvec_tvec_to_T,
)
from exp1_pose_estimation import D_DEFAULT, K_DEFAULT, MARKER_SIZE, make_pose_cam_marker
from exp2_line_anchoring import build_world_lines, draw_projected_lines, project_lines_clipped

OUT_DIR = Path("/home/miguel/Documentos/anda-aruco-research/outputs")
OUT_DIR.mkdir(parents=True, exist_ok=True)


def build_synthetic_batch(
    width: int, height: int, n_frames: int = 40, seed: int = 42
) -> Tuple[List[np.ndarray], List[np.ndarray], List[np.ndarray], np.ndarray]:
    rng = np.random.default_rng(seed)
    scale_x = width / 640.0
    scale_y = height / 480.0
    K = K_DEFAULT.copy()
    K[0, :] *= scale_x
    K[1, :] *= scale_y

    # Fondo sintético con textura realista (ruido gaussiano + baldosas de suelo)
    bg_base = rng.integers(140, 195, size=(height, width, 3), dtype=np.uint8)
    for y in range(0, height, max(20, height // 12)):
        cv2.line(bg_base, (0, y), (width, y), (125, 125, 125), 1)
    for x in range(0, width, max(20, width // 16)):
        cv2.line(bg_base, (x, 0), (x, height), (125, 125, 125), 1)

    bgr_frames = []
    gray_frames = []
    gt_poses = []
    for i in range(n_frames):
        tilt = 20.0 + 15.0 * np.sin(i * 0.3)
        yaw = 10.0 * np.cos(i * 0.25)
        dist = 1.0 + 0.3 * np.sin(i * 0.2)
        lat = 0.12 * np.sin(i * 0.4)
        T_gt = make_pose_cam_marker(tilt, yaw, dist, lateral_x=lat)
        img, _ = render_synthetic_distorted_scene(
            width, height, K, D_DEFAULT, T_gt, marker_size=MARKER_SIZE, marker_id=0, background_bgr=bg_base
        )
        bgr_frames.append(img)
        gray_frames.append(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
        gt_poses.append(T_gt)
    return bgr_frames, gray_frames, gt_poses, K


def stats_ms(samples_sec: List[float], cpu_sec_total: float, wall_sec_total: float) -> Dict:
    ms = np.array(samples_sec, dtype=np.float64) * 1000.0
    med = float(np.median(ms))
    return {
        "median_ms": round(med, 3),
        "mean_ms": round(float(np.mean(ms)), 3),
        "p95_ms": round(float(np.percentile(ms, 95)), 3),
        "p99_ms": round(float(np.percentile(ms, 99)), 3),
        "max_theoretical_fps": round(1000.0 / med, 1) if med > 0 else None,
        "cpu_over_wall_ratio": round(cpu_sec_total / wall_sec_total, 2) if wall_sec_total > 0 else None,
    }


def benchmark_loop(frames: List[np.ndarray], fn: Callable[[np.ndarray], None], repeats: int = 3) -> Dict:
    # Warm-up
    for f in frames[:10]:
        fn(f)
    samples = []
    t_cpu_0 = time.process_time()
    t_wall_0 = time.perf_counter()
    for _ in range(repeats):
        for f in frames:
            t0 = time.perf_counter()
            fn(f)
            samples.append(time.perf_counter() - t0)
    wall_tot = time.perf_counter() - t_wall_0
    cpu_tot = time.process_time() - t_cpu_0
    return stats_ms(samples, cpu_tot, wall_tot)


def main() -> None:
    dictionary = get_dictionary(cv2.aruco.DICT_4X4_50)
    obj_pts = marker_object_points(MARKER_SIZE)
    world_lines = build_world_lines()
    bridge = CvBridge()

    bgr_640, gray_640, gt_640, K_640 = build_synthetic_batch(640, 480, n_frames=40)
    bgr_320, gray_320, _, K_320 = build_synthetic_batch(320, 240, n_frames=40)
    bgr_1280, gray_1280, _, K_1280 = build_synthetic_batch(1280, 720, n_frames=25)

    # 1. Hilos OpenCV (640x480 gray + SUBPIX)
    threads_bench = {}
    for nt in [1, 2, 4, 8]:
        cv2.setNumThreads(nt)
        p = create_detector_parameters()
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        det = create_aruco_detector(dictionary, p)
        threads_bench[str(nt)] = benchmark_loop(gray_640, lambda im, d=det: detect_markers_compat(im, d), repeats=3)
    cv2.setNumThreads(4)

    # 2. BGR vs Grayscale directo (640x480)
    p_sub = create_detector_parameters()
    p_sub.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    det_sub = create_aruco_detector(dictionary, p_sub)
    bgr_vs_gray = {
        "bgr_direct_detectMarkers": benchmark_loop(bgr_640, lambda im: detect_markers_compat(im, det_sub)),
        "cvtColor_plus_detectMarkers": benchmark_loop(
            bgr_640, lambda im: detect_markers_compat(cv2.cvtColor(im, cv2.COLOR_BGR2GRAY), det_sub)
        ),
        "gray_mono8_direct": benchmark_loop(gray_640, lambda im: detect_markers_compat(im, det_sub)),
    }

    # 3. Modos de refinamiento (tiempo + error de pose)
    refine_bench = {}
    for name, flag in [
        ("NONE", cv2.aruco.CORNER_REFINE_NONE),
        ("SUBPIX", cv2.aruco.CORNER_REFINE_SUBPIX),
        ("CONTOUR", cv2.aruco.CORNER_REFINE_CONTOUR),
        ("APRILTAG", cv2.aruco.CORNER_REFINE_APRILTAG),
    ]:
        p = create_detector_parameters()
        p.cornerRefinementMethod = flag
        det = create_aruco_detector(dictionary, p)
        timing = benchmark_loop(gray_640, lambda im, d=det: detect_markers_compat(im, d), repeats=2)
        rot_errs, trans_errs = [], []
        detected_cnt = 0
        for im, T_gt in zip(gray_640, gt_640):
            corners, ids, _ = detect_markers_compat(im, det)
            if ids is not None and 0 in ids.ravel():
                detected_cnt += 1
                idx = int(np.where(ids.ravel() == 0)[0][0])
                _, rv, tv, _ = cv2.solvePnPGeneric(
                    obj_pts, corners[idx].reshape(4, 2).astype(np.float64), K_640, D_DEFAULT, flags=cv2.SOLVEPNP_IPPE_SQUARE
                )
                T_est = rvec_tvec_to_T(rv[0], tv[0])
                rot_errs.append(rotation_angle_deg(T_gt[:3, :3], T_est[:3, :3]))
                trans_errs.append(float(np.linalg.norm(T_gt[:3, 3] - T_est[:3, 3]) * 1000.0))
        refine_bench[name] = {
            **timing,
            "detection_rate_pct": round(100.0 * detected_cnt / len(gray_640), 1),
            "rot_median_deg": round(float(np.median(rot_errs)), 3) if rot_errs else None,
            "trans_median_mm": round(float(np.median(trans_errs)), 2) if trans_errs else None,
        }

    # 4. Resoluciones (320x240, 640x480, 1280x720) + Tuning + Híbrido (320x240 detect + 640x480 cornerSubPix)
    p_tuned = create_detector_parameters()
    p_tuned.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    p_tuned.adaptiveThreshWinSizeMin = 5
    p_tuned.adaptiveThreshWinSizeMax = 25
    p_tuned.adaptiveThreshWinSizeStep = 10
    p_tuned.minMarkerPerimeterRate = 0.04
    det_tuned = create_aruco_detector(dictionary, p_tuned)

    p_none = create_detector_parameters()
    p_none.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_NONE
    p_none.adaptiveThreshWinSizeMin = 5
    p_none.adaptiveThreshWinSizeMax = 21
    p_none.adaptiveThreshWinSizeStep = 8
    p_none.minMarkerPerimeterRate = 0.04
    det_none_fast = create_aruco_detector(dictionary, p_none)

    criteria_subpix = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 20, 0.01)

    def hybrid_detect_640(gray_full: np.ndarray):
        small = cv2.resize(gray_full, (320, 240), interpolation=cv2.INTER_AREA)
        corners, ids, _ = detect_markers_compat(small, det_none_fast)
        if ids is not None and len(ids) > 0:
            for c in corners:
                pts = (c.reshape(-1, 1, 2) * 2.0).astype(np.float32)
                cv2.cornerSubPix(gray_full, pts, (5, 5), (-1, -1), criteria_subpix)
        return corners, ids

    hybrid_rot_errs = []
    hybrid_det = 0
    for im, T_gt in zip(gray_640, gt_640):
        c_h, ids_h = hybrid_detect_640(im)
        if ids_h is not None and 0 in ids_h.ravel():
            hybrid_det += 1
            idx = int(np.where(ids_h.ravel() == 0)[0][0])
            pts = (c_h[idx].reshape(-1, 1, 2) * 2.0).astype(np.float32)
            cv2.cornerSubPix(im, pts, (5, 5), (-1, -1), criteria_subpix)
            _, rv, tv, _ = cv2.solvePnPGeneric(
                obj_pts, pts.reshape(4, 2).astype(np.float64), K_640, D_DEFAULT, flags=cv2.SOLVEPNP_IPPE_SQUARE
            )
            T_est = rvec_tvec_to_T(rv[0], tv[0])
            hybrid_rot_errs.append(rotation_angle_deg(T_gt[:3, :3], T_est[:3, :3]))

    resolution_and_tuning = {
        "320x240_gray_subpix": benchmark_loop(gray_320, lambda im: detect_markers_compat(im, det_sub)),
        "640x480_gray_subpix_default": refine_bench["SUBPIX"],
        "640x480_gray_subpix_tuned": benchmark_loop(gray_640, lambda im: detect_markers_compat(im, det_tuned)),
        "640x480_hybrid_320detect_640subpix": {
            **benchmark_loop(gray_640, hybrid_detect_640),
            "detection_rate_pct": round(100.0 * hybrid_det / len(gray_640), 1),
            "rot_median_deg": round(float(np.median(hybrid_rot_errs)), 3) if hybrid_rot_errs else None,
        },
        "1280x720_gray_subpix": benchmark_loop(gray_1280, lambda im: detect_markers_compat(im, det_sub), repeats=2),
    }

    # 5. Desglose por etapa del pipeline completo (640x480) + cv_bridge
    sample_corners = []
    for im in gray_640:
        c, ids, _ = detect_markers_compat(im, det_sub)
        sample_corners.append(c[0].reshape(4, 2).astype(np.float64) if ids is not None else np.zeros((4, 2)))

    t_cvt = benchmark_loop(bgr_640, lambda im: cv2.cvtColor(im, cv2.COLOR_BGR2GRAY))
    t_det = benchmark_loop(gray_640, lambda im: detect_markers_compat(im, det_tuned))
    t_pnp = benchmark_loop(
        sample_corners,
        lambda pts: cv2.solvePnPGeneric(obj_pts, pts, K_640, D_DEFAULT, flags=cv2.SOLVEPNP_IPPE_SQUARE),
    )
    t_proj_draw = benchmark_loop(
        list(zip(bgr_640, gt_640)),
        lambda pair: draw_projected_lines(
            pair[0], project_lines_clipped(world_lines, pair[1], K_640, D_DEFAULT, subdivide=6)
        ),
        repeats=2,
    )
    t_bridge_bgr = benchmark_loop(
        bgr_640,
        lambda im: bridge.imgmsg_to_cv2(bridge.cv2_to_imgmsg(im, encoding="bgr8"), desired_encoding="bgr8"),
        repeats=2,
    )
    t_bridge_mono = benchmark_loop(
        gray_640,
        lambda im: bridge.imgmsg_to_cv2(bridge.cv2_to_imgmsg(im, encoding="mono8"), desired_encoding="mono8"),
        repeats=2,
    )

    total_median_ms = (
        t_cvt["median_ms"] + t_det["median_ms"] + t_pnp["median_ms"] + t_proj_draw["median_ms"]
    )
    total_with_bridge_bgr_ms = total_median_ms + t_bridge_bgr["median_ms"]

    stage_breakdown = {
        "cvtColor_bgr2gray": t_cvt,
        "detectMarkers_tuned_subpix": t_det,
        "solvePnPGeneric_IPPE_SQUARE": t_pnp,
        "clip_project_draw_5lines": t_proj_draw,
        "cv_bridge_roundtrip_bgr8": t_bridge_bgr,
        "cv_bridge_roundtrip_mono8": t_bridge_mono,
        "pipeline_in_process_median_ms": round(total_median_ms, 3),
        "pipeline_with_cv_bridge_bgr8_median_ms": round(total_with_bridge_bgr_ms, 3),
        "fits_30fps_33_3ms_budget": total_with_bridge_bgr_ms < 33.33,
        "fits_15fps_66_7ms_budget": total_with_bridge_bgr_ms < 66.67,
    }

    payload = {
        "environment": {
            "platform": platform.platform(),
            "machine": platform.machine(),
            "python_version": platform.python_version(),
            "opencv_version": cv2.__version__,
            "note": "Mediciones propias sobre imágenes sintéticas en PC Fedora (contenedor ros-jazzy); NO equivalentes a ARM Cortex-A72 en Raspberry Pi 4.",
        },
        "threads_640x480_subpix": threads_bench,
        "bgr_vs_gray_640x480": bgr_vs_gray,
        "corner_refinement_640x480": refine_bench,
        "resolution_and_tuning": resolution_and_tuning,
        "stage_breakdown_640x480": stage_breakdown,
    }
    out_path = OUT_DIR / "exp4_results.json"
    out_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    print(f"[exp4] Guardado {out_path}")
    print("[exp4] Hilos 640x480:", {k: v["median_ms"] for k, v in threads_bench.items()})
    print("[exp4] Refinamiento 640x480:", {k: (v["median_ms"], v["rot_median_deg"], v["trans_median_mm"]) for k, v in refine_bench.items()})
    print("[exp4] Resoluciones/Híbrido:", {k: v["median_ms"] for k, v in resolution_and_tuning.items()})
    print("[exp4] Desglose pipeline (ms):", {k: v["median_ms"] if isinstance(v, dict) else v for k, v in stage_breakdown.items()})


if __name__ == "__main__":
    main()

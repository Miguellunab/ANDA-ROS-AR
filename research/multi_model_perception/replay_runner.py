#!/usr/bin/env python3
"""Orquestador en host para experimentos end-to-end sobre Dataset Lab con coordinación de CPU."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
import shlex
import subprocess
import sys
from typing import Any, Dict, List

THIS_DIR = Path(__file__).resolve().parent
REPO_ROOT = THIS_DIR.parents[1]
WORK_ROOT = REPO_ROOT / ".multi-model-lab"
OUT_ROOT = THIS_DIR / "outputs"

AI_LAB_ONNX = Path("/home/miguel/Documentos/anda-ai-lab/research/ai_lab/onnx")
DATASET_LAB_DIR = Path("/home/miguel/Documentos/anda-dataset-lab/.dataset-lab")
DATASET_LAB_SCRIPTS = Path("/home/miguel/Documentos/anda-dataset-lab/scripts")
CONTAINER_IMAGE = "localhost/anda-ros-ar:jazzy-portability"

if str(THIS_DIR) not in sys.path:
    sys.path.insert(0, str(THIS_DIR))

from host_guard import HostLoadMonitor, wait_for_quiet_host  # noqa: E402


BASELINE_MODELS = [
    ("segformer_b0_int8", 256, 192, 2, 10.0, 0.50, 0.0, 0.0),
    ("segformer_b0_fp32", 256, 192, 2, 10.0, 0.50, 0.0, 0.0),
    ("topformer_small_int8_qdq", 320, 256, 2, 10.0, 0.50, 0.0, 0.0),
    ("topformer_small_fp32", 320, 256, 2, 10.0, 0.50, 0.0, 0.0),
    ("seaformer_tiny_fp32", 320, 256, 2, 10.0, 0.50, 0.0, 0.0),
]

BASELINE_CASES = ["tum-floor", "tum-walking", "riverside", "citec", "eth-light"]


def build_suite_jobs(suite: str) -> List[Dict[str, Any]]:
    jobs: List[Dict[str, Any]] = []
    if suite == "baseline":
        for model_id, w, h, thr, fps, conf, floor_conf, t_alpha in BASELINE_MODELS:
            for case in BASELINE_CASES:
                jobs.append(
                    {
                        "run_id": f"{model_id}_{w}x{h}_t{thr}",
                        "case": case,
                        "model_id": model_id,
                        "width": w,
                        "height": h,
                        "threads": thr,
                        "target_fps": fps,
                        "conf": conf,
                        "floor_conf": floor_conf,
                        "temporal_alpha": t_alpha,
                    }
                )
    elif suite == "resolution":
        res_configs = [
            ("segformer_b0_int8", 256, 192),
            ("segformer_b0_int8", 320, 256),
            ("topformer_small_int8_qdq", 256, 192),
            ("topformer_small_int8_qdq", 320, 256),
            ("topformer_small_int8_qdq", 384, 288),
            ("seaformer_tiny_fp32", 256, 192),
            ("seaformer_tiny_fp32", 320, 256),
            ("seaformer_tiny_fp32", 384, 288),
        ]
        for model_id, w, h in res_configs:
            for case in ("tum-floor", "tum-walking", "eth-light"):
                jobs.append(
                    {
                        "run_id": f"{model_id}_{w}x{h}",
                        "case": case,
                        "model_id": model_id,
                        "width": w,
                        "height": h,
                        "threads": 2,
                        "target_fps": 10.0,
                        "conf": 0.50,
                        "floor_conf": 0.0,
                        "temporal_alpha": 0.0,
                    }
                )
    elif suite == "thresholds":
        thr_configs = [
            ("segformer_b0_int8", 256, 192, 0.50, 0.0, 0.0, "c050"),
            ("segformer_b0_int8", 256, 192, 0.65, 0.0, 0.0, "c065"),
            ("segformer_b0_int8", 256, 192, 0.50, 0.70, 0.0, "c050_f070"),
            ("topformer_small_int8_qdq", 320, 256, 0.50, 0.0, 0.0, "c050"),
            ("topformer_small_int8_qdq", 320, 256, 0.65, 0.0, 0.0, "c065"),
            ("topformer_small_int8_qdq", 320, 256, 0.50, 0.70, 0.0, "c050_f070"),
            ("topformer_small_int8_qdq", 320, 256, 0.50, 0.75, 0.20, "c050_f075_ema02"),
            ("seaformer_tiny_fp32", 320, 256, 0.50, 0.0, 0.0, "c050"),
            ("seaformer_tiny_fp32", 320, 256, 0.65, 0.0, 0.0, "c065"),
            ("seaformer_tiny_fp32", 320, 256, 0.50, 0.70, 0.0, "c050_f070"),
            ("seaformer_tiny_fp32", 320, 256, 0.50, 0.75, 0.20, "c050_f075_ema02"),
        ]
        for model_id, w, h, conf, f_conf, ema, tag in thr_configs:
            for case in ("tum-floor", "tum-walking", "eth-light"):
                jobs.append(
                    {
                        "run_id": f"{model_id}_{w}x{h}_{tag}",
                        "case": case,
                        "model_id": model_id,
                        "width": w,
                        "height": h,
                        "threads": 2,
                        "target_fps": 10.0,
                        "conf": conf,
                        "floor_conf": f_conf,
                        "temporal_alpha": ema,
                    }
                )
    elif suite == "pi4_cadence":
        pi4_configs = [
            ("segformer_b0_int8", 256, 192, 2, 3.0, 0.50, 0.0, "pi4_fps3"),
            ("segformer_b0_int8", 256, 192, 2, 5.0, 0.50, 0.0, "pi4_fps5"),
            ("topformer_small_int8_qdq", 320, 256, 1, 5.0, 0.50, 0.65, "t1_fps5_f065"),
            ("topformer_small_int8_qdq", 320, 256, 2, 5.0, 0.50, 0.65, "t2_fps5_f065"),
            ("topformer_small_int8_qdq", 320, 256, 2, 10.0, 0.50, 0.65, "t2_fps10_f065"),
            ("seaformer_tiny_fp32", 320, 256, 1, 5.0, 0.50, 0.65, "t1_fps5_f065"),
            ("seaformer_tiny_fp32", 320, 256, 2, 10.0, 0.50, 0.65, "t2_fps10_f065"),
        ]
        for model_id, w, h, thr, fps, conf, f_conf, tag in pi4_configs:
            for case in ("tum-floor", "tum-walking", "tum-turn"):
                jobs.append(
                    {
                        "run_id": f"{model_id}_{w}x{h}_{tag}",
                        "case": case,
                        "model_id": model_id,
                        "width": w,
                        "height": h,
                        "threads": thr,
                        "target_fps": fps,
                        "conf": conf,
                        "floor_conf": f_conf,
                        "temporal_alpha": 0.0,
                    }
                )
    elif suite == "tuned":
        tuned_configs = [
            ("segformer_b0_int8", 256, 192, 2, 10.0, 0.50, 0.60, "t2_fps10_f060"),
            ("topformer_small_int8_qdq", 320, 256, 2, 10.0, 0.50, 0.60, "t2_fps10_f060"),
            ("seaformer_tiny_fp32", 384, 288, 2, 10.0, 0.50, 0.60, "t2_fps10_f060"),
        ]
        for model_id, w, h, thr, fps, conf, f_conf, tag in tuned_configs:
            for case in ("tum-floor", "tum-walking", "eth-light"):
                jobs.append(
                    {
                        "run_id": f"{model_id}_{w}x{h}_{tag}",
                        "case": case,
                        "model_id": model_id,
                        "width": w,
                        "height": h,
                        "threads": thr,
                        "target_fps": fps,
                        "conf": conf,
                        "floor_conf": f_conf,
                        "temporal_alpha": 0.0,
                    }
                )
    else:
        raise ValueError(f"Suite desconocida: {suite}")
    return jobs


def run_single_job(suite: str, job: Dict[str, Any], domain: int, video: bool, skip_existing: bool) -> Dict[str, Any]:
    case = job["case"]
    run_id = job["run_id"]
    run_out = WORK_ROOT / suite / case / run_id
    results_file = run_out / "results.json"
    if skip_existing and results_file.is_file():
        print(f"[SKIP] {suite}/{case}/{run_id}", flush=True)
        return collect_run_summary(suite, job, run_out)

    if run_out.exists():
        import shutil

        shutil.rmtree(run_out)
    run_out.mkdir(parents=True, exist_ok=True)

    pre_check = wait_for_quiet_host(max_wait_s=90.0)
    monitor = HostLoadMonitor(interval_s=2.0)
    monitor.start(pre_check=pre_check)

    plane_arg = []
    if (DATASET_LAB_DIR / "planes" / f"{case}.json").is_file():
        plane_arg = ["--plane-json", f"/dataset-lab/planes/{case}.json"]

    video_arg = ["--video"] if video else []
    launch_args = [
        f"perception_model:={job['model_id']}",
        f"perception_input_width:={job['width']}",
        f"perception_input_height:={job['height']}",
        f"perception_threads:={job['threads']}",
        f"perception_target_fps:={job['target_fps']}",
        f"perception_confidence_threshold:={job['conf']}",
        f"perception_floor_confidence_threshold:={job['floor_conf']}",
        f"perception_temporal_alpha:={job['temporal_alpha']}",
    ]
    container_cmd = [
        "python3",
        "/workspace/research/multi_model_perception/container_replay.py",
        "--bag",
        f"/dataset-lab/bags/{case}",
        "--out",
        f"/workspace/.multi-model-lab/{suite}/{case}/{run_id}",
        "--run-label",
        run_id,
        "--case-name",
        case,
        "--domain",
        str(domain),
        *plane_arg,
        *video_arg,
    ]
    for la in launch_args:
        container_cmd.extend(["--launch-arg", la])

    podman_cmd = [
        "podman",
        "run",
        "--rm",
        "--name",
        f"anda-mmp-{suite}-{case}",
        "--network=none",
        "--security-opt",
        "label=disable",
        "-v",
        f"{REPO_ROOT}:/workspace:rw,z",
        "-v",
        f"{AI_LAB_ONNX}:/ai-lab-onnx:ro",
        "-v",
        f"{DATASET_LAB_DIR}:/dataset-lab:ro",
        "-v",
        f"{DATASET_LAB_SCRIPTS}:/dataset-lab-scripts:ro",
        CONTAINER_IMAGE,
        "bash",
        "-ec",
        "source /opt/ros/jazzy/setup.bash && source /workspace/install/local_setup.bash && "
        + " ".join(shlex.quote(arg) for arg in container_cmd),
    ]
    print(f"[RUN] {suite}/{case}/{run_id} (host_busy={pre_check['host_busy_pct']}%)", flush=True)
    try:
        subprocess.run(podman_cmd, check=False)
    finally:
        monitor.stop_and_write(run_out / "host_load.json")

    return collect_run_summary(suite, job, run_out)


def collect_run_summary(suite: str, job: Dict[str, Any], run_out: Path) -> Dict[str, Any]:
    run_id = job["run_id"]
    results_file = run_out / "results.json"
    dataset_file = run_out / "dataset_metrics.json"
    diag_file = run_out / run_id / "diagnosis.json"
    load_file = run_out / "host_load.json"

    summary: Dict[str, Any] = {}
    error = None
    if results_file.is_file():
        r_doc = json.loads(results_file.read_text(encoding="utf-8"))
        if r_doc.get("runs"):
            summary = r_doc["runs"][0].get("summary", {})
            error = r_doc["runs"][0].get("error")

    ds_run: Dict[str, Any] = {}
    ds_mode = None
    if dataset_file.is_file():
        d_doc = json.loads(dataset_file.read_text(encoding="utf-8"))
        ds_mode = d_doc.get("mode")
        if d_doc.get("runs"):
            ds_run = d_doc["runs"][0]

    diag: Dict[str, Any] = {}
    if diag_file.is_file():
        diag = json.loads(diag_file.read_text(encoding="utf-8"))

    load: Dict[str, Any] = {}
    if load_file.is_file():
        load = json.loads(load_file.read_text(encoding="utf-8"))

    return {
        "suite": suite,
        **job,
        "error": error,
        "eval_mode": ds_mode,
        "augmented_fps": summary.get("augmented_fps"),
        "augmented_missing_pct": summary.get("augmented_missing_pct"),
        "perception_fps": summary.get("perception_fps"),
        "inference_p95_ms": summary.get("inference_p95_ms"),
        "perception_total_p95_ms": summary.get("perception_total_p95_ms"),
        "perception_confidence_mean": summary.get("perception_confidence_mean"),
        "floor_ratio_mean": summary.get("floor_ratio_mean"),
        "tracker_p95_ms": summary.get("tracker_p95_ms"),
        "planner_p95_ms": summary.get("planner_p95_ms"),
        "render_p95_ms": summary.get("render_p95_ms"),
        "mask_capture_age_p95_ms": summary.get("mask_capture_age_p95_ms"),
        "tracking_lost_pct": summary.get("tracking_lost_pct"),
        "tracking_loss_entries": summary.get("tracking_loss_entries"),
        "inliers_mean": summary.get("inliers_mean"),
        "tracker_reprojection_p95_px": summary.get("tracker_reprojection_p95_px"),
        "planned_lines_mean": summary.get("planned_lines_mean"),
        "visible_lines_mean": summary.get("visible_lines_mean"),
        "visible_lines_pct": summary.get("visible_lines_pct"),
        "visible_toggle_pct": summary.get("visible_toggle_pct"),
        "visible_box_motion_p95_px": summary.get("visible_box_motion_p95_px"),
        "id_change_pct": ds_run.get("id_change_pct"),
        "line_drift_m_p95": ds_run.get("line_drift_m_p95"),
        "line_step_m_p95": ds_run.get("line_step_m_p95"),
        "camera_horizontal_error_m_p95": ds_run.get("camera_horizontal_error_m_p95"),
        "occluded_pixel_pct": ds_run.get("occluded_pixel_pct"),
        "depth_checked_pixels": ds_run.get("depth_checked_pixels"),
        "loss_events": ds_run.get("loss_events"),
        "recoveries": ds_run.get("recoveries"),
        "recovery_p95_s": ds_run.get("recovery_p95_s"),
        "video_frames": summary.get("video_frames"),
        "video_path": diag.get("video_path"),
        "causes_detected": ";".join(diag.get("causes_detected", [])),
        "peak_host_busy_pct": load.get("peak_host_busy_pct"),
        "mean_host_busy_pct": load.get("mean_host_busy_pct"),
        "external_containers": ";".join(load.get("external_containers_seen", [])),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--suite", required=True, choices=("baseline", "resolution", "thresholds", "pi4_cadence", "tuned"))
    parser.add_argument("--domain", type=int, default=93)
    parser.add_argument("--video", action="store_true")
    parser.add_argument("--skip-existing", action="store_true")
    parser.add_argument("--filter-case", default="")
    parser.add_argument("--filter-model", default="")
    args = parser.parse_args()

    jobs = build_suite_jobs(args.suite)
    if args.filter_case:
        jobs = [j for j in jobs if j["case"] == args.filter_case]
    if args.filter_model:
        jobs = [j for j in jobs if j["model_id"] == args.filter_model]

    rows: List[Dict[str, Any]] = []
    for idx, job in enumerate(jobs, start=1):
        print(f"=== Job {idx}/{len(jobs)} ===", flush=True)
        row = run_single_job(args.suite, job, args.domain, args.video, args.skip_existing)
        rows.append(row)
        print(
            f"  -> status={'ERR' if row['error'] else 'OK'} "
            f"aug_fps={row['augmented_fps']} inf_p95={row['inference_p95_ms']}ms "
            f"floor={row['floor_ratio_mean']} vis%={row['visible_lines_pct']} "
            f"lost%={row['tracking_lost_pct']} occl%={row['occluded_pixel_pct']} "
            f"drift={row['line_drift_m_p95']}",
            flush=True,
        )

    OUT_ROOT.mkdir(parents=True, exist_ok=True)
    json_path = OUT_ROOT / f"{args.suite}_summary.json"
    csv_path = OUT_ROOT / f"{args.suite}_summary.csv"
    json_path.write_text(json.dumps({"suite": args.suite, "runs": rows}, indent=2) + "\n", encoding="utf-8")
    if rows:
        fields = list(rows[0].keys())
        with csv_path.open("w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=fields, lineterminator="\n")
            writer.writeheader()
            writer.writerows(rows)
    print(f"Resumen escrito en {json_path} y {csv_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

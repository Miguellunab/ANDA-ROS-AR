#!/usr/bin/env python3
"""Micro-benchmark aislado CPU para los 5 modelos de ANDA (resolución × hilos)."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
import resource
import subprocess
import sys
import tempfile
from typing import Any, Dict, List, Tuple

THIS_DIR = Path(__file__).resolve().parent
REPO_ROOT = THIS_DIR.parents[1]
AI_LAB_ONNX = Path("/home/miguel/Documentos/anda-ai-lab/research/ai_lab/onnx")
DATASET_LAB_DIR = Path("/home/miguel/Documentos/anda-dataset-lab/.dataset-lab")
CONTAINER_IMAGE = "localhost/anda-ros-ar:jazzy-portability"


def _extract_sample_frames(bag_dir: Path, out_dir: Path, count: int = 4) -> List[Path]:
    import cv2
    import numpy as np
    import rosbag2_py
    from cv_bridge import CvBridge
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Image

    out_dir.mkdir(parents=True, exist_ok=True)
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag_dir)), rosbag2_py.ConverterOptions())
    reader.set_filter(rosbag2_py.StorageFilter(topics=["/camera/image_raw"]))
    bridge = CvBridge()
    all_imgs: List[np.ndarray] = []
    while reader.has_next():
        _, data, _ = reader.read_next()
        msg = deserialize_message(data, Image)
        all_imgs.append(bridge.imgmsg_to_cv2(msg, desired_encoding="rgb8"))
    if not all_imgs:
        raise RuntimeError(f"No se encontraron imágenes en {bag_dir}")
    indices = np.linspace(0, len(all_imgs) - 1, num=min(count, len(all_imgs)), dtype=int)
    paths: List[Path] = []
    for idx in indices:
        p = out_dir / f"{bag_dir.name}_{int(idx):03d}.png"
        cv2.imwrite(str(p), cv2.cvtColor(all_imgs[int(idx)], cv2.COLOR_RGB2BGR))
        paths.append(p)
    return paths


def _run_single_worker(args: argparse.Namespace) -> None:
    import cv2
    import numpy as np

    src_perc = REPO_ROOT / "src" / "anda_ar_perception"
    if str(src_perc) not in sys.path:
        sys.path.insert(0, str(src_perc))

    from anda_ar_perception.model_registry import resolve_perception_config
    from anda_ar_perception.segmenter import OnnxSemanticSegmenter

    frame_paths = sorted(Path(args.frames_dir).glob("*.png"))
    frames = [cv2.cvtColor(cv2.imread(str(p)), cv2.COLOR_BGR2RGB) for p in frame_paths]
    if not frames:
        raise RuntimeError(f"Sin fotogramas en {args.frames_dir}")

    cfg = resolve_perception_config(
        model_id=args.model_id,
        models_dir=args.models_dir,
        input_width=args.width,
        input_height=args.height,
        intra_op_threads=args.threads,
        confidence_threshold=0.50,
    )
    seg = OnnxSemanticSegmenter(config=cfg)

    for w_idx in range(args.warmup):
        seg.segment(frames[w_idx % len(frames)])

    pre_ms, inf_ms, post_ms, tot_ms = [], [], [], []
    floor_ratios, mean_confs = [], []
    for r_idx in range(args.runs):
        res = seg.segment(frames[r_idx % len(frames)])
        pre_ms.append(res.preprocess_ms)
        inf_ms.append(res.inference_ms)
        post_ms.append(res.postprocess_ms)
        tot_ms.append(res.total_ms)
        floor_ratios.append(res.class_ratios["floor"])
        mean_confs.append(res.mean_confidence)

    rss_mb = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024.0
    p50_tot = float(np.percentile(tot_ms, 50))
    p95_tot = float(np.percentile(tot_ms, 95))
    out = {
        "model_id": args.model_id,
        "architecture": cfg.spec.architecture,
        "precision": cfg.spec.precision,
        "normalization": cfg.preprocess.normalization,
        "model_file": cfg.model_path.name,
        "size_mb": round(cfg.model_path.stat().st_size / (1024.0 * 1024.0), 3),
        "input_width": args.width,
        "input_height": args.height,
        "threads": args.threads,
        "runs": args.runs,
        "preprocess_p50_ms": round(float(np.percentile(pre_ms, 50)), 3),
        "inference_p50_ms": round(float(np.percentile(inf_ms, 50)), 3),
        "inference_p95_ms": round(float(np.percentile(inf_ms, 95)), 3),
        "postprocess_p50_ms": round(float(np.percentile(post_ms, 50)), 3),
        "total_p50_ms": round(p50_tot, 3),
        "total_p95_ms": round(p95_tot, 3),
        "fps_p50": round(1000.0 / p50_tot, 2) if p50_tot > 0 else 0.0,
        "rss_peak_mb": round(rss_mb, 2),
        "sample_floor_ratio_mean": round(float(np.mean(floor_ratios)), 4),
        "sample_confidence_mean": round(float(np.mean(mean_confs)), 4),
    }
    print(json.dumps(out))


def _run_suite_inside_container(args: argparse.Namespace) -> None:
    src_perc = REPO_ROOT / "src" / "anda_ar_perception"
    if str(src_perc) not in sys.path:
        sys.path.insert(0, str(src_perc))

    from anda_ar_perception.model_registry import BUILTIN_MODEL_SPECS

    models_dir = Path(args.models_dir)
    bags_dir = Path(args.bags_dir)
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    with tempfile.TemporaryDirectory(prefix="anda_mmp_frames_") as tmp:
        frames_dir = Path(tmp)
        _extract_sample_frames(bags_dir / "tum-floor", frames_dir, count=3)
        _extract_sample_frames(bags_dir / "tum-walking", frames_dir, count=3)

        matrix: List[Tuple[str, int, int, int]] = []
        for model_id, spec in BUILTIN_MODEL_SPECS.items():
            resolutions = (
                ((256, 192), (320, 256))
                if spec.dynamic_input
                else spec.supported_resolutions
            )
            for w, h in resolutions:
                for threads in (1, 2, 4):
                    matrix.append((model_id, w, h, threads))

        rows: List[Dict[str, Any]] = []
        total_jobs = len(matrix)
        for idx, (model_id, w, h, threads) in enumerate(matrix, start=1):
            n_runs = 15 if "segformer" in model_id and "fp32" in model_id else 25
            cmd = [
                sys.executable,
                str(Path(__file__).resolve()),
                "--single-worker",
                "--model-id",
                model_id,
                "--width",
                str(w),
                "--height",
                str(h),
                "--threads",
                str(threads),
                "--warmup",
                "3",
                "--runs",
                str(n_runs),
                "--models-dir",
                str(models_dir),
                "--frames-dir",
                str(frames_dir),
            ]
            res = subprocess.run(cmd, capture_output=True, text=True, check=True)
            row = json.loads(res.stdout.strip().splitlines()[-1])
            rows.append(row)
            print(
                f"[{idx:02d}/{total_jobs}] {model_id:24s} {w}x{h} t={threads} -> "
                f"p50={row['total_p50_ms']:6.1f}ms ({row['fps_p50']:6.2f} FPS) "
                f"RSS={row['rss_peak_mb']:5.1f}MiB floor={row['sample_floor_ratio_mean']:.3f}",
                flush=True,
            )

    (out_dir / "micro_benchmark.json").write_text(
        json.dumps({"results": rows}, indent=2) + "\n", encoding="utf-8"
    )
    fields = list(rows[0].keys())
    with (out_dir / "micro_benchmark.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fields, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--inside-container", action="store_true")
    parser.add_argument("--single-worker", action="store_true")
    parser.add_argument("--model-id", default="")
    parser.add_argument("--width", type=int, default=256)
    parser.add_argument("--height", type=int, default=192)
    parser.add_argument("--threads", type=int, default=2)
    parser.add_argument("--warmup", type=int, default=3)
    parser.add_argument("--runs", type=int, default=20)
    parser.add_argument("--models-dir", default="/ai-lab-onnx")
    parser.add_argument("--bags-dir", default="/dataset-lab/bags")
    parser.add_argument("--frames-dir", default="")
    parser.add_argument(
        "--out-dir",
        default=str(THIS_DIR / "outputs"),
    )
    args = parser.parse_args()

    if args.single_worker:
        _run_single_worker(args)
        return 0
    if args.inside_container:
        _run_suite_inside_container(args)
        return 0

    from host_guard import HostLoadMonitor, wait_for_quiet_host

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    pre_check = wait_for_quiet_host(max_wait_s=90.0)
    monitor = HostLoadMonitor(interval_s=2.0)
    monitor.start(pre_check=pre_check)
    container_name = "anda-mmp-microbench"
    try:
        cmd = [
            "podman",
            "run",
            "--rm",
            "--name",
            container_name,
            "--network=none",
            "--security-opt",
            "label=disable",
            "-v",
            f"{REPO_ROOT}:/workspace:rw,z",
            "-v",
            f"{AI_LAB_ONNX}:/ai-lab-onnx:ro",
            "-v",
            f"{DATASET_LAB_DIR}:/dataset-lab:ro",
            CONTAINER_IMAGE,
            "bash",
            "-ec",
            "source /opt/ros/jazzy/setup.bash && source /workspace/install/local_setup.bash && "
            "python3 /workspace/research/multi_model_perception/micro_benchmark.py "
            "--inside-container --models-dir /ai-lab-onnx --bags-dir /dataset-lab/bags "
            "--out-dir /workspace/research/multi_model_perception/outputs",
        ]
        subprocess.run(cmd, check=True)
    finally:
        monitor.stop_and_write(out_dir / "micro_benchmark_host_load.json")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

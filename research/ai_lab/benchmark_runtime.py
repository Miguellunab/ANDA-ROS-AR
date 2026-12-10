#!/usr/bin/env python3
"""Benchmark aislado de latencia, FPS y memoria RAM en localhost/anda-ros-ar:jazzy."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
import resource
import statistics
import subprocess
import sys
import time
from typing import Dict, List

import cv2
import numpy as np
import onnxruntime as ort
import psutil

LAB_ROOT = Path(__file__).resolve().parent
REPO_ROOT = LAB_ROOT.parents[1]
PERCEPTION_ROOT = REPO_ROOT / "src" / "anda_ar_perception"
for p in (str(LAB_ROOT), str(PERCEPTION_ROOT)):
    if p not in sys.path:
        sys.path.insert(0, p)

from anda_ar_perception.segmenter import aggregate_logits_to_superclass_probs, probs_to_mask  # noqa: E402
from dataset_mappings import build_reduced_superclass_matrix  # noqa: E402
from evaluate_models import discover_eval_candidates, preprocess_rgb, probs_to_mask_k  # noqa: E402
from models_registry import MODELS_CATALOG, ONNX_DIR, OUTPUTS_DIR  # noqa: E402


def read_cpu_mhz() -> float | None:
    try:
        vals = []
        for line in Path("/proc/cpuinfo").read_text(encoding="utf-8").splitlines():
            if line.lower().startswith("cpu mhz"):
                vals.append(float(line.split(":", 1)[1].strip()))
        return round(sum(vals) / len(vals), 1) if vals else None
    except Exception:
        return None


def wait_for_quiet_cpu(max_wait_s: float = 60.0) -> dict:
    """Evita ejecutar benchmarks de latencia si el procesador está saturado externamente."""
    start = time.monotonic()
    while True:
        load1, load5, load15 = psutil.getloadavg()
        busy = []
        for proc in psutil.process_iter(["pid", "name", "cpu_percent"]):
            try:
                pcpu = proc.cpu_percent(interval=0.0)
                _ = pcpu
            except Exception:
                pass
        time.sleep(0.3)
        for proc in psutil.process_iter(["pid", "name"]):
            try:
                pct = proc.cpu_percent(interval=None)
                if pct > 75.0 and proc.pid != psutil.Process().pid:
                    busy.append({"pid": proc.pid, "name": proc.info["name"], "cpu_pct": round(pct, 1)})
            except Exception:
                pass
        if (load1 <= 3.5 and not busy) or (time.monotonic() - start) >= max_wait_s:
            return {
                "loadavg_1m": round(load1, 2),
                "loadavg_5m": round(load5, 2),
                "loadavg_15m": round(load15, 2),
                "cpu_mhz_avg": read_cpu_mhz(),
                "busy_external_procs": busy,
                "waited_s": round(time.monotonic() - start, 2),
            }
        print(f"[WAIT] CPU ocupada (load1={load1:.2f}, busy={busy}), esperando 4s...", flush=True)
        time.sleep(4.0)


def discover_benchmark_targets() -> List[dict]:
    targets = discover_eval_candidates()
    # Añadir variantes de cirugía de cabeza (k5, k3) para medir ahorro real de cómputo
    for model_name in ("efficientvit_b1", "topformer_small"):
        info = MODELS_CATALOG[model_name]
        for w, h in ((256, 192), (320, 256)):
            for k_cls in (5, 3):
                for var, suffix in (("fp32", "fp32"), ("int8_qdq", "int8_qdq")):
                    p = ONNX_DIR / f"{model_name}_{w}x{h}_k{k_cls}_{suffix}.onnx"
                    if p.is_file():
                        targets.append(
                            {
                                "model": model_name,
                                "variant": f"{var}_k{k_cls}",
                                "width": w,
                                "height": h,
                                "onnx": p,
                                "mean": info["mean"],
                                "std": info["std"],
                                "num_classes": k_cls,
                            }
                        )
    # SegFormer-B0 cabeza reducida
    sf_info = MODELS_CATALOG["segformer_b0"]
    for w, h in ((256, 192), (320, 256)):
        for k_cls in (5, 3):
            for var, suffix in (("fp32", "fp32"), ("int8_dyn", "int8_dyn")):
                p = ONNX_DIR / f"segformer_b0_k{k_cls}_{suffix}.onnx"
                if p.is_file():
                    targets.append(
                        {
                            "model": "segformer_b0",
                            "variant": f"{var}_k{k_cls}",
                            "width": w,
                            "height": h,
                            "onnx": p,
                            "mean": sf_info["mean"],
                            "std": sf_info["std"],
                            "num_classes": k_cls,
                        }
                    )
    for t in targets:
        t.setdefault("num_classes", 150)
    return targets


def run_worker(args) -> dict:
    cv2.setNumThreads(1)
    proc = psutil.Process()
    rss_idle_mb = proc.memory_info().rss / (1024.0 * 1024.0)

    opts = ort.SessionOptions()
    opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
    opts.enable_mem_pattern = True
    opts.enable_cpu_mem_arena = True
    opts.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
    opts.intra_op_num_threads = int(args.threads)
    opts.inter_op_num_threads = 1
    opts.add_session_config_entry("session.intra_op.allow_spinning", "0")
    opts.add_session_config_entry("session.inter_op.allow_spinning", "0")

    t_load0 = time.perf_counter()
    sess = ort.InferenceSession(args.onnx, sess_options=opts, providers=["CPUExecutionProvider"])
    load_ms = (time.perf_counter() - t_load0) * 1000.0
    in_name = sess.get_inputs()[0].name
    out_name = sess.get_outputs()[0].name
    rss_loaded_mb = proc.memory_info().rss / (1024.0 * 1024.0)

    manifest = json.loads((OUTPUTS_DIR / "dataset_manifest.json").read_text(encoding="utf-8"))
    frames = []
    for e in manifest["eval_samples"][:6]:
        bgr = cv2.imread(str(LAB_ROOT / e["rel_image"]))
        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        frames.append(cv2.resize(rgb, (640, 480), interpolation=cv2.INTER_LINEAR))

    mean = tuple(json.loads(args.mean))
    std = tuple(json.loads(args.std))
    w, h = int(args.width), int(args.height)
    num_classes = int(args.num_classes)
    eye5 = np.eye(5, dtype=np.float32)

    def run_once(frame_rgb: np.ndarray) -> tuple[float, float, float, float]:
        t0 = time.perf_counter()
        tensor = preprocess_rgb(frame_rgb, w, h, mean, std)
        t1 = time.perf_counter()
        logits = sess.run([out_name], {in_name: tensor})[0]
        t2 = time.perf_counter()
        if num_classes == 150:
            probs = aggregate_logits_to_superclass_probs(logits)
            _mask, _ = probs_to_mask(probs, (640, 480), 0.50)
        else:
            # Postproceso equivalente directo sobre K clases (sin matriz de 150 clases)
            l2d = np.asarray(logits[0], dtype=np.float32).reshape(num_classes, -1)
            shifted = l2d - np.max(l2d, axis=0, keepdims=True)
            np.exp(shifted, out=shifted)
            shifted /= np.sum(shifted, axis=0, keepdims=True)
            probs = shifted.reshape(num_classes, logits.shape[2], logits.shape[3])
            _mask, _ = probs_to_mask_k(probs, (640, 480), 0.50)
        _ = eye5
        t3 = time.perf_counter()
        return (
            (t1 - t0) * 1000.0,
            (t2 - t1) * 1000.0,
            (t3 - t2) * 1000.0,
            (t3 - t0) * 1000.0,
        )

    for i in range(args.warmup):
        run_once(frames[i % len(frames)])

    pre_list, inf_list, post_list, tot_list = [], [], [], []
    for i in range(args.iters):
        p, inf, post, tot = run_once(frames[i % len(frames)])
        pre_list.append(p)
        inf_list.append(inf)
        post_list.append(post)
        tot_list.append(tot)

    rss_peak_mb = max(
        proc.memory_info().rss / (1024.0 * 1024.0),
        resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024.0,
    )

    def p95(vals: List[float]) -> float:
        s = sorted(vals)
        idx = min(len(s) - 1, max(0, int(0.95 * len(s) + 0.999) - 1))
        return s[idx]

    tot_p50 = statistics.median(tot_list)
    return {
        "model": args.model,
        "variant": args.variant,
        "resolution": f"{w}x{h}",
        "width": w,
        "height": h,
        "num_classes": num_classes,
        "threads": args.threads,
        "onnx_file": Path(args.onnx).name,
        "model_size_mb": round(Path(args.onnx).stat().st_size / (1024.0 * 1024.0), 3),
        "load_ms": round(load_ms, 2),
        "preprocess_p50_ms": round(statistics.median(pre_list), 2),
        "inference_p50_ms": round(statistics.median(inf_list), 2),
        "inference_mean_ms": round(statistics.mean(inf_list), 2),
        "inference_p95_ms": round(p95(inf_list), 2),
        "postprocess_p50_ms": round(statistics.median(post_list), 2),
        "total_p50_ms": round(tot_p50, 2),
        "total_p95_ms": round(p95(tot_list), 2),
        "fps_p50": round(1000.0 / tot_p50, 2) if tot_p50 > 0 else 0.0,
        "rss_idle_mb": round(rss_idle_mb, 2),
        "rss_loaded_mb": round(rss_loaded_mb, 2),
        "rss_peak_mb": round(rss_peak_mb, 2),
        "rss_delta_mb": round(rss_peak_mb - rss_idle_mb, 2),
    }


def write_summary_csv(rows: List[dict], path: Path) -> None:
    fields = [
        "model", "variant", "resolution", "num_classes", "model_size_mb",
        "preprocess_p50_ms", "inference_p50_ms", "inference_p95_ms", "postprocess_p50_ms",
        "total_p50_ms", "total_p95_ms", "fps_p50", "rss_peak_mb", "rss_delta_mb",
    ]
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for r in rows:
            w.writerow({k: r[k] for k in fields})


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--worker", action="store_true")
    parser.add_argument("--onnx", default="")
    parser.add_argument("--model", default="")
    parser.add_argument("--variant", default="")
    parser.add_argument("--width", type=int, default=256)
    parser.add_argument("--height", type=int, default=192)
    parser.add_argument("--mean", default="[0.485,0.456,0.406]")
    parser.add_argument("--std", default="[0.229,0.224,0.225]")
    parser.add_argument("--num-classes", type=int, default=150)
    parser.add_argument("--threads", type=int, default=2)
    parser.add_argument("--warmup", type=int, default=5)
    parser.add_argument("--iters", type=int, default=25)
    args = parser.parse_args()

    if args.worker:
        res = run_worker(args)
        print(json.dumps(res))
        return 0

    cpu_before = wait_for_quiet_cpu(max_wait_s=60.0)
    targets = discover_benchmark_targets()
    print(f"[BENCH] Targets={len(targets)} | threads={args.threads} | load1={cpu_before['loadavg_1m']} | mhz={cpu_before['cpu_mhz_avg']}", flush=True)

    rows = []
    for idx, t in enumerate(targets, 1):
        cmd = [
            sys.executable,
            str(Path(__file__).resolve()),
            "--worker",
            "--onnx", str(t["onnx"]),
            "--model", t["model"],
            "--variant", t["variant"],
            "--width", str(t["width"]),
            "--height", str(t["height"]),
            "--mean", json.dumps(list(t["mean"])),
            "--std", json.dumps(list(t["std"])),
            "--num-classes", str(t["num_classes"]),
            "--threads", str(args.threads),
            "--warmup", str(args.warmup),
            "--iters", str(args.iters),
        ]
        out = subprocess.check_output(cmd, text=True).strip().splitlines()[-1]
        row = json.loads(out)
        rows.append(row)
        print(
            f"[{idx:02d}/{len(targets):02d}] {row['model']:16s} {row['variant']:15s} {row['resolution']:8s} | "
            f"inf={row['inference_p50_ms']:6.1f}ms | post={row['postprocess_p50_ms']:4.1f}ms | "
            f"tot={row['total_p50_ms']:6.1f}ms ({row['fps_p50']:5.2f} FPS) | rss={row['rss_peak_mb']:5.1f}MiB",
            flush=True,
        )

    cpu_after = {
        "loadavg_1m": round(psutil.getloadavg()[0], 2),
        "cpu_mhz_avg": read_cpu_mhz(),
    }
    out_json = OUTPUTS_DIR / "benchmark_results.json"
    out_csv = OUTPUTS_DIR / "benchmark_summary.csv"
    out_json.write_text(
        json.dumps(
            {
                "runtime": "localhost/anda-ros-ar:jazzy",
                "onnxruntime": ort.__version__,
                "threads": args.threads,
                "warmup": args.warmup,
                "iters": args.iters,
                "cpu_before": cpu_before,
                "cpu_after": cpu_after,
                "results": rows,
            },
            indent=2,
        ),
        encoding="utf-8",
    )
    write_summary_csv(rows, out_csv)
    print(f"[OK] Guardado {out_json} y {out_csv}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

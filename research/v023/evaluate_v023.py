#!/usr/bin/env python3
"""Evaluador iterativo y generador de comparativas V0.2.2 vs V0.2.3 sobre escenas reales."""

import argparse
import ast
import csv
import json
import os
from pathlib import Path
import shutil
import statistics
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))


def run_host(args):
    from optimization_lab.host import execute, ros

    matrix_rel = Path(args.matrix).resolve().relative_to(ROOT)
    cmd = ["python3", "research/v023/evaluate_v023.py", "--in-container",
           "--campaign", args.campaign,
           "--cases", *args.cases,
           "--configs", *args.configs,
           "--matrix", str(matrix_rel),
           "--control", args.control]
    if args.skip_v022:
        cmd.append("--skip-v022")
    if args.no_video:
        cmd.append("--no-video")
    ref_dir = ROOT / ".optimization-lab" / "reference-3ef3cb1"
    mount_dir = ref_dir.resolve() if (not args.skip_v022 and ref_dir.is_dir()) else None
    execute(ros(cmd, mount=mount_dir))

    if not args.no_video:
        # Transcodificar vídeos comparativos a H.264 (libopenh264 o mpeg4) con ffmpeg en el host
        camp_dir = ROOT / ".v023-lab" / args.campaign
        for mp4_raw in sorted(camp_dir.glob("*/*/comparison_raw.mp4")):
            mp4_out = mp4_raw.with_name("comparison.mp4")
            try:
                subprocess.run(
                    [
                        "ffmpeg", "-y", "-nostdin", "-hide_banner", "-loglevel", "error",
                        "-i", str(mp4_raw),
                        "-c:v", "libopenh264", "-b:v", "2500k", "-pix_fmt", "yuv420p",
                        str(mp4_out),
                    ],
                    check=True,
                )
            except subprocess.CalledProcessError:
                subprocess.run(
                    [
                        "ffmpeg", "-y", "-nostdin", "-hide_banner", "-loglevel", "error",
                        "-i", str(mp4_raw),
                        "-c:v", "mpeg4", "-q:v", "4", "-pix_fmt", "yuv420p",
                        str(mp4_out),
                    ],
                    check=True,
                )
            mp4_raw.unlink()


def _extra_v02_stats(frames_csv: Path) -> dict:
    vis_counts = []
    lengths = []
    reproj = []
    trajs = set()
    with frames_csv.open(newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            vc_raw = row.get("v02_visible_lines")
            if vc_raw not in (None, "", "None"):
                vc = float(vc_raw)
                vis_counts.append(vc)
                len_raw = row.get("v02_avg_length_m")
                if vc > 0 and len_raw not in (None, "", "None"):
                    lengths.append(float(len_raw))
            if row.get("v02_tracking_valid") == "True":
                err_raw = row.get("v02_reproj_err_px")
                if err_raw not in (None, "", "None"):
                    reproj.append(float(err_raw))
            tr_raw = row.get("v02_trajectory_id")
            if tr_raw not in (None, "", "None"):
                trajs.add(tr_raw)
    return {
        "mean_visible_lines": round(statistics.mean(vis_counts), 2) if vis_counts else 0.0,
        "mean_length_m": round(statistics.mean(lengths), 3) if lengths else 0.0,
        "mean_reproj_err_px": round(statistics.mean(reproj), 2) if reproj else None,
        "trajectory_switches": max(0, len(trajs) - 1) if trajs else 0,
    }


def _render_comparison(evidence, left_dir: Path, left_label: str, right_dir: Path, right_label: str,
                       left_details: list, right_details: list, out_dir: Path) -> None:
    import cv2
    import numpy as np
    from cv_bridge import CvBridge
    from optimization_lab.common import NS
    from optimization_lab.evidence import frames
    from optimization_lab.media import panel, select_issue_frames
    from replay_lab.metrics import stamp_ns

    out_dir.mkdir(parents=True, exist_ok=True)
    bridge = CvBridge()
    fps = NS / statistics.median([b - a for a, b in zip(evidence.stamps, evidence.stamps[1:])]) if len(evidence.stamps) > 1 else 10.0

    left_meta = {row["stamp_ns"]: row for row in left_details}
    right_meta = {row["stamp_ns"]: row for row in right_details}
    selected = select_issue_frames(left_details, right_details)
    # Asegurar también 4 muestras espaciadas uniformemente en el clip
    n_stamps = len(evidence.stamps)
    for frac in (0.15, 0.40, 0.65, 0.85):
        idx = min(n_stamps - 1, max(0, int(round(frac * (n_stamps - 1)))))
        selected.add(evidence.stamps[idx])

    writer = None
    try:
        for msg in frames(evidence.bag):
            s = stamp_ns(msg)
            raw = bridge.imgmsg_to_cv2(msg, "bgr8")
            t_s = evidence.seconds(s)

            p_left = left_dir / "augmented_frames" / f"{s}.jpg"
            img_l = cv2.imread(str(p_left)) if p_left.is_file() else None
            row_l = left_meta.get(s, {})
            st_l = f"{row_l.get('status') or '-'} ({row_l.get('visible') or 0})"
            if img_l is None:
                img_l = np.zeros_like(raw)
                st_l = "SIN SALIDA"

            p_right = right_dir / "augmented_frames" / f"{s}.jpg"
            img_r = cv2.imread(str(p_right)) if p_right.is_file() else None
            row_r = right_meta.get(s, {})
            st_r = f"{row_r.get('status') or '-'} ({row_r.get('visible') or 0})"
            if img_r is None:
                img_r = np.zeros_like(raw)
                st_r = "SIN SALIDA"

            combined = np.concatenate([
                panel(raw, f"RGB | {t_s:.2f}s"),
                panel(img_l, f"{left_label} | {st_l}"),
                panel(img_r, f"{right_label} | {st_r}"),
            ], axis=1)

            if writer is None:
                h, w = combined.shape[:2]
                writer = cv2.VideoWriter(
                    str(out_dir / "comparison_raw.mp4"),
                    cv2.VideoWriter_fourcc(*"mp4v"),
                    fps,
                    (w, h),
                )
            writer.write(combined)
            if s in selected:
                cv2.imwrite(str(out_dir / f"frame-{t_s:06.2f}s.png"), combined)
    finally:
        if writer is not None:
            writer.release()


def run_container(args):
    import rosbag2_py  # noqa: F401
    from optimization_lab.common import CASES, read_json, write_json
    from optimization_lab.config import resolve
    from optimization_lab.evidence import Evidence, assess
    from optimization_lab.runner import run_variant

    lab_dir = ROOT / ".v023-lab"
    v022_cache = lab_dir / "v022"
    camp_dir = lab_dir / args.campaign
    camp_dir.mkdir(parents=True, exist_ok=True)
    matrix = read_json(Path(args.matrix))

    ref_overlay = ROOT / ".optimization-lab" / "reference-3ef3cb1"
    rows_out = []

    for case_name in args.cases:
        case_dir = CASES / case_name
        case_meta = read_json(case_dir / "case.json")
        split = case_meta["split"]
        evidence = Evidence(case_dir)
        print(f"\n=== Caso: {case_name} (split={split}, control={args.control}) ===", flush=True)

        # 1. Ejecutar o reutilizar V0.2.2 (3ef3cb1) en modo normal
        v022_dir = v022_cache / case_name
        if not args.skip_v022 and not (v022_dir / "metrics.json").is_file():
            if v022_dir.exists():
                shutil.rmtree(v022_dir)
            base_cfg = resolve(matrix, "baseline")
            req_ref = {
                "reference": True,
                "media": True,
                "requested_load": "shared",
                "split": split,
            }
            # Montar /opt/anda-reference solo si es necesario vía launch_command -> usar subprocess dentro o symlink?
            # run_variant usa /opt/anda-reference si reference=True; comprobemos si existe /opt/anda-reference
            if Path("/opt/anda-reference/install/local_setup.bash").is_file():
                _, metrics_22, _ = run_variant(v022_dir, evidence, base_cfg, "normal", req_ref)
            else:
                metrics_22 = None
        if (v022_dir / "metrics.json").is_file():
            metrics_22 = read_json(v022_dir / "metrics.json")
            from optimization_lab.evidence import assess as _assess
            # Releer diagnostic_frames.csv para etiquetas en vídeo
            with (v022_dir / "diagnostic_frames.csv").open(newline="", encoding="utf-8") as f:
                details_22 = []
                for row in csv.DictReader(f):
                    row["stamp_ns"] = int(row["stamp_ns"])
                    row["time_s"] = float(row["time_s"])
                    row["visible"] = int(row["visible"]) if row["visible"] not in ("", "None") else None
                    row["augmented"] = row["augmented"] == "True"
                    row["flags"] = ast.literal_eval(row["flags"]) if row.get("flags", "").startswith("[") else []
                    row["annotations"] = []
                    details_22.append(row)
            rows_out.append({
                "case": case_name, "split": split, "control": "normal", "config": "V0.2.2",
                **{k: metrics_22.get(k) for k in (
                    "visible_lines_pct", "visible_toggle_pct", "tracking_lost_pct",
                    "line_drift_m_p95", "occluded_pixel_pct", "obstacle_overlay_pct",
                    "negative_line_pct", "augmented_fps", "augmented_latency_p95_ms", "floor_iou_pct"
                )},
                **_extra_v02_stats(v022_dir / "frames.csv"),
            })
        else:
            details_22 = None

        # 2. Ejecutar candidatos V0.2.3
        for cfg_name in args.configs:
            cfg = resolve(matrix, cfg_name)
            cand_dir = camp_dir / case_name / cfg_name
            if cand_dir.exists():
                shutil.rmtree(cand_dir)
            req_cand = {
                "reference": False,
                "media": not args.no_video,
                "requested_load": "shared",
                "split": split,
            }
            details_23, metrics_23, _ = run_variant(cand_dir, evidence, cfg, args.control, req_cand)
            extra = _extra_v02_stats(cand_dir / "frames.csv")
            rec = {
                "case": case_name, "split": split, "control": args.control, "config": cfg_name,
                **{k: metrics_23.get(k) for k in (
                    "visible_lines_pct", "visible_toggle_pct", "tracking_lost_pct",
                    "line_drift_m_p95", "occluded_pixel_pct", "obstacle_overlay_pct",
                    "negative_line_pct", "augmented_fps", "augmented_latency_p95_ms", "floor_iou_pct"
                )},
                **extra,
            }
            rows_out.append(rec)
            print(
                f"  [{cfg_name}] Vis={rec['visible_lines_pct']}% | MeanVis={rec['mean_visible_lines']} | "
                f"Toggle={rec['visible_toggle_pct']}% | LOST={rec['tracking_lost_pct']}% | "
                f"Drift={rec['line_drift_m_p95']} | Occl={rec['occluded_pixel_pct']} | "
                f"FPS={rec['augmented_fps']}",
                flush=True,
            )
            if not args.no_video and details_22 is not None and (v022_dir / "augmented_frames").is_dir():
                _render_comparison(
                    evidence,
                    v022_dir, "ANDA V0.2.2",
                    cand_dir, f"V0.2.3 ({cfg_name})",
                    details_22, details_23,
                    cand_dir,
                )

    write_json(camp_dir / "summary.json", {"campaign": args.campaign, "rows": rows_out})
    if rows_out:
        keys = list(rows_out[0].keys())
        with (camp_dir / "summary.csv").open("w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=keys)
            w.writeheader()
            w.writerows(rows_out)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--in-container", action="store_true")
    parser.add_argument("--campaign", required=True)
    parser.add_argument("--cases", nargs="+", required=True)
    parser.add_argument("--configs", nargs="+", default=["segformer_safety"])
    parser.add_argument("--matrix", type=Path, default=ROOT / "research/v023/matrix_v023.json")
    parser.add_argument("--control", default="normal")
    parser.add_argument("--skip-v022", action="store_true")
    parser.add_argument("--no-video", action="store_true")
    args = parser.parse_args()
    if args.in_container:
        run_container(args)
    else:
        run_host(args)


if __name__ == "__main__":
    main()

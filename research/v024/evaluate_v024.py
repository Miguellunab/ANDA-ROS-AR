#!/usr/bin/env python3
"""Evaluador comparativo V0.2.3 vs V0.2.4 a velocidad real (1x y 0.5x) sobre escenas representativas."""

import argparse
import ast
import csv
from pathlib import Path
import shutil
import statistics
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))

DEFAULT_CASES = [
    "riverside-path",
    "zurich-alley",
    "metro-light",
    "tum-turn",
    "citec-lobby",
    "water-only",
    "rock-face",
]
DEFAULT_SLOW_CASES = ["riverside-path", "zurich-alley", "metro-light", "tum-turn"]
DEFAULT_V023_DIR = Path("/home/miguel/Documentos/anda-v0.2.3/.v023-lab/final")
DEFAULT_EXPORT_DIR = Path("/home/miguel/Documentos/ANDA-V024-Comparativas")
CRITICAL_TIMES_S = {
    "riverside-path": (1.80, 4.80),
    "zurich-alley": (2.20,),
    "metro-light": (1.50, 3.00),
    "tum-turn": (2.80, 9.21),
    "citec-lobby": (1.50, 2.10),
    "water-only": (2.70,),
}


def _transcode_h264(mp4_raw: Path, mp4_out: Path) -> None:
    try:
        subprocess.run(
            [
                "ffmpeg", "-y", "-nostdin", "-hide_banner", "-loglevel", "error",
                "-i", str(mp4_raw),
                "-r", "30",
                "-c:v", "libopenh264", "-b:v", "2800k", "-pix_fmt", "yuv420p",
                str(mp4_out),
            ],
            check=True,
        )
    except subprocess.CalledProcessError:
        subprocess.run(
            [
                "ffmpeg", "-y", "-nostdin", "-hide_banner", "-loglevel", "error",
                "-i", str(mp4_raw),
                "-r", "30",
                "-c:v", "mpeg4", "-q:v", "4", "-pix_fmt", "yuv420p",
                str(mp4_out),
            ],
            check=True,
        )
    mp4_raw.unlink()


def _export_deliverables(camp_dir: Path, export_dir: Path, config_name: str, summary_rows: list) -> None:
    dir_1x = export_dir / "1x"
    dir_05x = export_dir / "0.5x"
    dir_frames = export_dir / "frames_clave"
    for d in (dir_1x, dir_05x, dir_frames):
        d.mkdir(parents=True, exist_ok=True)

    for case_dir in sorted(camp_dir.iterdir()):
        if not case_dir.is_dir():
            continue
        cand_dir = case_dir / config_name
        if not cand_dir.is_dir():
            continue
        case = case_dir.name
        v1x = cand_dir / "comparison_1x.mp4"
        if v1x.is_file():
            shutil.copy2(v1x, dir_1x / f"{case}_V023_vs_V024_1x.mp4")
        v05x = cand_dir / "comparison_0.5x.mp4"
        if v05x.is_file():
            shutil.copy2(v05x, dir_05x / f"{case}_V023_vs_V024_0.5x.mp4")
        for png in sorted(cand_dir.glob("frame-*.png")):
            shutil.copy2(png, dir_frames / f"{case}_{png.name}")

    lines = [
        "# Comparativa ANDA V0.2.3 vs ANDA V0.2.4 (`1x` y `0.5x` a velocidad real)",
        "",
        "Columnas de los vídeos: **RGB original | ANDA V0.2.3 (`ed7bce7`) | ANDA V0.2.4 (`v024_default`)**.",
        "",
        "| Caso | Split | Versión | Vis (%) | Líneas med. | Long. med. (m) | LOST (%) | Cambios tray. | h min (m) | Drift P95 (m) | Occl (%) | Obst (%) | Neg (%) | FPS |",
        "| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for r in summary_rows:
        def _fmt(v, dec=2):
            return "—" if v in (None, "", "None") else f"{float(v):.{dec}f}"

        lines.append(
            f"| `{r['case']}` | {r['split']} | {r['config']} | {_fmt(r.get('visible_lines_pct'))} | "
            f"{_fmt(r.get('mean_visible_lines'))} | {_fmt(r.get('mean_length_m'), 3)} | "
            f"{_fmt(r.get('tracking_lost_pct'))} | {r.get('trajectory_switches', '—')} | "
            f"{_fmt(r.get('cam_height_min_m'))} | {_fmt(r.get('line_drift_m_p95'), 3)} | "
            f"{_fmt(r.get('occluded_pixel_pct'))} | {_fmt(r.get('obstacle_overlay_pct'))} | "
            f"{_fmt(r.get('negative_line_pct'))} | {_fmt(r.get('augmented_fps'))} |"
        )
    (export_dir / "resumen_comparativo.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def run_host(args):
    from optimization_lab.common import read_json
    from optimization_lab.host import execute, ros

    matrix_rel = Path(args.matrix).resolve().relative_to(ROOT)
    cmd = [
        "python3", "research/v024/evaluate_v024.py", "--in-container",
        "--campaign", args.campaign,
        "--cases", *args.cases,
        "--slow-cases", *args.slow_cases,
        "--configs", *args.configs,
        "--matrix", str(matrix_rel),
        "--control", args.control,
    ]
    if args.no_video:
        cmd.append("--no-video")

    v023_dir = Path(args.v023_dir).resolve()
    mount_dir = v023_dir if v023_dir.is_dir() else None
    execute(ros(cmd, mount=mount_dir, writable=False))

    camp_dir = ROOT / ".v024-lab" / args.campaign
    if not args.no_video:
        for mp4_raw in sorted(camp_dir.glob("*/*/comparison_*_raw.mp4")):
            mp4_out = mp4_raw.with_name(mp4_raw.name.replace("_raw.mp4", ".mp4"))
            _transcode_h264(mp4_raw, mp4_out)

    summary_path = camp_dir / "summary.json"
    if summary_path.is_file() and args.export_dir:
        summary = read_json(summary_path)
        _export_deliverables(camp_dir, Path(args.export_dir), args.configs[0], summary.get("rows", []))


def _extra_v02_stats(frames_csv: Path) -> dict:
    vis_counts = []
    lengths = []
    reproj = []
    heights = []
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
                h_raw = row.get("v02_cam_height_m")
                if h_raw not in (None, "", "None"):
                    heights.append(float(h_raw))
            tr_raw = row.get("v02_trajectory_id")
            if tr_raw not in (None, "", "None"):
                trajs.add(tr_raw)
    return {
        "mean_visible_lines": round(statistics.mean(vis_counts), 2) if vis_counts else 0.0,
        "mean_length_m": round(statistics.mean(lengths), 3) if lengths else 0.0,
        "mean_reproj_err_px": round(statistics.mean(reproj), 2) if reproj else None,
        "cam_height_min_m": round(min(heights), 3) if heights else None,
        "trajectory_switches": max(0, len(trajs) - 1) if trajs else 0,
    }


def _render_comparison(
    case_name: str,
    evidence,
    left_dir: Path,
    left_label: str,
    right_dir: Path,
    right_label: str,
    left_details: list,
    right_details: list,
    out_dir: Path,
    speeds: tuple[float, ...],
) -> None:
    import cv2
    import numpy as np
    from cv_bridge import CvBridge
    from optimization_lab.evidence import frames
    from optimization_lab.media import (
        compute_frame_schedule,
        format_panel_status,
        panel,
        render_missing_frame,
        select_issue_frames,
    )
    from replay_lab.metrics import stamp_ns

    out_dir.mkdir(parents=True, exist_ok=True)
    bridge = CvBridge()
    left_meta = {row["stamp_ns"]: row for row in left_details}
    right_meta = {row["stamp_ns"]: row for row in right_details}

    selected = select_issue_frames(left_details, right_details)
    n_stamps = len(evidence.stamps)
    for frac in (0.15, 0.40, 0.65, 0.85):
        idx = min(n_stamps - 1, max(0, int(round(frac * (n_stamps - 1)))))
        selected.add(evidence.stamps[idx])
    for target_s in CRITICAL_TIMES_S.get(case_name, ()):
        best_s = min(evidence.stamps, key=lambda s: abs(evidence.seconds(s) - target_s))
        if abs(evidence.seconds(best_s) - target_s) <= 0.20:
            selected.add(best_s)

    raw_frames = {}
    for msg in frames(evidence.bag):
        raw_frames[stamp_ns(msg)] = bridge.imgmsg_to_cv2(msg, "bgr8")

    composed_by_stamp = {}
    for s in evidence.stamps:
        raw = raw_frames[s]
        t_s = evidence.seconds(s)

        p_left = left_dir / "augmented_frames" / f"{s}.jpg"
        img_l = cv2.imread(str(p_left)) if p_left.is_file() else None
        st_l, col_l = format_panel_status(img_l is not None, left_meta.get(s, {}))
        if img_l is None:
            img_l = render_missing_frame(raw, st_l)

        p_right = right_dir / "augmented_frames" / f"{s}.jpg"
        img_r = cv2.imread(str(p_right)) if p_right.is_file() else None
        st_r, col_r = format_panel_status(img_r is not None, right_meta.get(s, {}))
        if img_r is None:
            img_r = render_missing_frame(raw, st_r)

        combined = np.concatenate([
            panel(raw, f"RGB | {t_s:.2f}s"),
            panel(img_l, f"{left_label} | {st_l}", color=col_l),
            panel(img_r, f"{right_label} | {st_r}", color=col_r),
        ], axis=1)
        composed_by_stamp[s] = combined
        if s in selected:
            cv2.imwrite(str(out_dir / f"frame-{t_s:06.2f}s.png"), combined)

    out_fps = 30.0
    for speed in speeds:
        tag = "1x" if abs(speed - 1.0) < 1e-6 else f"{speed:g}x"
        schedule = compute_frame_schedule(evidence.stamps, out_fps=out_fps, speed=speed)
        writer = None
        try:
            for idx in schedule:
                frame = composed_by_stamp[evidence.stamps[idx]]
                if writer is None:
                    h, w = frame.shape[:2]
                    writer = cv2.VideoWriter(
                        str(out_dir / f"comparison_{tag}_raw.mp4"),
                        cv2.VideoWriter_fourcc(*"mp4v"),
                        out_fps,
                        (w, h),
                    )
                writer.write(frame)
        finally:
            if writer is not None:
                writer.release()


def run_container(args):
    import rosbag2_py  # noqa: F401
    from optimization_lab.common import CASES, read_json, write_json
    from optimization_lab.config import resolve
    from optimization_lab.evidence import Evidence
    from optimization_lab.runner import run_variant

    lab_dir = ROOT / ".v024-lab"
    camp_dir = lab_dir / args.campaign
    camp_dir.mkdir(parents=True, exist_ok=True)
    matrix = read_json(Path(args.matrix))
    v023_root = Path("/opt/anda-reference")
    slow_set = set(args.slow_cases)
    rows_out = []

    for case_name in args.cases:
        case_dir = CASES / case_name
        case_meta = read_json(case_dir / "case.json")
        split = case_meta["split"]
        evidence = Evidence(case_dir)
        print(f"\n=== Caso: {case_name} (split={split}, control={args.control}) ===", flush=True)

        v023_dir = v023_root / case_name / "segformer_safety"
        details_23 = None
        if (v023_dir / "metrics.json").is_file() and (v023_dir / "diagnostic_frames.csv").is_file():
            metrics_23 = read_json(v023_dir / "metrics.json")
            with (v023_dir / "diagnostic_frames.csv").open(newline="", encoding="utf-8") as f:
                details_23 = []
                for row in csv.DictReader(f):
                    row["stamp_ns"] = int(row["stamp_ns"])
                    row["time_s"] = float(row["time_s"])
                    row["visible"] = int(row["visible"]) if row["visible"] not in ("", "None") else None
                    row["augmented"] = row["augmented"] == "True"
                    row["flags"] = ast.literal_eval(row["flags"]) if row.get("flags", "").startswith("[") else []
                    row["annotations"] = []
                    details_23.append(row)
            extra_23 = _extra_v02_stats(v023_dir / "frames.csv")
            rows_out.append({
                "case": case_name, "split": split, "control": "normal", "config": "V0.2.3",
                **{k: metrics_23.get(k) for k in (
                    "visible_lines_pct", "visible_toggle_pct", "tracking_lost_pct",
                    "line_drift_m_p95", "occluded_pixel_pct", "obstacle_overlay_pct",
                    "negative_line_pct", "augmented_fps", "augmented_latency_p95_ms", "floor_iou_pct"
                )},
                **extra_23,
            })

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
            details_24, metrics_24, _ = run_variant(cand_dir, evidence, cfg, args.control, req_cand)
            extra_24 = _extra_v02_stats(cand_dir / "frames.csv")
            rec = {
                "case": case_name, "split": split, "control": args.control, "config": "V0.2.4",
                **{k: metrics_24.get(k) for k in (
                    "visible_lines_pct", "visible_toggle_pct", "tracking_lost_pct",
                    "line_drift_m_p95", "occluded_pixel_pct", "obstacle_overlay_pct",
                    "negative_line_pct", "augmented_fps", "augmented_latency_p95_ms", "floor_iou_pct"
                )},
                **extra_24,
            }
            rows_out.append(rec)
            print(
                f"  [V0.2.4 {cfg_name}] Vis={rec['visible_lines_pct']}% | MeanVis={rec['mean_visible_lines']} | "
                f"Len={rec['mean_length_m']}m | LOST={rec['tracking_lost_pct']}% | "
                f"Trajs={rec['trajectory_switches']} | h_min={rec['cam_height_min_m']}m | "
                f"Obst={rec['obstacle_overlay_pct']}% | Neg={rec['negative_line_pct']}%",
                flush=True,
            )
            if not args.no_video and details_23 is not None and (v023_dir / "augmented_frames").is_dir():
                speeds = (1.0, 0.5) if case_name in slow_set else (1.0,)
                _render_comparison(
                    case_name,
                    evidence,
                    v023_dir, "V0.2.3",
                    cand_dir, "V0.2.4",
                    details_23, details_24,
                    cand_dir,
                    speeds=speeds,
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
    parser.add_argument("--campaign", default="baseline_v024")
    parser.add_argument("--cases", nargs="+", default=DEFAULT_CASES)
    parser.add_argument("--slow-cases", nargs="+", default=DEFAULT_SLOW_CASES)
    parser.add_argument("--configs", nargs="+", default=["v024_default"])
    parser.add_argument("--matrix", type=Path, default=ROOT / "research/v024/matrix_v024.json")
    parser.add_argument("--control", default="normal")
    parser.add_argument("--v023-dir", type=Path, default=DEFAULT_V023_DIR)
    parser.add_argument("--export-dir", type=Path, default=DEFAULT_EXPORT_DIR)
    parser.add_argument("--no-video", action="store_true")
    args = parser.parse_args()
    if args.in_container:
        run_container(args)
    else:
        run_host(args)


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Evaluador comparativo ANDA V0.2.4 vs ANDA V0.2.5 a velocidad real (1x y 0.5x)."""

import argparse
import ast
import csv
import math
from pathlib import Path
import shutil
import statistics
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))

DEFAULT_CASES = [
    "lab-benchmark-01",
    "tum-turn",
    "riverside-path",
    "metro-light",
    "water-only",
    "rock-face",
]
DEFAULT_SLOW_CASES = ["lab-benchmark-01", "tum-turn"]
DEFAULT_EXPORT_DIR = Path("/home/miguel/Documentos/ANDA-V025-Comparativas")
DEFAULT_BASELINE_CAMPAIGN = "baseline_v024"


def _transcode_h264(mp4_raw: Path, mp4_out: Path) -> None:
    try:
        subprocess.run(
            [
                "ffmpeg", "-y", "-nostdin", "-hide_banner", "-loglevel", "error",
                "-i", str(mp4_raw),
                "-r", "30",
                "-c:v", "libopenh264", "-b:v", "3200k", "-pix_fmt", "yuv420p",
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


def _extra_v02_stats(frames_csv: Path) -> dict:
    vis_counts = []
    lengths = []
    reproj = []
    heights = []
    trajs = set()
    missing_outputs = 0
    total_frames = 0
    hidden_reasons = {}
    with frames_csv.open(newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            total_frames += 1
            if row.get("augmented_latency_ms") in (None, "", "None"):
                missing_outputs += 1
            vc_raw = row.get("v02_visible_lines")
            if vc_raw not in (None, "", "None"):
                vc = float(vc_raw)
                vis_counts.append(vc)
                len_raw = row.get("v02_avg_length_m")
                if vc > 0 and len_raw not in (None, "", "None"):
                    lengths.append(float(len_raw))
                if vc <= 0:
                    rsn = row.get("v02_reason") or row.get("v02_status") or "-"
                    hidden_reasons[rsn] = hidden_reasons.get(rsn, 0) + 1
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
    top_reasons = ", ".join(f"{k}:{v}" for k, v in sorted(hidden_reasons.items(), key=lambda x: -x[1])[:4])
    return {
        "mean_visible_lines": round(statistics.mean(vis_counts), 2) if vis_counts else 0.0,
        "mean_length_m": round(statistics.mean(lengths), 3) if lengths else 0.0,
        "mean_reproj_err_px": round(statistics.mean(reproj), 2) if reproj else None,
        "cam_height_min_m": round(min(heights), 3) if heights else None,
        "cam_height_max_m": round(max(heights), 3) if heights else None,
        "trajectory_switches": max(0, len(trajs) - 1) if trajs else 0,
        "missing_output_pct": round(100.0 * missing_outputs / max(1, total_frames), 2),
        "top_hidden_reasons": top_reasons,
    }


def _load_details(diag_csv: Path) -> list:
    details = []
    with diag_csv.open(newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            row["stamp_ns"] = int(row["stamp_ns"])
            row["time_s"] = float(row["time_s"])
            row["visible"] = int(row["visible"]) if row["visible"] not in ("", "None") else None
            row["augmented"] = row["augmented"] == "True"
            row["flags"] = ast.literal_eval(row["flags"]) if row.get("flags", "").startswith("[") else []
            row["annotations"] = []
            details.append(row)
    return details


def _build_contact_sheets(frames_with_ts: list, out_dir: Path, prefix: str, cols: int = 4, rows: int = 4) -> None:
    import cv2
    import numpy as np

    per_sheet = cols * rows
    if not frames_with_ts:
        return
    h, w = frames_with_ts[0][1].shape[:2]
    target_w = min(w, 960)
    scale = target_w / float(w)
    tw, th = int(round(w * scale)), int(round(h * scale))
    for sheet_idx in range(0, len(frames_with_ts), per_sheet):
        chunk = frames_with_ts[sheet_idx : sheet_idx + per_sheet]
        grid = np.zeros((rows * th, cols * tw, 3), dtype=np.uint8)
        for i, (_t, img) in enumerate(chunk):
            r, c = divmod(i, cols)
            resized = cv2.resize(img, (tw, th), interpolation=cv2.INTER_AREA if scale < 1.0 else cv2.INTER_LINEAR)
            grid[r * th : (r + 1) * th, c * tw : (c + 1) * tw] = resized
        cv2.imwrite(str(out_dir / f"{prefix}_{sheet_idx // per_sheet + 1:02d}.png"), grid)


def _render_outputs(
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
    render_solo_right: bool = True,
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
    for frac in (0.10, 0.25, 0.45, 0.65, 0.85, 0.94):
        idx = min(n_stamps - 1, max(0, int(round(frac * (n_stamps - 1)))))
        selected.add(evidence.stamps[idx])

    raw_frames = {}
    for msg in frames(evidence.bag):
        raw_frames[stamp_ns(msg)] = bridge.imgmsg_to_cv2(msg, "bgr8")

    out_fps = 30.0
    schedules = {
        ("1x" if abs(sp - 1.0) < 1e-6 else f"{sp:g}x"): compute_frame_schedule(evidence.stamps, out_fps=out_fps, speed=sp)
        for sp in speeds
    }
    # Precomputar cuántas veces aparece cada índice de frame en orden creciente (schedules es monótono)
    counts_by_tag = {}
    for tag, sched in schedules.items():
        c = [0] * n_stamps
        for idx in sched:
            c[idx] += 1
        counts_by_tag[tag] = c

    solo_counts = counts_by_tag.get("1x")
    if render_solo_right and solo_counts is None:
        sched_1x = compute_frame_schedule(evidence.stamps, out_fps=out_fps, speed=1.0)
        solo_counts = [0] * n_stamps
        for idx in sched_1x:
            solo_counts[idx] += 1

    writers = {}
    solo_writer = None
    sheet_samples = []
    sheet_step_s = 1.6 if case_name == "lab-benchmark-01" else 0.9
    next_sheet_s = 0.0

    try:
        for idx, s in enumerate(evidence.stamps):
            raw = raw_frames.pop(s)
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

            if left_dir == right_dir:
                combined = np.concatenate([
                    panel(raw, f"RGB | {t_s:.2f}s"),
                    panel(img_r, f"{right_label} | {st_r}", color=col_r),
                ], axis=1)
            else:
                combined = np.concatenate([
                    panel(raw, f"RGB | {t_s:.2f}s"),
                    panel(img_l, f"{left_label} | {st_l}", color=col_l),
                    panel(img_r, f"{right_label} | {st_r}", color=col_r),
                ], axis=1)

            if s in selected:
                cv2.imwrite(str(out_dir / f"frame-{t_s:06.2f}s.png"), combined)
            if t_s + 1e-6 >= next_sheet_s:
                sheet_samples.append((t_s, combined))
                next_sheet_s += sheet_step_s

            for tag, counts in counts_by_tag.items():
                rep = counts[idx]
                if rep <= 0:
                    continue
                if tag not in writers:
                    ch, cw = combined.shape[:2]
                    writers[tag] = cv2.VideoWriter(
                        str(out_dir / f"comparison_{tag}_raw.mp4"),
                        cv2.VideoWriter_fourcc(*"mp4v"),
                        out_fps,
                        (cw, ch),
                    )
                w_out = writers[tag]
                for _ in range(rep):
                    w_out.write(combined)

            if render_solo_right and solo_counts is not None:
                rep_s = solo_counts[idx]
                if rep_s > 0:
                    solo_frame = panel(img_r, f"{right_label} | {t_s:.2f}s | {st_r}", color=col_r)
                    if solo_writer is None:
                        sh, sw = solo_frame.shape[:2]
                        solo_writer = cv2.VideoWriter(
                            str(out_dir / "solo_1x_raw.mp4"),
                            cv2.VideoWriter_fourcc(*"mp4v"),
                            out_fps,
                            (sw, sh),
                        )
                    for _ in range(rep_s):
                        solo_writer.write(solo_frame)
    finally:
        for w_out in writers.values():
            w_out.release()
        if solo_writer is not None:
            solo_writer.release()

    _build_contact_sheets(sheet_samples, out_dir, "sheet", cols=4, rows=4)


def _export_deliverables(camp_dir: Path, export_dir: Path, config_name: str, summary_rows: list) -> None:
    dir_1x = export_dir / "1x"
    dir_05x = export_dir / "0.5x"
    dir_solo = export_dir / "solo_v025"
    dir_frames = export_dir / "frames_clave"
    for d in (dir_1x, dir_05x, dir_solo, dir_frames):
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
            dst = export_dir / f"{case}_RGB_vs_V024_vs_V025_1x.mp4" if case == "lab-benchmark-01" else dir_1x / f"{case}_V024_vs_V025_1x.mp4"
            shutil.copy2(v1x, dst)
            if case == "lab-benchmark-01":
                shutil.copy2(v1x, dir_1x / f"{case}_RGB_vs_V024_vs_V025_1x.mp4")
        v05x = cand_dir / "comparison_0.5x.mp4"
        if v05x.is_file():
            dst = export_dir / f"{case}_RGB_vs_V024_vs_V025_0.5x.mp4" if case == "lab-benchmark-01" else dir_05x / f"{case}_V024_vs_V025_0.5x.mp4"
            shutil.copy2(v05x, dst)
            if case == "lab-benchmark-01":
                shutil.copy2(v05x, dir_05x / f"{case}_RGB_vs_V024_vs_V025_0.5x.mp4")
        vsolo = cand_dir / "solo_1x.mp4"
        if vsolo.is_file():
            dst = export_dir / f"{case}_V025_solo_1x.mp4" if case == "lab-benchmark-01" else dir_solo / f"{case}_V025_solo_1x.mp4"
            shutil.copy2(vsolo, dst)
            if case == "lab-benchmark-01":
                shutil.copy2(vsolo, dir_solo / f"{case}_V025_solo_1x.mp4")
        for png in sorted(cand_dir.glob("frame-*.png")):
            shutil.copy2(png, dir_frames / f"{case}_{png.name}")
        for png in sorted(cand_dir.glob("sheet_*.png")):
            shutil.copy2(png, dir_frames / f"{case}_{png.name}")

    lines = [
        "# Comparativa ANDA V0.2.4 vs ANDA V0.2.5 (`1x` y `0.5x` a velocidad real)",
        "",
        "Columnas de los vídeos comparativos: **RGB original | ANDA V0.2.4 (`007148c`) | ANDA V0.2.5**.",
        "",
        "| Caso | Split | Versión | Vis (%) | Líneas med. | Long. med. (m) | LOST (%) | Cambios tray. | h min (m) | h max (m) | Drift P95 (m) | Obst (%) | Neg (%) | Omisión (%) | FPS |",
        "| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for r in summary_rows:
        def _fmt(v, dec=2):
            return "—" if v in (None, "", "None") else f"{float(v):.{dec}f}"

        lines.append(
            f"| `{r['case']}` | {r['split']} | {r['config']} | {_fmt(r.get('visible_lines_pct'))} | "
            f"{_fmt(r.get('mean_visible_lines'))} | {_fmt(r.get('mean_length_m'), 3)} | "
            f"{_fmt(r.get('tracking_lost_pct'))} | {r.get('trajectory_switches', '—')} | "
            f"{_fmt(r.get('cam_height_min_m'))} | {_fmt(r.get('cam_height_max_m'))} | "
            f"{_fmt(r.get('line_drift_m_p95'), 3)} | {_fmt(r.get('obstacle_overlay_pct'))} | "
            f"{_fmt(r.get('negative_line_pct'))} | {_fmt(r.get('missing_output_pct'))} | {_fmt(r.get('augmented_fps'))} |"
        )
    (export_dir / "resumen_comparativo.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def run_host(args):
    from optimization_lab.common import read_json
    from optimization_lab.host import execute, ros

    matrix_rel = Path(args.matrix).resolve().relative_to(ROOT)
    cmd = [
        "python3", "research/v025/evaluate_v025.py", "--in-container",
        "--mode", args.mode,
        "--campaign", args.campaign,
        "--baseline-campaign", args.baseline_campaign,
        "--cases", *args.cases,
        "--slow-cases", *args.slow_cases,
        "--configs", *args.configs,
        "--matrix", str(matrix_rel),
        "--control", args.control,
    ]
    if args.no_video:
        cmd.append("--no-video")
    if args.solo_video:
        cmd.append("--solo-video")
    execute(ros(cmd))

    camp_dir = ROOT / ".v025-lab" / args.campaign
    if not args.no_video:
        for raw_mp4 in sorted(camp_dir.glob("*/*/*_raw.mp4")):
            mp4_out = raw_mp4.with_name(raw_mp4.name.replace("_raw.mp4", ".mp4"))
            _transcode_h264(raw_mp4, mp4_out)

    summary_path = camp_dir / "summary.json"
    if summary_path.is_file() and args.export_dir and args.mode == "eval":
        summary = read_json(summary_path)
        _export_deliverables(camp_dir, Path(args.export_dir), args.configs[0], summary.get("rows", []))


def run_container(args):
    import rosbag2_py  # noqa: F401
    from optimization_lab.common import CASES, read_json, write_json
    from optimization_lab.config import resolve
    from optimization_lab.evidence import Evidence
    from optimization_lab.runner import run_variant

    lab_dir = ROOT / ".v025-lab"
    camp_dir = lab_dir / args.campaign
    base_dir_root = lab_dir / args.baseline_campaign
    camp_dir.mkdir(parents=True, exist_ok=True)
    matrix = read_json(Path(args.matrix))
    slow_set = set(args.slow_cases)
    rows_out = []

    for case_name in args.cases:
        case_dir = CASES / case_name
        case_meta = read_json(case_dir / "case.json")
        split = case_meta["split"]
        evidence = Evidence(case_dir)
        print(f"\n=== Caso: {case_name} (split={split}, mode={args.mode}) ===", flush=True)

        v024_dir = base_dir_root / case_name / "v024_default"
        details_24 = None
        if args.mode == "eval" and (v024_dir / "metrics.json").is_file() and (v024_dir / "diagnostic_frames.csv").is_file():
            metrics_24 = read_json(v024_dir / "metrics.json")
            details_24 = _load_details(v024_dir / "diagnostic_frames.csv")
            extra_24 = _extra_v02_stats(v024_dir / "frames.csv")
            rows_out.append({
                "case": case_name, "split": split, "control": "normal", "config": "V0.2.4",
                **{k: metrics_24.get(k) for k in (
                    "visible_lines_pct", "visible_toggle_pct", "tracking_lost_pct",
                    "line_drift_m_p95", "occluded_pixel_pct", "obstacle_overlay_pct",
                    "negative_line_pct", "augmented_fps", "augmented_latency_p95_ms", "floor_iou_pct"
                )},
                **extra_24,
            })

        for cfg_name in args.configs:
            cfg = resolve(matrix, cfg_name)
            cand_dir = camp_dir / case_name / cfg_name
            if cand_dir.exists():
                shutil.rmtree(cand_dir)
            req_cand = {
                "reference": False,
                "media": True,
                "requested_load": "shared",
                "split": split,
            }
            details_cand, metrics_cand, _ = run_variant(cand_dir, evidence, cfg, args.control, req_cand)
            extra_cand = _extra_v02_stats(cand_dir / "frames.csv")
            label_ver = "V0.2.4" if args.mode == "baseline-v024" else "V0.2.5"
            rec = {
                "case": case_name, "split": split, "control": args.control, "config": label_ver,
                **{k: metrics_cand.get(k) for k in (
                    "visible_lines_pct", "visible_toggle_pct", "tracking_lost_pct",
                    "line_drift_m_p95", "occluded_pixel_pct", "obstacle_overlay_pct",
                    "negative_line_pct", "augmented_fps", "augmented_latency_p95_ms", "floor_iou_pct"
                )},
                **extra_cand,
            }
            rows_out.append(rec)
            print(
                f"  [{label_ver} {cfg_name}] Vis={rec['visible_lines_pct']}% | MeanVis={rec['mean_visible_lines']} | "
                f"Len={rec['mean_length_m']}m | LOST={rec['tracking_lost_pct']}% | "
                f"Trajs={rec['trajectory_switches']} | h=[{rec['cam_height_min_m']},{rec['cam_height_max_m']}]m | "
                f"Obst={rec['obstacle_overlay_pct']}% | Neg={rec['negative_line_pct']}% | "
                f"Miss={rec['missing_output_pct']}% | FPS={rec['augmented_fps']} | "
                f"Hidden=[{rec['top_hidden_reasons']}]",
                flush=True,
            )

            if not args.no_video:
                speeds = (1.0, 0.5) if case_name in slow_set else (1.0,)
                if args.mode == "baseline-v024":
                    _render_outputs(
                        case_name, evidence,
                        cand_dir, "V0.2.4",
                        cand_dir, "V0.2.4",
                        details_cand, details_cand,
                        cand_dir, speeds=speeds, render_solo_right=False,
                    )
                elif details_24 is not None and (v024_dir / "augmented_frames").is_dir():
                    _render_outputs(
                        case_name, evidence,
                        v024_dir, "V0.2.4",
                        cand_dir, "V0.2.5",
                        details_24, details_cand,
                        cand_dir, speeds=speeds, render_solo_right=args.solo_video,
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
    parser.add_argument("--mode", choices=("baseline-v024", "eval"), default="eval")
    parser.add_argument("--campaign", default="iter1")
    parser.add_argument("--baseline-campaign", default=DEFAULT_BASELINE_CAMPAIGN)
    parser.add_argument("--cases", nargs="+", default=DEFAULT_CASES)
    parser.add_argument("--slow-cases", nargs="+", default=DEFAULT_SLOW_CASES)
    parser.add_argument("--configs", nargs="+", default=["v025_cand"])
    parser.add_argument("--matrix", type=Path, default=ROOT / "research/v025/matrix_v025.json")
    parser.add_argument("--control", default="normal")
    parser.add_argument("--export-dir", type=Path, default=None)
    parser.add_argument("--no-video", action="store_true")
    parser.add_argument("--solo-video", action="store_true")
    args = parser.parse_args()
    if args.in_container:
        run_container(args)
    else:
        run_host(args)


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Evaluador comparativo en streaming ANDA V0.2.5 vs ANDA V0.2.6 a velocidad real (1x)."""

import argparse
import ast
import csv
import json
from pathlib import Path
import shutil
import statistics
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))

DEFAULT_CASES = ["lab-benchmark-01", "tum-turn"]
DEFAULT_EXPORT_DIR = Path("/home/miguel/Documentos/ANDA-V026-Comparativas")
DEFAULT_BASELINE_DIR = ROOT / ".v026-lab" / "baseline_v025"
CRITICAL_SECONDS = (2.43, 8.83, 9.20, 11.90, 14.13, 35.50)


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


def _parse_active_ids(raw: str | None) -> list[int]:
    if not raw or raw in ("None", ""):
        return []
    try:
        vals = json.loads(raw) if raw.startswith("[") else ast.literal_eval(raw)
        return [int(x) for x in vals]
    except Exception:
        return []


def _angle_diff_deg(a: float, b: float) -> float:
    return abs((a - b + 180.0) % 360.0 - 180.0)


def _extra_v02_stats(frames_csv: Path, stamps_ns: list[int]) -> dict:
    vis_counts = []
    lengths = []
    reproj = []
    heights = []
    rolls = []
    headings = []
    trajs = set()
    missing_outputs = 0
    total_frames = 0
    hidden_reasons = {}
    disappearances = 0
    prev_vis_positive = False
    first_visible_s = None
    id_spans: dict[int, list[float]] = {}

    t0 = stamps_ns[0] if stamps_ns else 0
    with frames_csv.open(newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            total_frames += 1
            t_s = (int(row["stamp_ns"]) - t0) / 1e9 if row.get("stamp_ns") else 0.0
            if row.get("augmented_latency_ms") in (None, "", "None"):
                missing_outputs += 1
            vc_raw = row.get("v02_visible_lines")
            trk_valid = row.get("v02_tracking_valid") == "True"
            if vc_raw not in (None, "", "None"):
                vc = float(vc_raw)
                vis_counts.append(vc)
                if vc > 0:
                    if first_visible_s is None:
                        first_visible_s = round(t_s, 3)
                    len_raw = row.get("v02_avg_length_m")
                    if len_raw not in (None, "", "None"):
                        lengths.append(float(len_raw))
                    prev_vis_positive = True
                else:
                    if prev_vis_positive and trk_valid:
                        disappearances += 1
                    prev_vis_positive = False
                    rsn = row.get("v02_reason") or row.get("v02_status") or "-"
                    hidden_reasons[rsn] = hidden_reasons.get(rsn, 0) + 1
            if trk_valid:
                err_raw = row.get("v02_reproj_err_px")
                if err_raw not in (None, "", "None"):
                    reproj.append(float(err_raw))
                h_raw = row.get("v02_cam_height_m")
                if h_raw not in (None, "", "None"):
                    heights.append(float(h_raw))
                r_raw = row.get("v02_cam_roll_deg")
                if r_raw not in (None, "", "None"):
                    rolls.append(abs(float(r_raw)))
            hdg_raw = row.get("v02_planner_heading_deg")
            if hdg_raw not in (None, "", "None"):
                headings.append(float(hdg_raw))
            tr_raw = row.get("v02_trajectory_id")
            if tr_raw not in (None, "", "None"):
                trajs.add(tr_raw)
            for lid in _parse_active_ids(row.get("v02_active_line_ids")):
                if lid not in id_spans:
                    id_spans[lid] = [t_s, t_s]
                else:
                    id_spans[lid][1] = t_s

    roll_p95 = None
    if rolls:
        s_rolls = sorted(rolls)
        roll_p95 = round(s_rolls[min(len(s_rolls) - 1, int(0.95 * (len(s_rolls) - 1)))], 2)

    heading_step_var = 0.0
    if len(headings) >= 2:
        diffs = [_angle_diff_deg(headings[i], headings[i - 1]) for i in range(1, len(headings))]
        heading_step_var = round(sum(diffs), 1)

    mean_id_life = None
    if id_spans:
        lives = [max(0.0, hi - lo) for lo, hi in id_spans.values()]
        mean_id_life = round(statistics.mean(lives), 3)

    top_reasons = ", ".join(f"{k}:{v}" for k, v in sorted(hidden_reasons.items(), key=lambda x: -x[1])[:4])
    return {
        "first_visible_s": first_visible_s,
        "mean_visible_lines": round(statistics.mean(vis_counts), 2) if vis_counts else 0.0,
        "mean_length_m": round(statistics.mean(lengths), 3) if lengths else 0.0,
        "mean_reproj_err_px": round(statistics.mean(reproj), 2) if reproj else None,
        "cam_height_min_m": round(min(heights), 3) if heights else None,
        "cam_height_max_m": round(max(heights), 3) if heights else None,
        "roll_p95_deg": roll_p95,
        "heading_total_deg": heading_step_var,
        "trajectory_switches": max(0, len(trajs) - 1) if trajs else 0,
        "total_disappearances": disappearances,
        "mean_line_id_life_s": mean_id_life,
        "missing_output_pct": round(100.0 * missing_outputs / max(1, total_frames), 2),
        "top_hidden_reasons": top_reasons,
    }


def _segment_summary(frames_csv: Path, stamps_ns: list[int], segments: tuple[tuple[float, float], ...]) -> list[dict]:
    if not stamps_ns:
        return []
    t0 = stamps_ns[0]
    with frames_csv.open(newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    out = []
    for a, b in segments:
        seg = [r for r in rows if a <= (int(r["stamp_ns"]) - t0) / 1e9 <= b]
        vis = [r for r in seg if r.get("v02_visible_lines") not in (None, "", "None") and float(r["v02_visible_lines"]) > 0]
        lost = [r for r in seg if r.get("v02_tracking_state") == "LOST"]
        no_floor = [r for r in seg if r.get("v02_status") == "no_safe_floor"]
        lines_mean = statistics.mean(float(r["v02_visible_lines"]) for r in seg if r.get("v02_visible_lines") not in (None, "", "None")) if seg else 0.0
        out.append({
            "segment": f"{a:.0f}-{b:.0f}s",
            "frames": len(seg),
            "vis_pct": round(100.0 * len(vis) / max(1, len(seg)), 1),
            "mean_lines": round(lines_mean, 2),
            "lost_pct": round(100.0 * len(lost) / max(1, len(seg)), 1),
            "no_floor_pct": round(100.0 * len(no_floor) / max(1, len(seg)), 1),
        })
    return out


def _critical_dump(frames_csv: Path, stamps_ns: list[int], targets_s: tuple[float, ...]) -> list[dict]:
    if not stamps_ns:
        return []
    t0 = stamps_ns[0]
    with frames_csv.open(newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    out = []
    for tgt in targets_s:
        best = min(rows, key=lambda r: abs((int(r["stamp_ns"]) - t0) / 1e9 - tgt))
        t_s = (int(best["stamp_ns"]) - t0) / 1e9
        out.append({
            "target_s": tgt,
            "t_s": round(t_s, 2),
            "stamp_ns": int(best["stamp_ns"]),
            "status": best.get("v02_status", ""),
            "reason": best.get("v02_reason", ""),
            "tracking": best.get("v02_tracking_state", ""),
            "inliers": best.get("v02_inliers", ""),
            "visible": best.get("v02_visible_lines", ""),
            "roll_deg": best.get("v02_cam_roll_deg", ""),
            "yaw_deg": best.get("v02_camera_yaw_deg", ""),
            "heading_deg": best.get("v02_planner_heading_deg", ""),
        })
    return out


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


def _render_streaming(
    case_name: str,
    evidence,
    left_dir: Path,
    left_label: str,
    right_dir: Path,
    right_label: str,
    left_details: list,
    right_details: list,
    out_dir: Path,
    render_videos: bool = True,
) -> None:
    """Genera comparativa RGB | V0.2.5 | V0.2.6, solo V0.2.6 y PNGs críticos en streaming (O(1) RAM)."""
    import cv2
    import numpy as np
    from cv_bridge import CvBridge
    from optimization_lab.evidence import frames
    from optimization_lab.media import compute_frame_schedule, format_panel_status, panel, render_missing_frame
    from replay_lab.metrics import stamp_ns

    out_dir.mkdir(parents=True, exist_ok=True)
    bridge = CvBridge()
    left_meta = {row["stamp_ns"]: row for row in left_details}
    right_meta = {row["stamp_ns"]: row for row in right_details}

    selected: dict[int, float] = {}
    if case_name == "lab-benchmark-01":
        for tgt in CRITICAL_SECONDS:
            best_s = min(evidence.stamps, key=lambda s: abs(evidence.seconds(s) - tgt))
            selected[best_s] = tgt
    else:
        for frac in (0.15, 0.45, 0.75):
            idx = min(len(evidence.stamps) - 1, max(0, int(round(frac * (len(evidence.stamps) - 1)))))
            s_val = evidence.stamps[idx]
            selected[s_val] = evidence.seconds(s_val)

    out_fps = 30.0
    n_stamps = len(evidence.stamps)
    counts = [0] * n_stamps
    if render_videos:
        sched = compute_frame_schedule(evidence.stamps, out_fps=out_fps, speed=1.0)
        for idx in sched:
            counts[idx] += 1

    cmp_writer = None
    solo_writer = None
    stamp_to_idx = {s: i for i, s in enumerate(evidence.stamps)}
    has_left = (left_dir / "augmented_frames").is_dir()

    try:
        for msg in frames(evidence.bag):
            s = stamp_ns(msg)
            idx = stamp_to_idx.get(s)
            if idx is None:
                continue
            rep = counts[idx] if render_videos else 0
            need_png = s in selected
            if rep <= 0 and not need_png:
                continue

            raw = bridge.imgmsg_to_cv2(msg, "bgr8")
            t_s = evidence.seconds(s)

            p_right = right_dir / "augmented_frames" / f"{s}.jpg"
            img_r = cv2.imread(str(p_right)) if p_right.is_file() else None
            st_r, col_r = format_panel_status(img_r is not None, right_meta.get(s, {}))
            if img_r is None:
                img_r = render_missing_frame(raw, st_r)

            if has_left:
                p_left = left_dir / "augmented_frames" / f"{s}.jpg"
                img_l = cv2.imread(str(p_left)) if p_left.is_file() else None
                st_l, col_l = format_panel_status(img_l is not None, left_meta.get(s, {}))
                if img_l is None:
                    img_l = render_missing_frame(raw, st_l)
                combined = np.concatenate([
                    panel(raw, f"RGB | {t_s:.2f}s"),
                    panel(img_l, f"{left_label} | {st_l}", color=col_l),
                    panel(img_r, f"{right_label} | {st_r}", color=col_r),
                ], axis=1)
            else:
                combined = np.concatenate([
                    panel(raw, f"RGB | {t_s:.2f}s"),
                    panel(img_r, f"{right_label} | {st_r}", color=col_r),
                ], axis=1)

            if need_png:
                tgt = selected[s]
                cv2.imwrite(str(out_dir / f"frame-{tgt:06.2f}s.png"), combined)

            if rep > 0:
                if cmp_writer is None:
                    ch, cw = combined.shape[:2]
                    cmp_writer = cv2.VideoWriter(
                        str(out_dir / "comparison_1x_raw.mp4"),
                        cv2.VideoWriter_fourcc(*"mp4v"),
                        out_fps,
                        (cw, ch),
                    )
                for _ in range(rep):
                    cmp_writer.write(combined)

                solo_frame = panel(img_r, f"{right_label} | {t_s:.2f}s | {st_r}", color=col_r)
                if solo_writer is None:
                    sh, sw = solo_frame.shape[:2]
                    solo_writer = cv2.VideoWriter(
                        str(out_dir / "solo_1x_raw.mp4"),
                        cv2.VideoWriter_fourcc(*"mp4v"),
                        out_fps,
                        (sw, sh),
                    )
                for _ in range(rep):
                    solo_writer.write(solo_frame)
    finally:
        if cmp_writer is not None:
            cmp_writer.release()
        if solo_writer is not None:
            solo_writer.release()


def _export_deliverables(camp_dir: Path, export_dir: Path, config_name: str, summary_rows: list) -> None:
    dir_frames = export_dir / "frames_clave"
    export_dir.mkdir(parents=True, exist_ok=True)
    dir_frames.mkdir(parents=True, exist_ok=True)

    for case_dir in sorted(camp_dir.iterdir()):
        if not case_dir.is_dir():
            continue
        cand_dir = case_dir / config_name
        if not cand_dir.is_dir():
            continue
        case = case_dir.name
        vcmp = cand_dir / "comparison_1x.mp4"
        if vcmp.is_file():
            shutil.copy2(vcmp, export_dir / f"{case}_RGB_vs_V025_vs_V026_1x.mp4")
        vsolo = cand_dir / "solo_1x.mp4"
        if vsolo.is_file():
            shutil.copy2(vsolo, export_dir / f"{case}_V026_solo_1x.mp4")
        for png in sorted(cand_dir.glob("frame-*.png")):
            shutil.copy2(png, dir_frames / f"{case}_{png.name}")

    lines = [
        "# Comparativa ANDA V0.2.5 vs ANDA V0.2.6 (`1x` velocidad real)",
        "",
        "Columnas de los vídeos comparativos: **RGB original | ANDA V0.2.5 (`3f02e99`) | ANDA V0.2.6**.",
        "",
        "| Caso | Split | Versión | 1ª línea (s) | Vis (%) | Líneas med. | Long. med. (m) | LOST (%) | Desap. | Cambios tray. | Vida ID med. (s) | Roll P95 (°) | Drift P95 (m) | Obst (%) | FPS |",
        "| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for r in summary_rows:
        def _fmt(v, dec=2):
            return "—" if v in (None, "", "None") else f"{float(v):.{dec}f}"

        lines.append(
            f"| `{r['case']}` | {r['split']} | {r['config']} | {_fmt(r.get('first_visible_s'))} | "
            f"{_fmt(r.get('visible_lines_pct'))} | {_fmt(r.get('mean_visible_lines'))} | "
            f"{_fmt(r.get('mean_length_m'), 3)} | {_fmt(r.get('tracking_lost_pct'))} | "
            f"{r.get('total_disappearances', '—')} | {r.get('trajectory_switches', '—')} | "
            f"{_fmt(r.get('mean_line_id_life_s'))} | {_fmt(r.get('roll_p95_deg'), 1)} | "
            f"{_fmt(r.get('line_drift_m_p95'), 3)} | {_fmt(r.get('obstacle_overlay_pct'))} | "
            f"{_fmt(r.get('augmented_fps'))} |"
        )
    (export_dir / "resumen_comparativo.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def run_host(args):
    from optimization_lab.common import read_json
    from optimization_lab.host import execute, ros

    matrix_rel = Path(args.matrix).resolve().relative_to(ROOT)
    cmd = [
        "python3", "research/v026/evaluate_v026.py", "--in-container",
        "--campaign", args.campaign,
        "--cases", *args.cases,
        "--configs", *args.configs,
        "--matrix", str(matrix_rel),
    ]
    if args.no_video:
        cmd.append("--no-video")
    if args.no_media:
        cmd.append("--no-media")
    execute(ros(cmd))

    camp_dir = ROOT / ".v026-lab" / args.campaign
    if not args.no_video and not args.no_media:
        for raw_mp4 in sorted(camp_dir.glob("*/*/*_raw.mp4")):
            mp4_out = raw_mp4.with_name(raw_mp4.name.replace("_raw.mp4", ".mp4"))
            _transcode_h264(raw_mp4, mp4_out)

    summary_path = camp_dir / "summary.json"
    if summary_path.is_file() and args.export_dir:
        summary = read_json(summary_path)
        _export_deliverables(camp_dir, Path(args.export_dir), args.configs[0], summary.get("rows", []))


def run_container(args):
    import rosbag2_py  # noqa: F401
    from optimization_lab.common import CASES, read_json, write_json
    from optimization_lab.config import resolve
    from optimization_lab.evidence import Evidence
    from optimization_lab.runner import run_variant

    lab_dir = ROOT / ".v026-lab"
    camp_dir = lab_dir / args.campaign
    base_dir_root = DEFAULT_BASELINE_DIR
    camp_dir.mkdir(parents=True, exist_ok=True)
    matrix = read_json(Path(args.matrix))
    rows_out = []

    for case_name in args.cases:
        case_dir = CASES / case_name
        case_meta = read_json(case_dir / "case.json")
        split = case_meta["split"]
        evidence = Evidence(case_dir)
        print(f"\n=== Caso: {case_name} (split={split}) ===", flush=True)

        v025_dir = base_dir_root / case_name / "v025_cand"
        details_25 = None
        if (v025_dir / "metrics.json").is_file() and (v025_dir / "diagnostic_frames.csv").is_file():
            metrics_25 = read_json(v025_dir / "metrics.json")
            details_25 = _load_details(v025_dir / "diagnostic_frames.csv")
            extra_25 = _extra_v02_stats(v025_dir / "frames.csv", evidence.stamps)
            rows_out.append({
                "case": case_name, "split": split, "config": "V0.2.5",
                **{k: metrics_25.get(k) for k in (
                    "visible_lines_pct", "visible_toggle_pct", "tracking_lost_pct",
                    "line_drift_m_p95", "occluded_pixel_pct", "obstacle_overlay_pct",
                    "negative_line_pct", "augmented_fps", "augmented_latency_p95_ms", "floor_iou_pct",
                )},
                **extra_25,
            })

        for cfg_name in args.configs:
            cfg = resolve(matrix, cfg_name)
            cand_dir = camp_dir / case_name / cfg_name
            if cand_dir.exists():
                shutil.rmtree(cand_dir)
            req_cand = {
                "reference": False,
                "media": not args.no_media,
                "requested_load": "shared",
                "split": split,
            }
            details_cand, metrics_cand, _ = run_variant(cand_dir, evidence, cfg, "normal", req_cand)
            extra_cand = _extra_v02_stats(cand_dir / "frames.csv", evidence.stamps)
            rec = {
                "case": case_name, "split": split, "config": "V0.2.6",
                **{k: metrics_cand.get(k) for k in (
                    "visible_lines_pct", "visible_toggle_pct", "tracking_lost_pct",
                    "line_drift_m_p95", "occluded_pixel_pct", "obstacle_overlay_pct",
                    "negative_line_pct", "augmented_fps", "augmented_latency_p95_ms", "floor_iou_pct",
                )},
                **extra_cand,
            }
            if case_name == "lab-benchmark-01":
                rec["segments"] = _segment_summary(cand_dir / "frames.csv", evidence.stamps, ((0.0, 15.0), (34.0, 38.0)))
                rec["critical"] = _critical_dump(cand_dir / "frames.csv", evidence.stamps, CRITICAL_SECONDS)
            rows_out.append(rec)

            print(
                f"  [V0.2.6 {cfg_name}] 1st={rec['first_visible_s']}s | Vis={rec['visible_lines_pct']}% | "
                f"MeanVis={rec['mean_visible_lines']} | LOST={rec['tracking_lost_pct']}% | "
                f"Disap={rec['total_disappearances']} | Trajs={rec['trajectory_switches']} | "
                f"IDlife={rec['mean_line_id_life_s']}s | RollP95={rec['roll_p95_deg']}deg | "
                f"Obst={rec['obstacle_overlay_pct']}% | DriftP95={rec['line_drift_m_p95']}m | FPS={rec['augmented_fps']}",
                flush=True,
            )
            if "segments" in rec:
                for seg in rec["segments"]:
                    print(f"    Seg {seg['segment']}: vis={seg['vis_pct']}% mean={seg['mean_lines']} lost={seg['lost_pct']}% no_floor={seg['no_floor_pct']}%", flush=True)
            if "critical" in rec:
                for c in rec["critical"]:
                    print(f"    t={c['target_s']:5.2f}s (real={c['t_s']:5.2f}s): st={c['status']:13s} rsn={c['reason']:24s} trk={c['tracking']:8s} vis={c['visible']} roll={c['roll_deg']} yaw={c['yaw_deg']} hdg={c['heading_deg']}", flush=True)

            if not args.no_media:
                _render_streaming(
                    case_name,
                    evidence,
                    v025_dir,
                    "V0.2.5",
                    cand_dir,
                    "V0.2.6",
                    details_25 or details_cand,
                    details_cand,
                    cand_dir,
                    render_videos=not args.no_video,
                )

    write_json(camp_dir / "summary.json", {"campaign": args.campaign, "rows": rows_out})


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--in-container", action="store_true")
    parser.add_argument("--campaign", default="iter1")
    parser.add_argument("--cases", nargs="+", default=DEFAULT_CASES)
    parser.add_argument("--configs", nargs="+", default=["v026_cand"])
    parser.add_argument("--matrix", type=Path, default=ROOT / "research/v026/matrix_v026.json")
    parser.add_argument("--export-dir", type=Path, default=None)
    parser.add_argument("--no-video", action="store_true")
    parser.add_argument("--no-media", action="store_true")
    args = parser.parse_args()
    if args.in_container:
        run_container(args)
    else:
        run_host(args)


if __name__ == "__main__":
    main()

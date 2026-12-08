"""Herramienta CLI de reproducción offline de sesiones grabadas para ANDA V0.3.0 / V0.3.1."""

from __future__ import annotations

import argparse
from collections import Counter
from dataclasses import asdict
import json
import os
from pathlib import Path
from typing import List, Optional

import cv2

from anda_ar_v03.benchmark_v031 import evaluate_spatial_session, format_report_text
from anda_ar_v03.calibration import load_calibration_config
from anda_ar_v03.dev_dashboard import compose_dev_dashboard
from anda_ar_v03.gait_engine import GaitEngine
from anda_ar_v03.session_io import SessionPlayer


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Reproductor offline de sesiones ANDA V0.3.0 / V0.3.1")
    parser.add_argument("session_dir", type=Path, help="Carpeta con poses.jsonl, frames.jsonl y rgb/")
    parser.add_argument(
        "--mode",
        choices=("ai_v030", "spatial_dev"),
        default="ai_v030",
        help="Modo de reproducción (ai_v030 o spatial_dev sin IA)",
    )
    parser.add_argument(
        "--calibration",
        type=Path,
        default=Path("/Volumes/HumanDev/ANDA-ROS-AR/config/v030/viture_calibration.yaml"),
    )
    parser.add_argument(
        "--models-dir",
        type=str,
        default=os.environ.get("ANDA_MODELS_DIR", "/Volumes/HumanDev/anda_env/models"),
    )
    parser.add_argument("--model", type=str, default="auto")
    parser.add_argument("--eye-height", type=float, default=-1.0)
    parser.add_argument("--calib-at-s", type=float, default=None, help="[spatial_dev] Segundo para simular calibración [C]")
    parser.add_argument("--wait-calib", action="store_true", help="[spatial_dev] Esperar calibración manual")
    parser.add_argument("--lock-heading", action="store_true", help="[spatial_dev] Bloquear orientación de pista")
    parser.add_argument("--grid", action="store_true", help="[spatial_dev] Mostrar rejilla del suelo")
    parser.add_argument("--save-video", type=Path, default=None)
    parser.add_argument("--save-snapshot", type=Path, default=None)
    parser.add_argument("--save-report", type=Path, default=None, help="[spatial_dev] Guardar reporte JSON")
    parser.add_argument("--headless", action="store_true", help="No abrir ventana OpenCV")
    parser.add_argument("--show", action="store_true", help="Mostrar Dev Viewer durante el replay")
    parser.add_argument("--max-frames", type=int, default=0)
    args = parser.parse_args(argv)

    calib = load_calibration_config(args.calibration)
    if args.eye_height > 0.2:
        calib.gait.eye_height_m = args.eye_height

    if args.mode == "spatial_dev":
        rep = evaluate_spatial_session(
            args.session_dir,
            calib=calib,
            calib_at_s=args.calib_at_s,
            auto_calibrate=not args.wait_calib,
            heading_mode="locked" if args.lock_heading else None,
            show_grid=args.grid,
            save_video=args.save_video,
            save_snapshot=args.save_snapshot,
            show=bool(args.show and not args.headless),
            max_frames=args.max_frames,
        )
        print(format_report_text(rep))
        if args.save_video is not None:
            print(f"Video saved  : {args.save_video}")
        if args.save_snapshot is not None:
            print(f"Snapshot     : {args.save_snapshot}")
        if args.save_report is not None:
            args.save_report.parent.mkdir(parents=True, exist_ok=True)
            args.save_report.write_text(json.dumps(asdict(rep), indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
            print(f"Report JSON  : {args.save_report}")
        return 0

    player = SessionPlayer(args.session_dir)
    engine = GaitEngine(calib, models_dir=args.models_dir, model_id=args.model, enable_perception=True)

    writer: Optional[cv2.VideoWriter] = None
    best_snapshot = None
    best_snapshot_score = -1.0
    last_dash = None

    pose_count = 0
    pose_stable_count = 0
    rgb_count = 0
    state_counts: Counter[str] = Counter()
    inf_ms_vals: List[float] = []
    sync_ms_vals: List[float] = []
    max_floor_area = 0.0

    t0_ns: Optional[int] = None
    last_perc_t_s = -1.0
    min_perc_dt = 1.0 / max(1.0, float(calib.gait.perception_target_fps))

    try:
        for kind, mono_ns, payload in player.iter_events():
            if t0_ns is None:
                t0_ns = mono_ns
            now_s = (mono_ns - t0_ns) * 1e-9

            if kind == "event":
                continue

            if kind == "pose":
                pose = payload.get("pose")
                if not pose or len(pose) != 7:
                    continue
                status = int(payload.get("status", 1))
                gen = int(payload.get("gen", 1))
                engine.ingest_gl_pose(pose, mono_ns, gen, status, now_s)
                pose_count += 1
                if status == 0:
                    pose_stable_count += 1
                continue

            bgr = player.load_frame_bgr(payload)
            if bgr is None:
                continue
            rgb_count += 1
            do_perc = last_perc_t_s < 0.0 or (now_s - last_perc_t_s) >= min_perc_dt
            updated = engine.process_rgb_frame(bgr, mono_ns, now_s, run_perception=do_perc)
            if updated:
                last_perc_t_s = now_s

            st = engine.step_plan(now_s)
            state_counts[st.state_code] += 1
            max_floor_area = max(max_floor_area, st.floor_area_m2)
            if updated:
                inf_ms_vals.append(st.inference_ms)
                if st.sync_error_ms is not None:
                    sync_ms_vals.append(st.sync_error_ms)

            dash = compose_dev_dashboard(engine, st, show_segmentation=True, recording=False)
            last_dash = dash
            score = (10.0 * st.active_lines) + st.floor_area_m2 + (0.5 if st.pose_status == 0 else 0.0)
            if score >= best_snapshot_score:
                best_snapshot_score = score
                best_snapshot = dash.copy()

            if args.save_video is not None:
                if writer is None:
                    args.save_video.parent.mkdir(parents=True, exist_ok=True)
                    h, w = dash.shape[:2]
                    fourcc = cv2.VideoWriter_fourcc(*"mp4v")
                    writer = cv2.VideoWriter(str(args.save_video), fourcc, 15.0, (w, h))
                writer.write(dash)

            if args.show and not args.headless:
                cv2.imshow("ANDA V0.3.0 Replay", dash)
                k = cv2.waitKey(30) & 0xFF
                if k in (27, ord("q"), ord("Q")):
                    break

            if args.max_frames > 0 and rgb_count >= args.max_frames:
                break
    finally:
        if writer is not None:
            writer.release()
        if args.show and not args.headless:
            cv2.destroyAllWindows()

    if args.save_snapshot is not None:
        snap = best_snapshot if best_snapshot is not None else last_dash
        if snap is not None:
            args.save_snapshot.parent.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(args.save_snapshot), snap)

    stable_pct = (100.0 * pose_stable_count / pose_count) if pose_count > 0 else 0.0
    mean_inf = (sum(inf_ms_vals) / len(inf_ms_vals)) if inf_ms_vals else 0.0
    mean_sync = (sum(sync_ms_vals) / len(sync_ms_vals)) if sync_ms_vals else 0.0
    print("=== ANDA V0.3.0 Replay Summary ===")
    print(f"Session      : {args.session_dir}")
    print(f"Model        : {engine.active_model_id}")
    print(f"Poses        : {pose_count} (stable={pose_stable_count}, {stable_pct:.1f}%)")
    print(f"RGB frames   : {rgb_count} (perception_updates={len(inf_ms_vals)})")
    print(f"Mean inf / sync : {mean_inf:.1f} ms / {mean_sync:.1f} ms")
    print(f"Max floor    : {max_floor_area:.2f} m2")
    print(f"States       : {dict(state_counts)}")
    if args.save_video is not None:
        print(f"Video saved  : {args.save_video}")
    if args.save_snapshot is not None:
        print(f"Snapshot     : {args.save_snapshot}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

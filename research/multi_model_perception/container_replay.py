#!/usr/bin/env python3
"""Ejecutor dentro del contenedor Jazzy para Replay/Dataset Lab + captura de paneles diagnósticos."""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import sys
import time
from typing import Any, Dict, List, Optional, Tuple

import cv2
from cv_bridge import CvBridge
import numpy as np

THIS_DIR = Path(__file__).resolve().parent
REPO_ROOT = THIS_DIR.parents[1]
DATASET_LAB_SCRIPTS = Path("/dataset-lab-scripts")
PERCEPTION_SRC = REPO_ROOT / "src" / "anda_ar_perception"

for p in (str(DATASET_LAB_SCRIPTS), str(PERCEPTION_SRC)):
    if p not in sys.path:
        sys.path.insert(0, p)

from anda_ar_perception.segmenter import render_segmentation_rgb  # noqa: E402
from replay_lab.bag import IMAGE, INFO, Playback, replay_node, spin_until  # noqa: E402
from replay_lab.compare import AugmentedVideo, build_info, file_hash, launch_pipeline  # noqa: E402
from replay_lab.evaluate import evaluate  # noqa: E402
from replay_lab.metrics import Samples, stamp_ns  # noqa: E402
from replay_lab.report import export_comparison, export_frames  # noqa: E402


class DiagnosticRecorder(Samples):
    """Extiende Samples para capturar fotogramas clave (RGB | Máscara IA | AR V0.2) sin frenar el replay."""

    def __init__(self, node, video: Optional[AugmentedVideo], total_frames: int, case_name: str) -> None:
        super().__init__(node, video)
        self.case_name = case_name
        self.diag_bridge = CvBridge()
        self.frame_index_by_stamp: Dict[int, int] = {}
        self.target_slots: List[Tuple[str, int]] = [
            (f"slot_{int(round(frac * 100)):03d}", int(round(frac * max(1, total_frames - 1))))
            for frac in (0.15, 0.35, 0.55, 0.75, 0.90)
        ]
        self._latest_mask: Optional[Tuple[int, np.ndarray]] = None
        self._mask_by_stamp: Dict[int, np.ndarray] = {}
        self._raw_cache: Dict[int, np.ndarray] = {}
        self._aug_cache: Dict[int, np.ndarray] = {}
        self._captured_slots: Dict[str, Dict[str, Any]] = {}
        self._recent_stamps: List[int] = []

        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image

        self.extra_subs = [
            node.create_subscription(Image, "/anda/semantic_mask", self.on_mask, qos_profile_sensor_data),
        ]

    def on_input(self, message, now) -> None:
        super().on_input(message, now)
        idx = len(self.sent) - 1
        s_ns = stamp_ns(message)
        self.frame_index_by_stamp[s_ns] = idx
        bgr = self.diag_bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
        self._raw_cache[s_ns] = bgr
        self._recent_stamps.append(s_ns)
        # Limitar memoria manteniendo los slots capturados y una ventana deslizante de 20 frames recientes
        while len(self._recent_stamps) > 20:
            old_s = self._recent_stamps.pop(0)
            if not self._stamp_is_referenced(old_s):
                self._raw_cache.pop(old_s, None)
                self._aug_cache.pop(old_s, None)
                self._mask_by_stamp.pop(old_s, None)

    def _stamp_is_referenced(self, s_ns: int) -> bool:
        return any(slot.get("stamp_ns") == s_ns for slot in self._captured_slots.values())

    def on_mask(self, message) -> None:
        s_ns = stamp_ns(message)
        mask = self.diag_bridge.imgmsg_to_cv2(message, desired_encoding="mono8")
        self._latest_mask = (s_ns, mask)
        self._mask_by_stamp[s_ns] = mask

    def _resolve_mask_for_stamp(self, s_ns: int) -> Optional[np.ndarray]:
        if s_ns in self._mask_by_stamp:
            return self._mask_by_stamp[s_ns].copy()
        prior = [st for st in self._mask_by_stamp if st <= s_ns]
        if prior:
            return self._mask_by_stamp[max(prior)].copy()
        if self._latest_mask is not None:
            return self._latest_mask[1].copy()
        return None

    def on_augmented(self, message) -> None:
        super().on_augmented(message)
        s_ns = stamp_ns(message)
        idx = self.frame_index_by_stamp.get(s_ns, -1)
        aug_bgr = self.diag_bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
        self._aug_cache[s_ns] = aug_bgr
        if s_ns in self._raw_cache:
            for slot_tag, target_idx in self.target_slots:
                if slot_tag not in self._captured_slots and idx >= target_idx:
                    self._captured_slots[slot_tag] = {
                        "tag": slot_tag,
                        "frame_idx": idx,
                        "stamp_ns": s_ns,
                        "mask": self._resolve_mask_for_stamp(s_ns),
                    }

    def finalize_trigger_keyframes(self, rows: List[Dict[str, Any]]) -> None:
        # 1. Primer frame en LOST (si existe en caché reciente)
        for row in rows:
            v02 = row.get("v02") or {}
            s_ns = row["stamp_ns"]
            if v02.get("tracking_state") == "LOST" and s_ns in self._raw_cache and s_ns in self._aug_cache:
                if "trigger_first_lost" not in self._captured_slots:
                    self._captured_slots["trigger_first_lost"] = {
                        "tag": "trigger_first_lost",
                        "frame_idx": row["frame"],
                        "stamp_ns": s_ns,
                        "mask": self._resolve_mask_for_stamp(s_ns),
                    }
                break

        # 2. En escena negativa eth-light, capturar el primer frame con más líneas visibles (si hay)
        if self.case_name == "eth-light":
            best_row = None
            for row in rows:
                v02 = row.get("v02") or {}
                s_ns = row["stamp_ns"]
                if v02.get("visible_lines", 0) > 0 and s_ns in self._raw_cache and s_ns in self._aug_cache:
                    if best_row is None or v02.get("visible_lines", 0) > (best_row.get("v02") or {}).get("visible_lines", 0):
                        best_row = row
            if best_row is not None:
                s_ns = best_row["stamp_ns"]
                self._captured_slots["trigger_neg_fp_lines"] = {
                    "tag": "trigger_neg_fp_lines",
                    "frame_idx": best_row["frame"],
                    "stamp_ns": s_ns,
                    "mask": self._resolve_mask_for_stamp(s_ns),
                }

    def save_keyframe_panels(self, out_dir: Path, rows: List[Dict[str, Any]], label: str) -> List[str]:
        out_dir.mkdir(parents=True, exist_ok=True)
        row_by_stamp = {row["stamp_ns"]: row for row in rows}
        saved: List[str] = []

        for tag, slot in sorted(self._captured_slots.items()):
            s_ns = slot["stamp_ns"]
            raw_bgr = self._raw_cache.get(s_ns)
            aug_bgr = self._aug_cache.get(s_ns)
            if raw_bgr is None or aug_bgr is None:
                continue
            mask = slot.get("mask")
            if mask is None:
                mask = self._mask_by_stamp.get(s_ns)
            row = row_by_stamp.get(s_ns, {})
            v02 = row.get("v02") or {}
            perc = row.get("perception") or {}

            h, w = raw_bgr.shape[:2]
            if mask is not None and mask.shape[:2] == (h, w):
                raw_rgb = cv2.cvtColor(raw_bgr, cv2.COLOR_BGR2RGB)
                seg_rgb = render_segmentation_rgb(
                    frame_rgb=raw_rgb,
                    mask=mask,
                    overlay_alpha=0.55,
                    mirror=False,
                    show_legend=True,
                    show_hud=False,
                )
                seg_bgr = cv2.cvtColor(seg_rgb, cv2.COLOR_RGB2BGR)
            else:
                seg_bgr = np.zeros_like(raw_bgr)
                cv2.putText(seg_bgr, "Sin mascara IA", (20, h // 2), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (220, 220, 220), 2)

            panel = np.hstack([raw_bgr, seg_bgr, aug_bgr])
            footer_h = 34
            canvas = np.zeros((panel.shape[0] + footer_h, panel.shape[1], 3), dtype=np.uint8)
            canvas[: panel.shape[0]] = panel
            floor_pct = float(v02.get("floor_ratio", 0.0) or 0.0) * 100.0
            info_text = (
                f"{self.case_name} | {label} | frame={slot['frame_idx']} | "
                f"state={v02.get('tracking_state', '?')} status={v02.get('status', '?')} | "
                f"floor={floor_pct:.1f}% vis_lines={v02.get('visible_lines', '?')} "
                f"inliers={v02.get('inliers', '?')} inf={perc.get('inference_ms', '?')}ms"
            )
            cv2.putText(canvas, info_text, (10, panel.shape[0] + 23), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (240, 240, 240), 1, cv2.LINE_AA)

            out_path = out_dir / f"{tag}.png"
            cv2.imwrite(str(out_path), canvas)
            saved.append(str(out_path))
        return saved


def build_failure_diagnosis(
    case_name: str,
    summary: Dict[str, Any],
    dataset_run: Optional[Dict[str, Any]],
    rows: List[Dict[str, Any]],
) -> Dict[str, Any]:
    v02_rows = [r["v02"] for r in rows if r.get("v02")]
    mean_sync_hits = max((r.get("ai_sync_hits", 0) for r in v02_rows), default=0)
    mean_sync_misses = max((r.get("ai_sync_misses", 0) for r in v02_rows), default=0)

    floor_mean = summary.get("floor_ratio_mean") or 0.0
    vis_pct = summary.get("visible_lines_pct") or 0.0
    lost_pct = summary.get("tracking_lost_pct") or 0.0
    toggle_pct = summary.get("visible_toggle_pct") or 0.0
    inliers_mean = summary.get("inliers_mean") or 0.0
    reproj_p95 = summary.get("tracker_reprojection_p95_px") or 0.0
    mask_age_p95 = summary.get("mask_capture_age_p95_ms") or 0.0

    occluded_pct = (dataset_run or {}).get("occluded_pixel_pct")
    drift_p95 = (dataset_run or {}).get("line_drift_m_p95")
    cam_err_p95 = (dataset_run or {}).get("camera_horizontal_error_m_p95")

    causes: List[str] = []
    if case_name == "eth-light":
        if floor_mean >= 0.06 or vis_pct > 5.0:
            causes.append("segmentation_false_positive_floor_on_desk")
        if lost_pct > 25.0:
            causes.append("tracking_loss_low_light_and_nonfloor")
    else:
        if floor_mean < 0.12:
            causes.append("segmentation_low_floor_coverage")
        if occluded_pct is not None and occluded_pct >= 5.0:
            causes.append("segmentation_floor_fp_on_obstacle_or_person")
        if lost_pct > 10.0 or (inliers_mean < 12.0 and lost_pct > 0.0) or reproj_p95 > 4.0:
            causes.append("tracking_instability_or_loss")
        if cam_err_p95 is not None and cam_err_p95 > 0.80:
            causes.append("geometry_camera_pose_or_init_mismatch")
        if drift_p95 is not None and drift_p95 > 0.15:
            causes.append("geometry_line_anchoring_drift")
        if floor_mean >= 0.15 and lost_pct < 10.0 and (vis_pct < 50.0 or toggle_pct > 8.0):
            causes.append("planner_or_sync_clipping_instability")
        if mask_age_p95 > 600.0 or (mean_sync_misses > mean_sync_hits and mean_sync_misses > 5):
            causes.append("perception_latency_or_sync_backlog")

    return {
        "case": case_name,
        "causes_detected": causes,
        "signals": {
            "floor_ratio_mean": floor_mean,
            "visible_lines_pct": vis_pct,
            "visible_toggle_pct": toggle_pct,
            "tracking_lost_pct": lost_pct,
            "inliers_mean": inliers_mean,
            "tracker_reprojection_p95_px": reproj_p95,
            "mask_capture_age_p95_ms": mask_age_p95,
            "ai_sync_hits": mean_sync_hits,
            "ai_sync_misses": mean_sync_misses,
            "occluded_pixel_pct": occluded_pct,
            "line_drift_m_p95": drift_p95,
            "camera_horizontal_error_m_p95": cam_err_p95,
        },
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--run-label", required=True)
    parser.add_argument("--case-name", required=True)
    parser.add_argument("--plane-json", type=Path, default=None)
    parser.add_argument("--domain", type=int, default=93)
    parser.add_argument("--rate", type=float, default=1.0)
    parser.add_argument("--wait", type=float, default=20.0)
    parser.add_argument("--drain", type=float, default=1.0)
    parser.add_argument("--video", action="store_true")
    parser.add_argument("--launch-arg", action="append", default=[])
    args = parser.parse_args()

    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    environment = {**os.environ, "ROS_DOMAIN_ID": str(args.domain)}

    topics = {"/camera/image_raw": IMAGE, "/camera/camera_info": INFO}
    with replay_node(args.domain) as node:
        spin_until(node, time.monotonic() + 0.3)
        reader = Playback(node, args.bag, topics).open()
        try:
            metadata = reader.get_metadata()
        finally:
            reader.close()

    bag_root = args.bag if args.bag.is_dir() else args.bag.parent
    recording = {
        "storage_sha256": [file_hash(bag_root / path) for path in metadata.relative_file_paths],
        "topics": {"image": "/camera/image_raw", "info": "/camera/camera_info"},
        "rate": args.rate,
    }
    frames = next(
        t.message_count for t in metadata.topics_with_message_count if t.topic_metadata.name == "/camera/image_raw"
    )
    seconds = metadata.duration.nanoseconds / 1e9
    fps = (frames - 1) / seconds * args.rate if frames > 1 and seconds > 0 else 10.0

    args.out.mkdir(parents=True, exist_ok=True)
    profile_dir = args.out / args.run_label
    profile_dir.mkdir(parents=True, exist_ok=True)

    command = [
        "ros2",
        "launch",
        "anda_ar_v02",
        "anda_v02.launch.py",
        "profile:=pc",
        "start_camera:=false",
        "gui:=false",
        "reference_geometry:=true",
        "models_dir:=/ai-lab-onnx",
        *args.launch_arg,
    ]
    video_path = profile_dir / "augmented.avi"
    video = AugmentedVideo(video_path, fps) if args.video else None
    run_doc: Dict[str, Any] = {
        "label": args.run_label,
        "profile": args.run_label,
        "command": command,
        "build": build_info(),
        "summary": {},
    }
    rows: List[Dict[str, Any]] = []
    saved_keyframes: List[str] = []

    try:
        with replay_node(args.domain) as node:
            playback = Playback(node, args.bag, topics)
            reader = playback.open()
            recorder = DiagnosticRecorder(node, video, frames, args.case_name)
            with launch_pipeline(command, environment, profile_dir / "launch.log") as proc:
                def check():
                    code = proc.poll()
                    if code is not None:
                        raise RuntimeError(f"Launch terminó con código {code}. Ver {profile_dir / 'launch.log'}")

                playback.wait_for_camera_consumers(2, args.wait, check)
                deadline = time.monotonic() + args.wait
                while not recorder.ready():
                    check()
                    if time.monotonic() >= deadline:
                        raise RuntimeError(f"Timeout esperando tópicos ANDA. Ver {profile_dir / 'launch.log'}")
                    spin_until(node, time.monotonic() + 0.1)

                playback.run(reader, args.rate, recorder.on_input, check)
                spin_until(node, time.monotonic() + args.drain, check)
                check()
                rows, summary = recorder.results()
                recorder.finalize_trigger_keyframes(rows)
                run_doc["summary"] = summary
                export_frames(profile_dir / "frames.csv", rows)
                saved_keyframes = recorder.save_keyframe_panels(profile_dir / "keyframes", rows, args.run_label)
    except (RuntimeError, ValueError, OSError) as exc:
        run_doc["error"] = str(exc)
    finally:
        if video is not None:
            video.close()
            run_doc["summary"].update(video_frames=video.frames, video_fps=fps)

    export_comparison(args.out, recording, [run_doc])

    dataset_run = None
    if not run_doc.get("error"):
        plane_payload = None
        if args.plane_json is not None and args.plane_json.is_file():
            plane_payload = json.loads(args.plane_json.read_text(encoding="utf-8"))
        doc = evaluate(args.bag, args.out, plane_payload)
        if doc.get("runs"):
            dataset_run = doc["runs"][0]

    diagnosis = build_failure_diagnosis(args.case_name, run_doc.get("summary", {}), dataset_run, rows)
    diagnosis["saved_keyframes"] = saved_keyframes
    if args.video:
        diagnosis["video_path"] = str(video_path)
    (profile_dir / "diagnosis.json").write_text(json.dumps(diagnosis, indent=2) + "\n", encoding="utf-8")

    return 1 if run_doc.get("error") else 0


if __name__ == "__main__":
    raise SystemExit(main())

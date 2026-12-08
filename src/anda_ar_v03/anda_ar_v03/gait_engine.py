"""Núcleo unificado de percepción, memoria espacial y planificación de líneas para ANDA V0.3.0."""

from __future__ import annotations

from dataclasses import dataclass
import os
from pathlib import Path
import time
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np

from anda_ar_perception.model_registry import resolve_perception_config
from anda_ar_perception.segmenter import OnnxSemanticSegmenter, SegmentationResult
from anda_ar_v02.adaptive_planner import AdaptiveLinePlanner, AnchoredLine, PlannerConfig
from anda_ar_v02.floor_memory import FloorMemoryGrid

from anda_ar_v03.calibration import AndaCalibrationConfig
from anda_ar_v03.pose_buffer import (
    GaitHeadingEstimator,
    PoseBuffer,
    PoseSample,
    compute_ground_homography_from_pose,
    gl_pose_to_ros,
    ros_point_to_gl,
    ros_quat_to_ypr_deg,
)


def resolve_v03_model_id(requested_model_id: str, models_dir: str | Path) -> Tuple[str, Optional[Path]]:
    """Elige el mejor modelo disponible en disco externo (1 solo modelo a la vez)."""
    mdir = Path(models_dir)
    req = (requested_model_id or "auto").strip().lower()
    if req != "auto":
        return req, None

    # Prioridad ECO: SegNeXt-Tiny FP32 (si fue copiado desde Fedora), luego SegFormer-B0 FP32, luego INT8.
    candidates = [
        ("segnext_tiny_fp32", mdir / "segnext_tiny_256x192_fp32.onnx"),
        ("segnext_tiny_fp32", mdir / "segnext_tiny_320x256_fp32.onnx"),
        ("segformer_b0_fp32", mdir / "segformer-b0-ade20k-fp32.onnx"),
        ("segformer_b0_int8", mdir / "segformer-b0-ade20k-int8.onnx"),
    ]
    for model_id, path in candidates:
        if path.is_file():
            return model_id, path
    return "segformer_b0_fp32", None


@dataclass
class EngineStatus:
    state_code: str  # "ACTIVE" | "NO_SAFE_FLOOR" | "WAITING_PERCEPTION" | "TRACKING_LOST"
    recenter_gen: int
    pose_status: int
    pos_ros: Tuple[float, float, float]
    ypr_deg: Tuple[float, float, float]
    walk_heading_deg: Optional[float]
    is_walking: bool
    eye_height_m: float
    z_floor_m: Optional[float]
    model_id: str
    inference_ms: float
    perception_hz: float
    sync_error_ms: Optional[float]
    floor_area_m2: float
    blocked_area_m2: float
    active_lines: int
    quads_gl: List[List[float]]
    lines_snapshot: List[AnchoredLine]


class GaitEngine:
    """Pipeline puro (sin ROS) para vivo y replay offline sobre pose 6DoF Carina + RGB."""

    def __init__(
        self,
        calib: AndaCalibrationConfig,
        models_dir: Optional[str | Path] = None,
        model_id: Optional[str] = None,
        enable_perception: bool = True,
        segmenter: Optional[OnnxSemanticSegmenter] = None,
    ) -> None:
        self.calib = calib
        self.models_dir = str(
            models_dir or os.environ.get("ANDA_MODELS_DIR", "/Volumes/HumanDev/anda_env/models")
        )
        req_model = model_id or calib.gait.model_id

        self.segmenter: Optional[OnnxSemanticSegmenter] = segmenter
        self.active_model_id: str = req_model
        if self.segmenter is None and enable_perception:
            chosen_id, chosen_path = resolve_v03_model_id(req_model, self.models_dir)
            in_w, in_h = (320, 256) if "320x256" in str(chosen_path or "") else (256, 192)
            cfg = resolve_perception_config(
                model_id=chosen_id,
                model_path=str(chosen_path) if chosen_path is not None else "",
                models_dir=self.models_dir,
                input_width=in_w,
                input_height=in_h,
                intra_op_threads=calib.gait.intra_op_threads,
            )
            self.segmenter = OnnxSemanticSegmenter(config=cfg)
            self.active_model_id = cfg.spec.model_id
        elif self.segmenter is not None:
            self.active_model_id = self.segmenter.spec.model_id

        self.pose_buffer = PoseBuffer(max_age_s=2.5, max_samples=360)
        self.memory = FloorMemoryGrid(resolution_m=0.05, size_cells=200)
        self.heading_est = GaitHeadingEstimator()

        g = calib.gait
        self.planner = AdaptiveLinePlanner(
            PlannerConfig(
                target_length_m=g.target_length_m,
                min_length_m=g.min_length_m,
                max_length_m=g.max_length_m,
                target_thickness_cm=g.thickness_cm,
                spacing_m=g.step_spacing_m,
                max_lines=g.max_lines,
                start_dist_m=g.start_dist_m,
                max_range_m=g.max_range_m,
            )
        )

        self.eye_height_m: float = float(g.eye_height_m)
        self.recenter_gen: int = 0
        self.z_floor_m: Optional[float] = None

        self._latest_pose_wall_s: float = 0.0
        self._last_perc_wall_s: float = 0.0
        self._last_inf_ms: float = 0.0
        self._last_sync_ms: Optional[float] = None
        self._perc_ema_hz: float = 0.0
        self._last_perc_done_s: Optional[float] = None

        self.latest_rgb_bgr: Optional[np.ndarray] = None
        self.latest_rgb_mono_ns: int = 0
        self.latest_seg: Optional[SegmentationResult] = None
        self.latest_seg_pose: Optional[Tuple[np.ndarray, np.ndarray]] = None

        self._t_glasses_rgb = calib.rgb_extrinsic.translation_m
        self._r_glasses_rgb = calib.rgb_extrinsic.rotation_matrix()

    def set_eye_height(self, eye_height_m: float) -> None:
        new_h = float(np.clip(eye_height_m, 0.40, 2.30))
        delta = new_h - self.eye_height_m
        self.eye_height_m = new_h
        if self.z_floor_m is not None:
            self.z_floor_m -= delta

    def reset_world_anchor(self, pos_ros: np.ndarray, head_fwd_xy: np.ndarray, recenter_gen: int) -> None:
        self.recenter_gen = int(recenter_gen)
        self.z_floor_m = float(pos_ros[2]) - self.eye_height_m
        span = self.memory.size_cells * self.memory.resolution_m
        self.memory.reset(origin_x=float(pos_ros[0]) - 0.5 * span, origin_y=float(pos_ros[1]) - 0.5 * span)
        self.planner.reset()
        self.heading_est.reset(head_fwd_xy)
        self.latest_seg = None
        self.latest_seg_pose = None
        self._last_perc_wall_s = 0.0

    def ingest_gl_pose(
        self,
        pose_gl_7: List[float],
        mono_ns: int,
        recenter_gen: int,
        status: int,
        now_s: float,
    ) -> PoseSample:
        pos_ros, quat_ros = gl_pose_to_ros(pose_gl_7)
        sample = PoseSample(
            mono_ns=int(mono_ns),
            recenter_gen=int(recenter_gen),
            status=int(status),
            pos_ros=pos_ros,
            quat_ros_xyzw=quat_ros,
        )
        self.pose_buffer.push(sample)
        self._latest_pose_wall_s = float(now_s)

        if int(status) == 0 and (int(recenter_gen) != self.recenter_gen or self.z_floor_m is None):
            geom = compute_ground_homography_from_pose(
                pos_ros, quat_ros, float(pos_ros[2]) - self.eye_height_m,
                self._t_glasses_rgb, self._r_glasses_rgb,
            )
            fwd_xy = geom[3] if geom is not None else np.array([1.0, 0.0], dtype=np.float64)
            self.reset_world_anchor(pos_ros, fwd_xy, recenter_gen)

        return sample

    def compute_perception_update(
        self,
        proc_bgr: np.ndarray,
        capture_mono_ns: int,
        synced_pose: Tuple[np.ndarray, np.ndarray, float],
    ) -> Optional[Tuple[SegmentationResult, Tuple[np.ndarray, np.ndarray], float, np.ndarray, object]]:
        """Ejecuta inferencia ONNX y proyección de rejilla sin mutar la memoria (apto fuera de lock)."""
        if self.segmenter is None or self.z_floor_m is None:
            return None
        pos_ros, quat_ros, sync_ms = synced_pose
        geom = compute_ground_homography_from_pose(
            pos_ros, quat_ros, self.z_floor_m, self._t_glasses_rgb, self._r_glasses_rgb
        )
        if geom is None:
            return None
        H_g2n, _, cam_xy, _, _ = geom

        seg = self.segmenter.segment(proc_bgr)
        ph, pw = proc_bgr.shape[:2]
        mask = seg.mask
        if mask.shape[:2] != (ph, pw):
            mask = cv2.resize(mask, (pw, ph), interpolation=cv2.INTER_NEAREST)

        K, D = self.calib.rgb_camera.intrinsics_for_size(pw, ph)
        proj = self.memory.compute_mask_projection(
            mask=mask,
            H_g2n_seg=H_g2n,
            K=K,
            D=D,
            floor_erode_px=3,
            obstacle_dilate_px=3,
            max_range_m=self.calib.gait.max_range_m + 0.6,
            min_grazing_deg=4.0,
        )
        return seg, (pos_ros, quat_ros), float(sync_ms), cam_xy, proj

    def apply_perception_update(
        self,
        update_pkg: Tuple[SegmentationResult, Tuple[np.ndarray, np.ndarray], float, np.ndarray, object],
        now_s: float,
    ) -> None:
        """Aplica rápidamente la proyección ya calculada sobre la memoria espacial."""
        seg, seg_pose, sync_ms, cam_xy, proj = update_pkg
        self.memory.maybe_recenter(cam_xy)
        self.memory.apply_mask_projection(proj, float(now_s))

        self.latest_seg = seg
        self.latest_seg_pose = seg_pose
        self._last_inf_ms = float(seg.inference_ms)
        self._last_sync_ms = float(sync_ms)
        self._last_perc_wall_s = float(now_s)
        if self._last_perc_done_s is not None and now_s > self._last_perc_done_s:
            inst_hz = 1.0 / (now_s - self._last_perc_done_s)
            self._perc_ema_hz = inst_hz if self._perc_ema_hz <= 0.0 else (0.7 * self._perc_ema_hz + 0.3 * inst_hz)
        self._last_perc_done_s = float(now_s)

    def process_rgb_frame(
        self,
        bgr: np.ndarray,
        capture_mono_ns: int,
        now_s: float,
        run_perception: bool = True,
    ) -> bool:
        """Procesa un fotograma RGB sincronizado por capture_mono_ns. Devuelve True si actualizó memoria."""
        pw = int(self.calib.gait.process_width)
        ph = int(self.calib.gait.process_height)
        if bgr.shape[1] != pw or bgr.shape[0] != ph:
            proc_bgr = cv2.resize(bgr, (pw, ph), interpolation=cv2.INTER_AREA)
        else:
            proc_bgr = bgr

        self.latest_rgb_bgr = proc_bgr
        self.latest_rgb_mono_ns = int(capture_mono_ns)

        if not run_perception or self.segmenter is None or self.z_floor_m is None:
            return False

        synced = self.pose_buffer.lookup(
            int(capture_mono_ns), expected_gen=self.recenter_gen if self.recenter_gen > 0 else None
        )
        if synced is None:
            return False
        pkg = self.compute_perception_update(proc_bgr, capture_mono_ns, synced)
        if pkg is None:
            return False
        self.apply_perception_update(pkg, now_s)
        return True

    def step_plan(self, now_s: float) -> EngineStatus:
        """Calcula las líneas transversales ancladas en el suelo o [] si no son confiables."""
        latest = self.pose_buffer.latest
        pose_fresh = latest is not None and (float(now_s) - self._latest_pose_wall_s) <= 0.35
        summary = self.memory.summary()
        floor_area = float(summary.get("free_area_m2", 0.0))
        cell_area = float(self.memory.resolution_m * self.memory.resolution_m)
        blocked_area = float(summary.get("blocked_cells", 0)) * cell_area

        if not pose_fresh or latest is None or latest.status != 0 or self.z_floor_m is None:
            return EngineStatus(
                state_code="TRACKING_LOST",
                recenter_gen=self.recenter_gen,
                pose_status=latest.status if latest is not None else 1,
                pos_ros=tuple(float(v) for v in latest.pos_ros) if latest is not None else (0.0, 0.0, 0.0),
                ypr_deg=ros_quat_to_ypr_deg(latest.quat_ros_xyzw) if latest is not None else (0.0, 0.0, 0.0),
                walk_heading_deg=self.heading_est.heading_deg,
                is_walking=False,
                eye_height_m=self.eye_height_m,
                z_floor_m=self.z_floor_m,
                model_id=self.active_model_id,
                inference_ms=self._last_inf_ms,
                perception_hz=self._perc_ema_hz,
                sync_error_ms=self._last_sync_ms,
                floor_area_m2=floor_area,
                blocked_area_m2=blocked_area,
                active_lines=0,
                quads_gl=[],
                lines_snapshot=[],
            )

        ypr = ros_quat_to_ypr_deg(latest.quat_ros_xyzw)
        geom = compute_ground_homography_from_pose(
            latest.pos_ros, latest.quat_ros_xyzw, self.z_floor_m, self._t_glasses_rgb, self._r_glasses_rgb
        )
        head_fwd_xy = geom[3] if geom is not None else np.array([1.0, 0.0], dtype=np.float64)
        walk_xy = self.heading_est.update(latest.pos_ros[:2], head_fwd_xy, float(now_s), True)

        perc_fresh = self._last_perc_wall_s > 0.0 and (float(now_s) - self._last_perc_wall_s) <= 2.5
        if not perc_fresh:
            return EngineStatus(
                state_code="WAITING_PERCEPTION",
                recenter_gen=self.recenter_gen,
                pose_status=latest.status,
                pos_ros=tuple(float(v) for v in latest.pos_ros),
                ypr_deg=ypr,
                walk_heading_deg=self.heading_est.heading_deg,
                is_walking=self.heading_est.is_walking,
                eye_height_m=self.eye_height_m,
                z_floor_m=self.z_floor_m,
                model_id=self.active_model_id,
                inference_ms=self._last_inf_ms,
                perception_hz=self._perc_ema_hz,
                sync_error_ms=self._last_sync_ms,
                floor_area_m2=floor_area,
                blocked_area_m2=blocked_area,
                active_lines=0,
                quads_gl=[],
                lines_snapshot=[],
            )

        lines = self.planner.update(
            latest.pos_ros[:2],
            walk_xy,
            self.memory,
            float(now_s),
            structure_update=True,
            cam_height_m=float(latest.pos_ros[2] - self.z_floor_m),
            ref_camera_height_m=self.eye_height_m,
        )

        quads_gl: List[List[float]] = []
        z_fl = float(self.z_floor_m)
        for line in lines:
            if line.opacity <= 0.02:
                continue
            corners_xy = line.corners_xy()
            flat: List[float] = []
            for xy in corners_xy:
                gx, gy, gz = ros_point_to_gl((float(xy[0]), float(xy[1]), z_fl))
                flat.extend([round(gx, 4), round(gy, 4), round(gz, 4)])
            flat.append(round(float(line.opacity), 3))
            quads_gl.append(flat)

        state_code = "ACTIVE" if quads_gl else "NO_SAFE_FLOOR"
        return EngineStatus(
            state_code=state_code,
            recenter_gen=self.recenter_gen,
            pose_status=latest.status,
            pos_ros=tuple(float(v) for v in latest.pos_ros),
            ypr_deg=ypr,
            walk_heading_deg=self.heading_est.heading_deg,
            is_walking=self.heading_est.is_walking,
            eye_height_m=self.eye_height_m,
            z_floor_m=self.z_floor_m,
            model_id=self.active_model_id,
            inference_ms=self._last_inf_ms,
            perception_hz=self._perc_ema_hz,
            sync_error_ms=self._last_sync_ms,
            floor_area_m2=floor_area,
            blocked_area_m2=blocked_area,
            active_lines=len(quads_gl),
            quads_gl=quads_gl,
            lines_snapshot=list(lines),
        )

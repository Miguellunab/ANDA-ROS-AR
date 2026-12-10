"""Nodo ROS 2 principal de ANDA V0.2.2: anclaje visual sin ArUco con pipeline desacoplado."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import json
import math
import os
import threading
import time
from typing import Any, Deque, Dict, List, Optional, Tuple

import cv2
from cv_bridge import CvBridge
import numpy as np
import psutil
from rcl_interfaces.msg import (
    FloatingPointRange,
    IntegerRange,
    ParameterDescriptor,
    SetParametersResult,
)
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from std_srvs.srv import Trigger

from anda_ar_lines.proyeccion_ar import compute_frustum_tangents, parse_hex_color_bgr
from anda_ar_perception.taxonomy import CLASS_FLOOR, CLASS_OBSTACLE, CLASS_PERSON
from anda_ar_v02.adaptive_planner import AdaptiveLinePlanner, AnchoredLine, PlannerConfig
from anda_ar_v02.fast_pose_ros import FastPosePath
from anda_ar_v02.floor_memory import FloorMemoryGrid
from anda_ar_v02.floor_tracker import FloorTracker, TrackingSnapshot
from anda_ar_v02.ground_geometry import (
    HomographyHistory,
    InitialCalibration,
    compute_frame_homography_px,
    estimate_camera_ground_pose,
    extract_camera_angles_deg,
    project_ground_points_to_px,
    warp_binary_mask_between_frames,
)
from anda_ar_v02.v02_renderer import (
    build_perception_masks,
    compose_v02_debug_view_rgb,
    render_memory_map_bgr,
    render_tracking_debug_bgr,
    render_v02_augmented_frame,
)

_PARALLAX_ERODE_KERNEL = np.ones((3, 3), dtype=np.uint8)


def _float_desc(description: str, min_val: float, max_val: float) -> ParameterDescriptor:
    return ParameterDescriptor(
        description=description,
        floating_point_range=[FloatingPointRange(from_value=float(min_val), to_value=float(max_val))],
    )


def _int_desc(description: str, min_val: int, max_val: int) -> ParameterDescriptor:
    return ParameterDescriptor(
        description=description,
        integer_range=[IntegerRange(from_value=int(min_val), to_value=int(max_val), step=1)],
    )


def _stamp_to_ns(stamp) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def _mask_ages_ms(
    now_s: float, frame_stamp_ns: int, rx_mono: Optional[float], mask_stamp_ns: int,
) -> Tuple[Optional[float], Optional[float]]:
    rx_age = (now_s - rx_mono) * 1000.0 if rx_mono is not None else None
    capture_age = None
    if frame_stamp_ns >= mask_stamp_ns > 0:
        capture_age = (frame_stamp_ns - mask_stamp_ns) * 1e-6
    return rx_age, capture_age


def _angle_diff_deg(a: float, b: float) -> float:
    return abs((float(a) - float(b) + 180.0) % 360.0 - 180.0)


@dataclass
class _SyncedPerceptionBundle:
    raw_mask: np.ndarray
    safe_seg_u8: np.ndarray
    floor_seed_u8: Optional[np.ndarray]
    H_g2n_seg: np.ndarray
    H_n2g_seg: np.ndarray
    cam_xy_seg: Optional[np.ndarray]
    yaw_deg_seg: Optional[float]
    stamp_ns: int
    rx_mono: float
    hard_blocked_u8: Optional[np.ndarray] = None


def _build_hard_blocked_u8(raw_mask: np.ndarray, obs_dilate_px: int) -> np.ndarray:
    hard = ((raw_mask == CLASS_OBSTACLE) | (raw_mask == CLASS_PERSON)).astype(np.uint8)
    if obs_dilate_px > 0 and np.any(hard):
        k = cv2.getStructuringElement(
            cv2.MORPH_ELLIPSE, (2 * int(obs_dilate_px) + 1, 2 * int(obs_dilate_px) + 1),
        )
        hard = cv2.dilate(hard, k, borderType=cv2.BORDER_CONSTANT, borderValue=0)
    return np.where(hard > 0, np.uint8(255), np.uint8(0))


class AndaV02Node(Node):
    """Integra seguimiento visual en suelo, memoria espacial, planificación adaptativa y render AR."""

    _STATIC_PARAMS = frozenset(
        {
            "image_topic",
            "camera_info_topic",
            "semantic_mask_topic",
            "segmentation_image_topic",
            "debug_fps",
            "plan_map_size_px",
            "fast_pose",
            "fast_camera_frame",
            "fast_imu_frame",
            "fast_imu_topic",
            "fast_imu_to_camera_xyzw",
        }
    )

    def __init__(self) -> None:
        super().__init__("anda_v02")
        cv2.setNumThreads(1)

        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/camera_info")
        self.declare_parameter("semantic_mask_topic", "/anda/semantic_mask")
        self.declare_parameter("segmentation_image_topic", "/anda/image_segmentation")

        self.declare_parameter("fast_pose", False)
        self.declare_parameter("fast_camera_frame", "camera_optical_frame")
        self.declare_parameter("fast_imu_frame", "camera_optical_frame")
        self.declare_parameter("fast_imu_topic", "/anda/replay/imu")
        self.declare_parameter("fast_imu_to_camera_xyzw", "[0,0,0,1]")

        self.declare_parameter("camera_height_m", 1.20, _float_desc("Altura estimada de la cámara en m", 0.25, 3.0))
        self.declare_parameter("camera_pitch_deg", 30.0, _float_desc("Inclinación hacia abajo en grados", 5.0, 85.0))
        self.declare_parameter("camera_roll_deg", 0.0, _float_desc("Alabeo inicial en grados", -45.0, 45.0))
        self.declare_parameter("auto_pitch_estimation", True)

        self.declare_parameter("longitud_m", 0.72, _float_desc("Longitud transversal objetivo en m", 0.25, 2.5))
        self.declare_parameter("grosor_cm", 3.5, _float_desc("Grosor objetivo en cm", 2.0, 10.0))
        self.declare_parameter("separacion_m", 0.44, _float_desc("Separación longitudinal en m", 0.25, 1.5))
        self.declare_parameter("cantidad", 6, _int_desc("Cantidad máxima de líneas", 1, 15))
        self.declare_parameter("start_dist_m", 0.28, _float_desc("Distancia mínima inicial en m", 0.15, 1.5))
        self.declare_parameter("max_range_m", 4.20, _float_desc("Profundidad máxima de visualización en m", 1.2, 6.0))
        self.declare_parameter("adaptive_sizing", True)

        self.declare_parameter("mask_timeout_ms", 1200.0, _float_desc("Vigencia máxima de percepción en ms", 250.0, 10000.0))
        self.declare_parameter("min_floor_ratio", 0.045, _float_desc("Proporción mínima de suelo visible", 0.01, 0.50))
        self.declare_parameter("floor_erode_px", 3, _int_desc("Erosión de borde de suelo en px", 0, 20))
        self.declare_parameter("obstacle_dilate_px", 3, _int_desc("Dilatación de obstáculos en px", 0, 20))
        self.declare_parameter("unknown_dilate_px", 1, _int_desc("Dilatación de región desconocida en px", 0, 12))
        self.declare_parameter("strict_mask_clip", True)
        self.declare_parameter("cell_ttl_s", 8.0, _float_desc("Caducidad de celdas sin observar en s", 1.0, 60.0))

        self.declare_parameter("color", "#28dc28")
        self.declare_parameter("opacidad_pct", 72.0, _float_desc("Opacidad de líneas en %", 0.0, 100.0))
        self.declare_parameter("mirror", False)
        self.declare_parameter("reference_geometry", False)
        self.reference_geometry = bool(self.get_parameter("reference_geometry").value)
        self.declare_parameter("show_hud", True)
        self.declare_parameter("z_near_m", 0.08, _float_desc("Plano cercano mínimo en m", 0.02, 0.5))
        self.declare_parameter("subdivide_edges", 4, _int_desc("Subdivisiones por borde", 1, 24))
        self.declare_parameter("debug_fps", 6.0, _float_desc("Frecuencia de debug_view", 1.0, 30.0))
        self.declare_parameter("plan_map_size_px", 480, _int_desc("Tamaño del mapa superior en px", 320, 800))
        self.declare_parameter("publish_diag_masks", False)

        self.image_topic = str(self.get_parameter("image_topic").value)
        self.camera_info_topic = str(self.get_parameter("camera_info_topic").value)
        self.semantic_mask_topic = str(self.get_parameter("semantic_mask_topic").value)
        self.segmentation_image_topic = str(self.get_parameter("segmentation_image_topic").value)
        self.debug_fps = float(self.get_parameter("debug_fps").value)
        self.plan_map_size_px = int(self.get_parameter("plan_map_size_px").value)
        self.publish_diag_masks = bool(self.get_parameter("publish_diag_masks").value)

        self.tracker = FloorTracker(auto_pitch_estimation=True)
        self.memory = FloorMemoryGrid()
        self.planner = AdaptiveLinePlanner()
        self.homography_history = HomographyHistory(max_entries=160)

        self.color_hex = "#28dc28"
        self.color_bgr = (40, 220, 40)
        self.opacity = 0.72
        self.mirror = False
        self.show_hud = True
        self.z_near_m = 0.08
        self.subdivide_edges = 4
        self.mask_timeout_ms = 1200.0
        self.min_floor_ratio = 0.045
        self.floor_erode_px = 3
        self.obstacle_dilate_px = 3
        self.unknown_dilate_px = 1
        self.strict_mask_clip = True
        self.cell_ttl_s = 8.0

        self._state_lock = threading.Lock()
        self._memory_generation = 0
        self._mask_event = threading.Event()
        self._stop_event = threading.Event()
        self._pending_mask_item: Optional[Tuple[np.ndarray, int, float]] = None

        self._sync_params()
        self.add_on_set_parameters_callback(self._on_set_parameters)

        self.bridge = CvBridge()
        self.process = psutil.Process(os.getpid())
        self.process.cpu_percent(interval=None)

        self.K: Optional[np.ndarray] = None
        self._K_inv: Optional[np.ndarray] = None
        self.D: Optional[np.ndarray] = None
        self._calib_key: Optional[tuple] = None
        self._frustum_bounds: Optional[Tuple[float, float, float, float]] = None

        self._latest_raw_mask: Optional[np.ndarray] = None
        self._latest_raw_mask_stamp_ns: int = 0
        self._latest_raw_mask_frame = ""
        self._latest_raw_mask_rx_mono: Optional[float] = None
        self._latest_raw_mask_floor_ratio: float = 0.0

        self._synced_bundle: Optional[_SyncedPerceptionBundle] = None
        self._last_valid_H_g2n: Optional[np.ndarray] = None
        self._last_valid_H_n2g: Optional[np.ndarray] = None
        self._last_median_flow_px: float = 0.0
        self._last_plan_cam_xy: Optional[np.ndarray] = None
        self._last_plan_yaw_deg: Optional[float] = None
        self._needs_plan_update: bool = False
        self._last_structure_updated: bool = False
        self._world_reset_count: int = 0

        self._ai_sync_hits: int = 0
        self._ai_sync_misses: int = 0
        self._last_tracker_ms: float = 0.0
        self._last_planner_ms: Optional[float] = None
        self._last_render_ms: float = 0.0
        self._last_mask_capture_age_ms: Optional[float] = None

        self._last_bgr: Optional[np.ndarray] = None
        self._last_snap: Optional[TrackingSnapshot] = None
        self._last_safe_render_mask: Optional[np.ndarray] = None
        self._last_lines: List[AnchoredLine] = []
        self._last_status_code: str = "init"
        self._last_status_detail: str = "esperando_camara"
        self._last_visible_count: int = 0
        self._last_process_ms: float = 0.0
        self._last_mask_age_ms: Optional[float] = None
        self._last_log_state: Optional[Tuple[str, str]] = None
        self._latest_seg_msg: Optional[Image] = None
        self._frame_times: Deque[float] = deque(maxlen=30)

        sensor_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        info_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        aug_qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
        metrics_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)

        self._fast = FastPosePath(self, sensor_qos, metrics_qos) if self.get_parameter("fast_pose").value else None

        self.create_subscription(Image, self.image_topic, self._on_image, sensor_qos)
        self.create_subscription(CameraInfo, self.camera_info_topic, self._on_camera_info, info_qos)
        self.create_subscription(Image, self.semantic_mask_topic, self._on_semantic_mask, info_qos)
        self._segmentation_qos = info_qos
        self._segmentation_sub = None

        self.aug_pub = self.create_publisher(Image, "/anda/image_augmented", aug_qos)
        self.debug_view_pub = self.create_publisher(Image, "/anda/debug_view", info_qos)
        self.memory_map_pub = self.create_publisher(Image, "/anda/v02_memory_map", info_qos)
        self.tracking_debug_pub = self.create_publisher(Image, "/anda/v02_tracking_debug", info_qos)
        self.mem_floor_pub = self.create_publisher(Image, "/anda/v02_mem_floor_mask", info_qos)
        self.metrics_pub = self.create_publisher(String, "/anda/v02_metrics", metrics_qos)

        self.reset_srv = self.create_service(Trigger, "/anda/reset_v02", self._on_reset)
        self.create_timer(1.0 / max(1.0, self.debug_fps), self._on_debug_timer)

        self._perception_worker = threading.Thread(target=self._perception_worker_loop, daemon=True)
        self._perception_worker.start()

        self.get_logger().info(
            f"ANDA V0.2.7 listo (sin ArUco) | h={self.tracker.calibration.camera_height_m:.2f}m "
            f"pitch={self.tracker.calibration.camera_pitch_deg:.1f}deg | "
            f"L={self.planner.config.target_length_m:.2f}m sep={self.planner.config.spacing_m:.2f}m "
            f"grosor={self.planner.config.target_thickness_cm:.1f}cm | mirror={self.mirror}"
        )

    def _read_merged_params(self, overrides: Optional[Dict[str, Any]] = None) -> Dict[str, Any]:
        names = [
            "camera_height_m",
            "camera_pitch_deg",
            "camera_roll_deg",
            "auto_pitch_estimation",
            "longitud_m",
            "grosor_cm",
            "separacion_m",
            "cantidad",
            "start_dist_m",
            "max_range_m",
            "adaptive_sizing",
            "mask_timeout_ms",
            "min_floor_ratio",
            "floor_erode_px",
            "obstacle_dilate_px",
            "unknown_dilate_px",
            "strict_mask_clip",
            "cell_ttl_s",
            "color",
            "opacidad_pct",
            "mirror",
            "show_hud",
            "z_near_m",
            "subdivide_edges",
        ]
        vals = {p.name: p.value for p in self.get_parameters(names)}
        if overrides:
            vals.update(overrides)
        return vals

    def _sync_params(self, overrides: Optional[Dict[str, Any]] = None) -> None:
        cfg = self._read_merged_params(overrides)
        color_hex = str(cfg["color"])
        color_bgr = parse_hex_color_bgr(color_hex)

        calib = InitialCalibration(
            camera_height_m=float(cfg["camera_height_m"]),
            camera_pitch_deg=float(cfg["camera_pitch_deg"]),
            camera_roll_deg=float(cfg["camera_roll_deg"]),
        )
        self.tracker.set_calibration(calib)
        self.tracker.auto_pitch_estimation = bool(cfg["auto_pitch_estimation"])
        self.min_floor_ratio = float(cfg["min_floor_ratio"])
        self.tracker.min_floor_ratio = self.min_floor_ratio

        tgt_len = float(cfg["longitud_m"])
        tgt_thick = float(cfg["grosor_cm"])
        p_cfg = PlannerConfig(
            target_length_m=tgt_len,
            min_length_m=min(0.18, tgt_len),
            max_length_m=max(1.00, tgt_len),
            target_thickness_cm=tgt_thick,
            min_thickness_cm=min(2.5, tgt_thick),
            max_thickness_cm=max(4.5, tgt_thick),
            spacing_m=float(cfg["separacion_m"]),
            max_lines=int(cfg["cantidad"]),
            start_dist_m=float(cfg["start_dist_m"]),
            max_range_m=float(cfg["max_range_m"]),
            adaptive_sizing=bool(cfg["adaptive_sizing"]),
        )
        self.planner.set_config(p_cfg)

        self.color_hex = color_hex
        self.color_bgr = color_bgr
        self.opacity = float(cfg["opacidad_pct"]) / 100.0
        self.mirror = bool(cfg["mirror"])
        self.show_hud = bool(cfg["show_hud"])
        self.z_near_m = float(cfg["z_near_m"])
        self.subdivide_edges = int(cfg["subdivide_edges"])
        self.mask_timeout_ms = float(cfg["mask_timeout_ms"])
        self.floor_erode_px = int(cfg["floor_erode_px"])
        self.obstacle_dilate_px = int(cfg["obstacle_dilate_px"])
        self.unknown_dilate_px = int(cfg["unknown_dilate_px"])
        self.strict_mask_clip = bool(cfg["strict_mask_clip"])
        self.cell_ttl_s = float(cfg["cell_ttl_s"])
        self._needs_plan_update = True

    def _on_set_parameters(self, params) -> SetParametersResult:
        for p in params:
            if p.name in self._STATIC_PARAMS:
                return SetParametersResult(
                    successful=False,
                    reason=f"El parámetro '{p.name}' es estático; reinicia el nodo para cambiarlo.",
                )
        overrides = {p.name: p.value for p in params}
        try:
            with self._state_lock:
                self._sync_params(overrides)
            if self._fast is not None and overrides.keys() & {
                "camera_height_m", "camera_pitch_deg", "camera_roll_deg", "auto_pitch_estimation",
                "floor_erode_px", "obstacle_dilate_px", "unknown_dilate_px",
            }:
                self._fast.reset()
        except ValueError as exc:
            return SetParametersResult(successful=False, reason=str(exc))
        return SetParametersResult(successful=True)

    def _on_camera_info(self, msg: CameraInfo) -> None:
        fast = self._fast
        if msg.k[0] <= 0.0:
            return
        K = np.asarray(msg.k, dtype=np.float64).reshape(3, 3)
        D = np.asarray(msg.d, dtype=np.float64)
        w = int(msg.width) if msg.width > 0 else 640
        h = int(msg.height) if msg.height > 0 else 480
        key = (w, h, K.tobytes(), D.tobytes())
        if fast is not None:
            key += (msg.distortion_model, msg.header.frame_id)
        if key != self._calib_key:
            try:
                K_inv = np.linalg.inv(K)
            except np.linalg.LinAlgError:
                K_inv = None
            frustum = compute_frustum_tangents(K, D, w, h)
            if fast is not None:
                fast.reset()
                fast.calibrate(msg.header.frame_id, msg.distortion_model, K, D, w, h)
            with self._state_lock:
                self._calib_key = key
                self.K = K
                self._K_inv = K_inv
                self.D = D
                self._frustum_bounds = frustum

    def _on_seg_image(self, msg: Image) -> None:
        self._latest_seg_msg = msg

    def _on_semantic_mask(self, msg: Image) -> None:
        stamp_ns = _stamp_to_ns(msg.header.stamp)
        try:
            mask = self.bridge.imgmsg_to_cv2(msg, desired_encoding="mono8")
        except Exception as exc:
            self.get_logger().warn(f"Error leyendo máscara semántica: {exc}")
            return

        now_s = time.monotonic()
        floor_ratio = float(np.count_nonzero(mask == CLASS_FLOOR)) / float(max(1, mask.size))

        with self._state_lock:
            self._latest_raw_mask = mask
            self._latest_raw_mask_stamp_ns = stamp_ns
            self._latest_raw_mask_frame = msg.header.frame_id
            self._latest_raw_mask_rx_mono = now_s
            self._latest_raw_mask_floor_ratio = floor_ratio
            self._pending_mask_item = (mask, stamp_ns, now_s)
            self._mask_event.set()

    def _perception_worker_loop(self) -> None:
        while not self._stop_event.is_set():
            if not self._mask_event.wait(timeout=0.2):
                continue

            with self._state_lock:
                item = self._pending_mask_item
                self._pending_mask_item = None
                self._mask_event.clear()

                if item is None:
                    continue

                mask, stamp_ns, rx_mono = item
                generation = self._memory_generation
                K = self.K
                D = self.D
                frustum = self._frustum_bounds
                floor_erode = self.floor_erode_px
                obs_dilate = self.obstacle_dilate_px
                unk_dilate = self.unknown_dilate_px
                cell_ttl = self.cell_ttl_s
                snap = self._last_snap
                median_flow = self._last_median_flow_px

                if K is None or self._calib_key is None or mask.shape != (self._calib_key[1], self._calib_key[0]):
                    continue

                synced = self.homography_history.lookup(stamp_ns, max_diff_ms=300.0)
                if synced is not None:
                    _, H_g2n_seg, H_n2g_seg = synced
                    self._ai_sync_hits += 1
                else:
                    self._ai_sync_misses += 1
                    latest = self.homography_history.latest()
                    if (
                        latest is not None
                        and (rx_mono - latest[1]) * 1000.0 <= 180.0
                        and snap is not None
                        and snap.valid
                        and median_flow < 6.0
                    ):
                        H_g2n_seg, H_n2g_seg = latest[2], latest[3]
                    else:
                        continue

            safe_floor_bool, blocked_bool, safe_seg_u8 = build_perception_masks(
                mask,
                floor_erode_px=floor_erode,
                obstacle_dilate_px=obs_dilate,
                unknown_dilate_px=unk_dilate,
            )
            floor_seed_u8 = np.where(safe_floor_bool, np.uint8(255), np.uint8(0))
            hard_blocked_u8 = _build_hard_blocked_u8(mask, obs_dilate)
            mem_proj = self.memory.compute_mask_projection(
                mask,
                H_g2n_seg,
                K,
                D,
                floor_erode_px=floor_erode,
                obstacle_dilate_px=obs_dilate,
                safe_floor_img=safe_floor_bool,
                blocked_img=blocked_bool,
                frustum_bounds=frustum,
            )
            cam_xy_seg, _, _, yaw_seg = estimate_camera_ground_pose(H_g2n_seg, H_n2g_seg)

            with self._state_lock:
                if generation != self._memory_generation:
                    continue
                self.memory.apply_mask_projection(mem_proj, rx_mono)
                self.memory.decay(rx_mono, cell_ttl_s=cell_ttl)
                self._synced_bundle = _SyncedPerceptionBundle(
                    raw_mask=mask,
                    safe_seg_u8=safe_seg_u8,
                    floor_seed_u8=floor_seed_u8,
                    H_g2n_seg=H_g2n_seg.copy(),
                    H_n2g_seg=H_n2g_seg.copy(),
                    cam_xy_seg=cam_xy_seg,
                    yaw_deg_seg=yaw_seg,
                    stamp_ns=stamp_ns,
                    rx_mono=rx_mono,
                    hard_blocked_u8=hard_blocked_u8,
                )
                self._needs_plan_update = True

    def _on_reset(self, _req: Trigger.Request, resp: Trigger.Response) -> Trigger.Response:
        self._reset_all()
        resp.success = True
        resp.message = "ANDA V0.2.2 reiniciado."
        self.get_logger().info("ANDA V0.2.2 reiniciado por servicio.")
        return resp

    def _reset_memory_locked(self) -> None:
        self._memory_generation += 1
        self._world_reset_count += 1
        self._pending_mask_item = None
        self._mask_event.clear()
        self.memory.reset()
        self.planner.reset()
        self.homography_history.clear()
        self._synced_bundle = None
        self._last_plan_cam_xy = None
        self._last_plan_yaw_deg = None
        self._needs_plan_update = True

    def _reset_all(self) -> None:
        with self._state_lock:
            self.tracker.reset()
            self._reset_memory_locked()
            self._latest_raw_mask = None
            self._latest_raw_mask_stamp_ns = 0
            self._latest_raw_mask_frame = ""
            self._latest_raw_mask_rx_mono = None
            self._latest_raw_mask_floor_ratio = 0.0
            self._last_valid_H_g2n = None
            self._last_valid_H_n2g = None
            self._last_median_flow_px = 0.0
            self._last_lines = []
            self._last_safe_render_mask = None
            self._last_snap = None
            self._ai_sync_hits = 0
            self._ai_sync_misses = 0
            if self._fast is not None:
                self._fast.reset()

    def _mask_is_fresh(self, rx_age_ms: Optional[float], capture_age_ms: Optional[float]) -> bool:
        return (
            rx_age_ms is not None and rx_age_ms <= self.mask_timeout_ms
            and (capture_age_ms is None or capture_age_ms <= self.mask_timeout_ms + 300.0)
        )

    def _on_image(self, msg: Image) -> None:
        t0 = time.perf_counter()
        now_s = time.monotonic()
        stamp_ns = _stamp_to_ns(msg.header.stamp)
        self._last_planner_ms = None
        fast = self._fast
        if fast is not None:
            if msg.header.frame_id != fast.camera_frame or stamp_ns <= 0:
                fast.reset()
                fast = None
            elif stamp_ns == fast.last_image_ns:
                fast = None
            elif stamp_ns < fast.last_image_ns:
                self._reset_all()

        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as exc:
            self.get_logger().warn(f"Error convirtiendo imagen de cámara: {exc}")
            return

        h, w = bgr.shape[:2]
        self._last_bgr = bgr

        with self._state_lock:
            K = self.K
            K_inv = self._K_inv
            D = self.D
            frustum = self._frustum_bounds
            raw_mask = self._latest_raw_mask
            raw_mask_rx_mono = self._latest_raw_mask_rx_mono
            raw_mask_stamp_ns = self._latest_raw_mask_stamp_ns
            bundle = self._synced_bundle
            prev_H_g2n = self._last_valid_H_g2n
            exact_mask_pose = None
            if (
                fast is not None and fast.lines and bundle is not None
                and bundle.raw_mask is raw_mask and bundle.stamp_ns == raw_mask_stamp_ns
                and self._latest_raw_mask_frame == fast.camera_frame
            ):
                exact_mask_pose = self.homography_history.lookup(bundle.stamp_ns, max_diff_ms=0.0)

        if fast is not None:
            fast.publish(
                msg, bgr, stamp_ns, now_s, t0, bundle=bundle, exact_mask_pose=exact_mask_pose,
            )

        if K is None or float(K[0, 0]) <= 0.0:
            self._last_status_code = "uncalibrated"
            self._last_status_detail = "sin_calibracion"
            self._last_lines = []
            self._last_snap = None
            self._last_tracker_ms = 0.0
            self._last_render_ms = 0.0
            if fast is not None:
                fast.accept_visual(None, [], stamp_ns, now_s)
            self._publish_output(msg, bgr, [], False, None, None, now_s, stamp_ns, t0)
            return

        if frustum is None:
            frustum = compute_frustum_tangents(K, D, w, h)
            with self._state_lock:
                self._frustum_bounds = frustum

        mask_age_ms, capture_age_ms = _mask_ages_ms(now_s, stamp_ns, raw_mask_rx_mono, raw_mask_stamp_ns)
        self._last_mask_age_ms = mask_age_ms
        self._last_mask_capture_age_ms = capture_age_ms

        if raw_mask is None or raw_mask.shape != (h, w) or not self._mask_is_fresh(mask_age_ms, capture_age_ms):
            if raw_mask is None:
                self._last_status_code = "waiting_perception"
                self._last_status_detail = "esperando_segformer"
            elif raw_mask.shape != (h, w):
                self._last_status_code = "waiting_perception"
                self._last_status_detail = "dimensiones_mascara_invalidas"
            else:
                self._last_status_code = "perception_timeout"
                self._last_status_detail = "percepcion_caducada"
            self._last_safe_render_mask = None
            self._last_lines = []
            self._last_snap = None
            self._last_tracker_ms = 0.0
            self._last_render_ms = 0.0
            if fast is not None:
                fast.accept_visual(None, [], stamp_ns, now_s)
            self._publish_output(msg, bgr, [], False, None, None, now_s, stamp_ns, t0)
            return

        filter_bundle = bundle
        if filter_bundle is not None and (
            filter_bundle.raw_mask.shape != (h, w)
            or not self._mask_is_fresh(*_mask_ages_ms(now_s, stamp_ns, filter_bundle.rx_mono, filter_bundle.stamp_ns))
        ):
            filter_bundle = None
        H_prev_to_seg_px = None
        if filter_bundle is not None and prev_H_g2n is not None:
            H_prev_to_seg_px = compute_frame_homography_px(
                filter_bundle.H_g2n_seg,
                self._last_valid_H_n2g if self._last_valid_H_n2g is not None else np.linalg.inv(prev_H_g2n),
                K,
                K_inv=K_inv,
            )

        t_trk0 = time.perf_counter()
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        aligned_seed_mask = (
            self._last_safe_render_mask
            if (
                filter_bundle is not None and prev_H_g2n is not None
                and self._last_safe_render_mask is not None and self._last_safe_render_mask.shape == (h, w)
            )
            else None
        )
        snap = self.tracker.process_frame(
            gray,
            K,
            D,
            now_s,
            semantic_mask_for_seed=raw_mask,
            seg_mask_for_filter=filter_bundle.raw_mask if filter_bundle is not None else None,
            H_now_to_seg_px=H_prev_to_seg_px,
            precomputed_seed_mask=aligned_seed_mask,
        )
        self._last_tracker_ms = (time.perf_counter() - t_trk0) * 1000.0

        lines: List[AnchoredLine] = []
        safe_render_mask: Optional[np.ndarray] = None
        status_code = "lost"
        status_detail = snap.reason

        if not snap.valid or snap.H_g2n is None or snap.H_n2g is None or snap.cam_xy is None or snap.fwd_xy is None:
            with self._state_lock:
                self._last_valid_H_g2n = None
                self._last_valid_H_n2g = None
                self._last_snap = snap
                self._last_structure_updated = False
            status_code = "init" if snap.state == "INIT" else "lost"
            status_detail = snap.reason
        else:
            with self._state_lock:
                self._last_valid_H_g2n = snap.H_g2n.copy()
                self._last_valid_H_n2g = snap.H_n2g.copy()
                self._last_median_flow_px = snap.median_flow_px
                self._last_snap = snap
                if snap.reset_world:
                    self._reset_memory_locked()
                self.homography_history.add(stamp_ns, now_s, snap.H_g2n, snap.H_n2g)
                bundle = self._synced_bundle

                if (snap.reset_world or snap.state == "RELOCALIZED" or bundle is None) and raw_mask is not None:
                    if mask_age_ms is not None and mask_age_ms <= 500.0:
                        safe_floor_b, blocked_b, safe_seg_u8 = build_perception_masks(
                            raw_mask,
                            floor_erode_px=self.floor_erode_px,
                            obstacle_dilate_px=self.obstacle_dilate_px,
                            unknown_dilate_px=self.unknown_dilate_px,
                        )
                        floor_seed_u8 = np.where(safe_floor_b, np.uint8(255), np.uint8(0))
                        hard_blocked_u8 = _build_hard_blocked_u8(raw_mask, self.obstacle_dilate_px)
                        self.memory.update_from_semantic_mask(
                            raw_mask,
                            snap.H_g2n,
                            K,
                            D,
                            now_s,
                            floor_erode_px=self.floor_erode_px,
                            obstacle_dilate_px=self.obstacle_dilate_px,
                            safe_floor_img=safe_floor_b,
                            blocked_img=blocked_b,
                            frustum_bounds=frustum,
                        )
                        bundle = _SyncedPerceptionBundle(
                            raw_mask=raw_mask,
                            safe_seg_u8=safe_seg_u8,
                            floor_seed_u8=floor_seed_u8,
                            H_g2n_seg=snap.H_g2n.copy(),
                            H_n2g_seg=snap.H_n2g.copy(),
                            cam_xy_seg=snap.cam_xy.copy(),
                            yaw_deg_seg=snap.yaw_deg,
                            stamp_ns=raw_mask_stamp_ns,
                            rx_mono=raw_mask_rx_mono if raw_mask_rx_mono is not None else now_s,
                            hard_blocked_u8=hard_blocked_u8,
                        )
                        self._synced_bundle = bundle
                        self._needs_plan_update = True

                moved_enough = self._last_plan_cam_xy is None or (
                    float(np.linalg.norm(snap.cam_xy - self._last_plan_cam_xy)) >= 0.035
                )
                rotated_enough = self._last_plan_yaw_deg is None or (
                    _angle_diff_deg(snap.yaw_deg or 0.0, self._last_plan_yaw_deg) >= 5.0
                )
                do_structure = self._needs_plan_update or moved_enough or rotated_enough or self.planner.has_pending_heading
                self._last_structure_updated = bool(do_structure)

                if do_structure:
                    self.memory.maybe_recenter(snap.cam_xy)
                    self._last_plan_cam_xy = snap.cam_xy.copy()
                    self._last_plan_yaw_deg = snap.yaw_deg
                    self._needs_plan_update = False

                def _row_visible(center_xy: np.ndarray, tangent_xy: np.ndarray, hl: float, hr: float) -> bool:
                    pts_g = np.array(
                        [
                            center_xy - hl * tangent_xy,
                            center_xy,
                            center_xy + hr * tangent_xy,
                        ],
                        dtype=np.float64,
                    )
                    uv, ok_uv = project_ground_points_to_px(pts_g, snap.H_g2n, K, D, z_near=self.z_near_m)
                    if not np.any(ok_uv):
                        return False
                    u_v = uv[ok_uv, 0]
                    v_v = uv[ok_uv, 1]
                    return bool(
                        np.any(
                            (u_v >= -0.08 * w)
                            & (u_v <= 1.08 * w)
                            & (v_v >= -0.05 * h)
                            & (v_v <= 1.02 * h)
                        )
                    )

                t_plan0 = time.perf_counter()
                lines = self.planner.update(
                    snap.cam_xy,
                    snap.fwd_xy,
                    self.memory,
                    now_s,
                    structure_update=do_structure,
                    cam_height_m=getattr(snap, "cam_height_m", None),
                    ref_camera_height_m=self.tracker.calibration.camera_height_m,
                    row_visible_fn=_row_visible,
                )
                self._last_planner_ms = (time.perf_counter() - t_plan0) * 1000.0

            if bundle is not None:
                self._last_mask_age_ms, self._last_mask_capture_age_ms = _mask_ages_ms(
                    now_s, stamp_ns, bundle.rx_mono, bundle.stamp_ns,
                )

            if bundle is None:
                lines = []
                status_code = "waiting_perception"
                status_detail = "esperando_mascara_sincronizada"
            elif bundle.raw_mask.shape != (h, w) or bundle.safe_seg_u8.shape != (h, w):
                lines = []
                status_code = "waiting_perception"
                status_detail = "dimensiones_mascara_invalidas"
            elif not self._mask_is_fresh(self._last_mask_age_ms, self._last_mask_capture_age_ms):
                lines = []
                status_code = "perception_timeout"
                status_detail = "mascara_sincronizada_caducada"
            else:
                safe_render_u8 = warp_binary_mask_between_frames(
                    bundle.safe_seg_u8,
                    snap.H_g2n,
                    bundle.H_n2g_seg,
                    K,
                    w,
                    h,
                    K_inv=K_inv,
                    border_value=0 if self.strict_mask_clip else 255,
                )
                with self._state_lock:
                    mem_floor_u8, mem_blocked_u8 = self.memory.project_memory_masks(
                        snap.H_g2n, K, w, h, now_s, max_floor_age_s=1.2, K_inv=K_inv,
                    )
                if bundle.hard_blocked_u8 is not None:
                    hard_blk_now = warp_binary_mask_between_frames(
                        bundle.hard_blocked_u8,
                        snap.H_g2n,
                        bundle.H_n2g_seg,
                        K,
                        w,
                        h,
                        K_inv=K_inv,
                        border_value=0,
                    )
                else:
                    hard_blk_now = np.zeros((h, w), dtype=np.uint8)
                mem_bridge = cv2.bitwise_and(mem_floor_u8, cv2.bitwise_not(mem_blocked_u8))
                mem_bridge = cv2.bitwise_and(mem_bridge, cv2.bitwise_not(hard_blk_now))
                if self.publish_diag_masks and self.mem_floor_pub.get_subscription_count() > 0:
                    diag_mem = np.zeros((h, w), dtype=np.uint8)
                    diag_mem[mem_bridge > 0] = 255
                    diag_mem[(mem_blocked_u8 > 0) | (hard_blk_now > 0)] = 128
                    dm_msg = self.bridge.cv2_to_imgmsg(diag_mem, encoding="mono8")
                    dm_msg.header = msg.header
                    self.mem_floor_pub.publish(dm_msg)
                feet_row = int(0.76 * h)
                if feet_row < h:
                    mem_bridge[feet_row:, :] = 0
                safe_render_u8 = cv2.bitwise_or(safe_render_u8, mem_bridge)
                safe_render_u8 = cv2.bitwise_and(safe_render_u8, cv2.bitwise_not(hard_blk_now))

                # Protección adicional contra paralaje durante giros o desplazamientos rápidos entre inferencias
                if bundle.cam_xy_seg is not None and bundle.yaw_deg_seg is not None and snap.yaw_deg is not None:
                    d_pos = float(np.linalg.norm(snap.cam_xy - bundle.cam_xy_seg))
                    d_yaw = _angle_diff_deg(snap.yaw_deg, bundle.yaw_deg_seg)
                    if d_pos > 0.30 or d_yaw > 16.0:
                        safe_render_u8 = cv2.erode(
                            safe_render_u8,
                            _PARALLAX_ERODE_KERNEL,
                            borderType=cv2.BORDER_CONSTANT,
                            borderValue=0,
                        )
                safe_render_mask = safe_render_u8
                if int(cv2.countNonZero(safe_render_u8)) < int(0.008 * w * h):
                    lines = []

                if lines:
                    status_code = "active"
                    status_detail = "relocalizado" if snap.state == "RELOCALIZED" else "ok"
                else:
                    status_code = "no_safe_floor"
                    status_detail = "sin_suelo_confiable"

        self._last_lines = lines
        self._last_safe_render_mask = safe_render_mask
        self._last_status_code = status_code
        self._last_status_detail = status_detail
        if fast is not None:
            fast.accept_visual(snap, lines, stamp_ns, now_s)

        self._publish_output(
            msg,
            bgr,
            lines,
            status_code == "active",
            snap.H_g2n if snap.valid else None,
            safe_render_mask,
            now_s,
            stamp_ns,
            t0,
        )

    def _publish_output(
        self,
        img_msg: Image,
        bgr: np.ndarray,
        lines: List[AnchoredLine],
        tracking_valid: bool,
        H_g2n: Optional[np.ndarray],
        safe_render_mask: Optional[np.ndarray],
        now_s: float,
        stamp_ns: int,
        t0: float,
    ) -> None:
        with self._state_lock:
            summ = self.memory.summary()
            K = self.K
            D = self.D
            frustum = self._frustum_bounds

        visible_boxes = []
        visible_geometry = [] if self.reference_geometry else None
        discard_stats: Dict[str, int] = {}
        t_ren0 = time.perf_counter()
        aug_bgr, visible_count = render_v02_augmented_frame(
            bgr=bgr,
            lines=lines,
            tracking_valid=tracking_valid,
            H_g2n=H_g2n,
            K=K,
            D=D,
            safe_render_mask=safe_render_mask,
            color_bgr=self.color_bgr,
            opacity=self.opacity,
            mirror=self.mirror,
            show_hud=self.show_hud,
            z_near=self.z_near_m,
            samples_per_edge=self.subdivide_edges,
            frustum_bounds=frustum,
            status_code=self._last_status_code,
            status_detail=self._last_status_detail,
            tracking_snap=self._last_snap,
            free_area_m2=float(summ["free_area_m2"]),
            visible_boxes=visible_boxes,
            visible_geometry=visible_geometry,
            discard_stats=discard_stats,
        )

        aug_rgb = cv2.cvtColor(aug_bgr, cv2.COLOR_BGR2RGB)
        self._last_render_ms = (time.perf_counter() - t_ren0) * 1000.0

        out_msg = self.bridge.cv2_to_imgmsg(aug_rgb, encoding="rgb8")
        out_msg.header = img_msg.header
        self.aug_pub.publish(out_msg)

        process_ms = (time.perf_counter() - t0) * 1000.0
        self._last_visible_count = visible_count
        self._last_process_ms = process_ms
        self._frame_times.append(now_s)

        fps = 0.0
        if len(self._frame_times) >= 2:
            span = self._frame_times[-1] - self._frame_times[0]
            if span > 1e-6:
                fps = (len(self._frame_times) - 1) / span

        self._publish_metrics(stamp_ns, fps, summ, visible_boxes, visible_geometry, discard_stats)

        state_pair = (self._last_status_code, self._last_status_detail)
        if state_pair != self._last_log_state:
            if self._last_status_code == "active":
                self.get_logger().info(
                    f"ANDA V0.2.7 ACTIVO ({visible_count}/{len(lines)} líneas visibles, mirror={self.mirror})."
                )
            else:
                self.get_logger().warn(
                    f"ANDA V0.2.7 sin líneas ({self._last_status_code}: {self._last_status_detail})."
                )
            self._last_log_state = state_pair

    def _publish_metrics(
        self,
        stamp_ns: int,
        fps: float,
        summ: Dict[str, float],
        visible_boxes: List[Tuple[int, int, int, int]],
        visible_geometry: Optional[list[dict]],
        discard_stats: Optional[Dict[str, int]] = None,
    ) -> None:
        cpu_pct = float(self.process.cpu_percent(interval=None))
        rss_mb = float(self.process.memory_info().rss) / (1024.0 * 1024.0)
        snap = self._last_snap
        cam_pos = None
        cam_pitch_deg = None
        cam_roll_deg = None
        cam_height_m = None
        if snap is not None and snap.cam_xy is not None and snap.cam_height_m is not None:
            cam_pos = {
                "x": round(float(snap.cam_xy[0]), 3),
                "y": round(float(snap.cam_xy[1]), 3),
                "z": round(float(snap.cam_height_m), 3),
            }
            if snap.H_g2n is not None:
                p_deg, r_deg, h_m = extract_camera_angles_deg(snap.H_g2n)
                cam_pitch_deg = round(p_deg, 2)
                cam_roll_deg = round(r_deg, 2)
                cam_height_m = round(h_m, 3)
        avg_len_m = float(np.mean([ln.length_m for ln in self._last_lines if hasattr(ln, "length_m")])) if self._last_lines and hasattr(self._last_lines[0], "length_m") else 0.0
        avg_thick_cm = (
            float(np.mean([ln.thickness_m * 100.0 for ln in self._last_lines if hasattr(ln, "thickness_m")]))
            if self._last_lines and hasattr(self._last_lines[0], "thickness_m")
            else 0.0
        )
        active_line_instances = [
            {
                "id": int(ln.line_id),
                "created_s": round(float(ln.created_s), 3),
                "cx": round(float(ln.center_xy[0]), 4),
                "cy": round(float(ln.center_xy[1]), 4),
                "len_m": round(float(ln.length_m), 3),
            }
            for ln in self._last_lines
            if isinstance(ln, AnchoredLine) and ln.state == "active"
        ]

        payload = {
            "version": "0.2.7",
            "status": self._last_status_code,
            "reason": self._last_status_detail,
            "world_reset_count": self._world_reset_count,
            "structure_updated": self._last_structure_updated,
            "tracking_state": snap.state if snap is not None else "INIT",
            "tracking_valid": bool(snap is not None and snap.valid),
            "inliers": snap.num_inliers if snap is not None else 0,
            "tracked": snap.num_tracked if snap is not None else 0,
            "reproj_err_px": round(snap.reproj_err_px, 2) if snap is not None else 0.0,
            "keyframes": snap.keyframe_count if snap is not None else 0,
            "camera_position_m": cam_pos,
            "camera_yaw_deg": round(float(snap.yaw_deg), 1) if (snap is not None and snap.yaw_deg is not None) else None,
            "cam_pitch_deg": cam_pitch_deg,
            "cam_roll_deg": cam_roll_deg,
            "cam_height_m": cam_height_m,
            "trajectory_id": getattr(self.planner, "active_trajectory_id", None),
            "planner_heading_deg": getattr(self.planner, "heading_deg", None),
            "active_line_ids": getattr(self.planner, "active_line_ids", []),
            "active_line_instances": active_line_instances,
            "planned_lines": len(self._last_lines),
            "visible_lines": self._last_visible_count,
            "discarded_frustum": (discard_stats or {}).get("discarded_frustum", 0),
            "discarded_mask_clip": (discard_stats or {}).get("discarded_mask_clip", 0),
            "discarded_small_area": (discard_stats or {}).get("discarded_small_area", 0),
            "visible_line_boxes_px": visible_boxes,
            "avg_length_m": round(avg_len_m, 3),
            "avg_thickness_cm": round(avg_thick_cm, 2),
            "mirror": self.mirror,
            "mask_age_ms": round(self._last_mask_age_ms, 1) if self._last_mask_age_ms is not None else None,
            "mask_capture_age_ms": (
                round(self._last_mask_capture_age_ms, 1)
                if self._last_mask_capture_age_ms is not None
                else None
            ),
            "floor_ratio": round(self._latest_raw_mask_floor_ratio, 3),
            "memory": summ,
            "fps": round(fps, 2),
            "process_ms": round(self._last_process_ms, 2),
            "tracker_ms": round(self._last_tracker_ms, 2),
            "render_ms": round(self._last_render_ms, 2),
            "planner_ms": round(self._last_planner_ms, 2) if self._last_planner_ms is not None else None,
            "ai_sync_hits": self._ai_sync_hits,
            "ai_sync_misses": self._ai_sync_misses,
            "cpu_pct": round(cpu_pct, 1),
            "rss_mb": round(rss_mb, 2),
            "stamp_sec": round(float(stamp_ns) * 1e-9, 6),
            "stamp_ns": stamp_ns,
        }
        if visible_geometry is not None:
            payload["visible_line_geometry"] = visible_geometry
        m_msg = String()
        m_msg.data = json.dumps(payload, separators=(",", ":"))
        self.metrics_pub.publish(m_msg)

    def _on_debug_timer(self) -> None:
        need_debug = self.debug_view_pub.get_subscription_count() > 0
        if need_debug and self._segmentation_sub is None:
            self._segmentation_sub = self.create_subscription(
                Image, self.segmentation_image_topic, self._on_seg_image, self._segmentation_qos,
            )
        elif not need_debug and self._segmentation_sub is not None:
            self.destroy_subscription(self._segmentation_sub)
            self._segmentation_sub = None
            self._latest_seg_msg = None

        need_map = self.memory_map_pub.get_subscription_count() > 0
        need_trk = self.tracking_debug_pub.get_subscription_count() > 0
        if not need_debug and not need_map and not need_trk:
            return

        now_ros = self.get_clock().now().to_msg()
        with self._state_lock:
            snap = self._last_snap
            lines_copy = list(self._last_lines)
            summ = self.memory.summary()

        trk_bgr = None
        if (need_debug or need_trk) and self._last_bgr is not None:
            trk_bgr = render_tracking_debug_bgr(self._last_bgr, snap, self._last_safe_render_mask)
            if need_trk:
                trk_rgb = cv2.cvtColor(trk_bgr, cv2.COLOR_BGR2RGB)
                t_msg = self.bridge.cv2_to_imgmsg(trk_rgb, encoding="rgb8")
                t_msg.header.stamp = now_ros
                self.tracking_debug_pub.publish(t_msg)

        map_bgr = None
        if need_debug or need_map:
            status_txt = f"{self._last_status_code} ({self._last_status_detail})"
            with self._state_lock:
                map_bgr = render_memory_map_bgr(
                    memory=self.memory,
                    lines=lines_copy,
                    cam_xy=snap.cam_xy if (snap is not None and snap.valid) else None,
                    fwd_xy=snap.fwd_xy if (snap is not None and snap.valid) else None,
                    tracking_valid=bool(snap is not None and snap.valid),
                    status_text=status_txt,
                    map_size_px=self.plan_map_size_px,
                )
            if need_map:
                map_rgb = cv2.cvtColor(map_bgr, cv2.COLOR_BGR2RGB)
                m_msg = self.bridge.cv2_to_imgmsg(map_rgb, encoding="rgb8")
                m_msg.header.stamp = now_ros
                self.memory_map_pub.publish(m_msg)

        if need_debug:
            seg_bgr = None
            if self._latest_seg_msg is not None:
                try:
                    seg_bgr = self.bridge.imgmsg_to_cv2(self._latest_seg_msg, desired_encoding="bgr8")
                except Exception:
                    seg_bgr = None

            age_txt = f"{self._last_mask_age_ms:.0f} ms" if self._last_mask_age_ms is not None else "--"
            avg_l = float(np.mean([ln.length_m for ln in lines_copy])) if lines_copy else 0.0
            avg_t = float(np.mean([ln.thickness_m * 100.0 for ln in lines_copy])) if lines_copy else 0.0
            telemetry = [
                (f"Estado: {self._last_status_code} ({self._last_status_detail})", (90, 240, 90) if self._last_status_code == "active" else (90, 210, 250)),
                (f"Tracker: {snap.state if snap else 'INIT'} | Inliers: {snap.num_inliers if snap else 0}/{snap.num_tracked if snap else 0}", (230, 230, 230)),
                (f"Err reproy: {snap.reproj_err_px:.2f} px | Keyframes: {snap.keyframe_count}" if snap else "Err reproy: --", (220, 220, 220)),
                (f"Lineas: {self._last_visible_count}/{len(lines_copy)} | L~{avg_l:.2f}m | e~{avg_t:.1f}cm", (180, 255, 180)),
                (f"Memoria: {summ['free_area_m2']:.2f} m2 libres | Bloq: {summ['blocked_cells']}c", (195, 235, 195)),
                (f"Edad IA: {age_txt} | Suelo frame: {self._latest_raw_mask_floor_ratio*100:.0f}%", (185, 215, 235)),
                (f"Proceso V0.2.2: {self._last_process_ms:.1f} ms | Espejo: {'ON' if self.mirror else 'OFF'}", (220, 220, 220)),
                (f"Calib init: h={self.tracker.calibration.camera_height_m:.2f}m pitch={self.tracker.calibration.camera_pitch_deg:.0f}deg", (200, 200, 200)),
            ]
            dbg_rgb = compose_v02_debug_view_rgb(seg_bgr, trk_bgr, map_bgr, telemetry)
            dbg_msg = self.bridge.cv2_to_imgmsg(dbg_rgb, encoding="rgb8")
            dbg_msg.header.stamp = now_ros
            self.debug_view_pub.publish(dbg_msg)

    def destroy_node(self) -> bool:
        self._stop_event.set()
        self._mask_event.set()
        if self._perception_worker.is_alive():
            self._perception_worker.join(timeout=2.0)
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AndaV02Node()
    executor = MultiThreadedExecutor(num_threads=2) if node._fast is not None else None
    try:
        rclpy.spin(node, executor=executor)
    except KeyboardInterrupt:
        pass
    finally:
        if executor is not None:
            executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

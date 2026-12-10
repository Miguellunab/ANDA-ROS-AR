"""Nodo ROS 2 de segmentación semántica multi-modelo en tiempo real para ANDA."""

from __future__ import annotations

import json
import os
from pathlib import Path
import threading
import time
from typing import Optional, Tuple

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
from rclpy._rclpy_pybind11 import InvalidHandle, RCLError
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from anda_ar_perception.model_registry import resolve_perception_config
from anda_ar_perception.segmenter import OnnxSemanticSegmenter, render_segmentation_rgb
from anda_ar_perception.taxonomy import CLASS_KEYS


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


class PerceptionNode(Node):
    """Consume imágenes de cámara y publica máscara semántica, visualización y métricas."""

    _STATIC_PARAMS = frozenset(
        {
            "model_id",
            "model_path",
            "models_dir",
            "perception_config_file",
            "image_topic",
            "camera_info_topic",
            "input_width",
            "input_height",
            "intra_op_threads",
            "postprocess_max_width",
            "postprocess_max_height",
        }
    )

    def __init__(self) -> None:
        super().__init__("anda_ar_perception")
        cv2.setNumThreads(1)

        self.declare_parameter("model_id", "")
        self.declare_parameter("model_path", "")
        self.declare_parameter("models_dir", "/workspace/models")
        self.declare_parameter("perception_config_file", "")
        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/camera_info")
        self.declare_parameter("input_width", 0, _int_desc("Ancho de entrada al modelo (0 = preset/config)", 0, 1024))
        self.declare_parameter("input_height", 0, _int_desc("Alto de entrada al modelo (0 = preset/config)", 0, 1024))
        self.declare_parameter("intra_op_threads", 0, _int_desc("Hilos intra-op ONNX Runtime (0 = preset/config)", 0, 16))
        self.declare_parameter("postprocess_max_width", 0, _int_desc("Ancho máx. de probs posproceso (0 = preset)", 0, 1024))
        self.declare_parameter("postprocess_max_height", 0, _int_desc("Alto máx. de probs posproceso (0 = preset)", 0, 1024))

        self.declare_parameter("target_fps", -1.0, _float_desc("Frecuencia objetivo (-1 = preset/config, 0 = máximo)", -1.0, 60.0))
        self.declare_parameter("confidence_threshold", -1.0, _float_desc("Umbral de confianza (-1 = preset/config)", -1.0, 0.99))
        self.declare_parameter(
            "floor_confidence_threshold",
            -1.0,
            _float_desc("Umbral asimétrico para suelo (-1 = preset/config, 0 = igual al global)", -1.0, 0.99),
        )
        self.declare_parameter("overlay_alpha", 0.55, _float_desc("Opacidad de la máscara sobre el vídeo", 0.0, 1.0))
        self.declare_parameter("temporal_alpha", -1.0, _float_desc("Suavizado temporal EMA (-1 = preset/config)", -1.0, 0.9))
        self.declare_parameter("undistort", False)
        self.declare_parameter("mirror", False)
        self.declare_parameter("show_hud", True)
        self.declare_parameter("show_legend", True)

        self.image_topic = str(self.get_parameter("image_topic").value)
        self.camera_info_topic = str(self.get_parameter("camera_info_topic").value)

        runtime_cfg = resolve_perception_config(
            model_id=str(self.get_parameter("model_id").value),
            model_path=str(self.get_parameter("model_path").value),
            models_dir=str(self.get_parameter("models_dir").value),
            config_file=str(self.get_parameter("perception_config_file").value),
            input_width=int(self.get_parameter("input_width").value),
            input_height=int(self.get_parameter("input_height").value),
            intra_op_threads=int(self.get_parameter("intra_op_threads").value),
            target_fps=float(self.get_parameter("target_fps").value),
            confidence_threshold=float(self.get_parameter("confidence_threshold").value),
            floor_confidence_threshold=float(self.get_parameter("floor_confidence_threshold").value),
            temporal_alpha=float(self.get_parameter("temporal_alpha").value),
            max_prob_width=int(self.get_parameter("postprocess_max_width").value),
            max_prob_height=int(self.get_parameter("postprocess_max_height").value),
        )

        self.runtime_config = runtime_cfg
        self.model_id = runtime_cfg.spec.model_id
        self.model_path = str(runtime_cfg.model_path)
        self.input_width = runtime_cfg.input_width
        self.input_height = runtime_cfg.input_height
        self.intra_op_threads = runtime_cfg.intra_op_threads

        self._param_lock = threading.Lock()
        self.target_fps = float(runtime_cfg.target_fps)
        self.confidence_threshold = float(runtime_cfg.postprocess.confidence_threshold)
        self.floor_confidence_threshold = float(runtime_cfg.postprocess.floor_confidence_threshold)
        self.overlay_alpha = float(self.get_parameter("overlay_alpha").value)
        self.temporal_alpha = float(runtime_cfg.postprocess.temporal_alpha)
        self.undistort = bool(self.get_parameter("undistort").value)
        self.mirror = bool(self.get_parameter("mirror").value)
        self.show_hud = bool(self.get_parameter("show_hud").value)
        self.show_legend = bool(self.get_parameter("show_legend").value)

        self.add_on_set_parameters_callback(self._on_set_parameters)

        self.segmenter = OnnxSemanticSegmenter(config=runtime_cfg)
        self.bridge = CvBridge()
        self.process = psutil.Process(os.getpid())
        self.process.cpu_percent(interval=None)

        self._calib_lock = threading.Lock()
        self.calibrated = False
        self.K: Optional[np.ndarray] = None
        self.D: Optional[np.ndarray] = None
        self._undistort_maps: Optional[Tuple[int, int, np.ndarray, np.ndarray]] = None
        self._calib_key: Optional[Tuple[int, int, bytes, bytes]] = None

        self._frame_lock = threading.Lock()
        self._frame_event = threading.Event()
        self._latest_msg: Optional[Image] = None
        self._latest_rx_mono: float = 0.0
        self._latest_seq = 0
        self._received_count = 0
        self._processed_count = 0
        self._last_output_mono: Optional[float] = None
        self._fps_ema = 0.0

        sensor_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        metrics_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)

        self.pub_vis = self.create_publisher(Image, "/anda/image_segmentation", sensor_qos)
        self.pub_mask = self.create_publisher(Image, "/anda/semantic_mask", sensor_qos)
        self.pub_metrics = self.create_publisher(String, "/anda/perception_metrics", metrics_qos)

        self.sub_info = self.create_subscription(
            CameraInfo, self.camera_info_topic, self._on_camera_info, sensor_qos
        )
        self.sub_image = self.create_subscription(
            Image, self.image_topic, self._on_image, sensor_qos
        )

        self._stop_event = threading.Event()
        self._worker = threading.Thread(target=self._worker_loop, daemon=True)
        self._worker.start()

        self.get_logger().info(
            f"anda_ar_perception listo | id={self.model_id} archivo={Path(self.model_path).name} "
            f"entrada={self.input_width}x{self.input_height} norm={runtime_cfg.preprocess.normalization} "
            f"hilos={self.intra_op_threads} target_fps={self.target_fps:.1f} "
            f"conf={self.confidence_threshold:.2f} floor_conf={self.floor_confidence_threshold:.2f} "
            f"topico={self.image_topic}"
        )

    def _on_set_parameters(self, params) -> SetParametersResult:
        with self._param_lock:
            for p in params:
                name = p.name
                if name in self._STATIC_PARAMS:
                    return SetParametersResult(
                        successful=False,
                        reason=f"El parámetro '{name}' es estático al arranque; reinicia el nodo para cambiarlo.",
                    )
                if name == "target_fps":
                    val = float(p.value)
                    if val < 0.0:
                        return SetParametersResult(successful=False, reason="target_fps debe ser >= 0.0.")
                    self.target_fps = val
                elif name == "confidence_threshold":
                    val = float(p.value)
                    if not (0.0 <= val < 1.0):
                        return SetParametersResult(successful=False, reason="confidence_threshold debe estar en [0, 1).")
                    self.confidence_threshold = val
                elif name == "floor_confidence_threshold":
                    val = float(p.value)
                    if not (0.0 <= val < 1.0):
                        return SetParametersResult(successful=False, reason="floor_confidence_threshold debe estar en [0, 1).")
                    self.floor_confidence_threshold = val
                elif name == "overlay_alpha":
                    self.overlay_alpha = float(p.value)
                elif name == "temporal_alpha":
                    val = float(p.value)
                    if not (0.0 <= val <= 0.9):
                        return SetParametersResult(successful=False, reason="temporal_alpha debe estar en [0, 0.9].")
                    self.temporal_alpha = val
                    if self.temporal_alpha <= 0.0:
                        self.segmenter.reset_temporal_state()
                elif name == "undistort":
                    self.undistort = bool(p.value)
                elif name == "mirror":
                    self.mirror = bool(p.value)
                elif name == "show_hud":
                    self.show_hud = bool(p.value)
                elif name == "show_legend":
                    self.show_legend = bool(p.value)
        return SetParametersResult(successful=True)

    def _on_camera_info(self, msg: CameraInfo) -> None:
        k = np.asarray(msg.k, dtype=np.float64).reshape(3, 3)
        d = np.asarray(msg.d, dtype=np.float64).reshape(-1)
        is_cal = bool(msg.width > 0 and msg.height > 0 and k[0, 0] > 0.0 and k[1, 1] > 0.0)
        key = (int(msg.width), int(msg.height), k.tobytes(), d.tobytes())
        with self._calib_lock:
            self.calibrated = is_cal
            if is_cal and key != self._calib_key:
                self.K = k
                self.D = d
                self._calib_key = key
                self._undistort_maps = None
            elif not is_cal:
                self.K = None
                self.D = None
                self._calib_key = None
                self._undistort_maps = None

    def _on_image(self, msg: Image) -> None:
        now_mono = time.monotonic()
        with self._frame_lock:
            self._latest_msg = msg
            self._latest_rx_mono = now_mono
            self._latest_seq += 1
            self._received_count += 1
            self._frame_event.set()

    def _maybe_undistort(self, frame_rgb: np.ndarray) -> Tuple[np.ndarray, bool]:
        with self._calib_lock:
            if not self.calibrated or self.K is None or self.D is None:
                return frame_rgb, False
            h, w = frame_rgb.shape[:2]
            if self._undistort_maps is None or self._undistort_maps[0] != w or self._undistort_maps[1] != h:
                new_k, _ = cv2.getOptimalNewCameraMatrix(self.K, self.D, (w, h), 0.0, (w, h))
                map1, map2 = cv2.initUndistortRectifyMap(self.K, self.D, None, new_k, (w, h), cv2.CV_16SC2)
                self._undistort_maps = (w, h, map1, map2)
            _, _, map1, map2 = self._undistort_maps
        return cv2.remap(frame_rgb, map1, map2, interpolation=cv2.INTER_LINEAR), True

    def _worker_loop(self) -> None:
        try:
            self._process_frames()
        except (InvalidHandle, RCLError):
            # SIGINT puede invalidar el contexto mientras se publica una inferencia.
            if not self._stop_event.is_set() and self.context.ok():
                raise

    def _process_frames(self) -> None:
        last_seq_seen = 0
        last_proc_mono = 0.0

        while not self._stop_event.is_set():
            if not self._frame_event.wait(timeout=0.2):
                continue

            with self._param_lock:
                target_fps = self.target_fps
                conf_thr = self.confidence_threshold
                floor_conf_thr = self.floor_confidence_threshold
                overlay_alpha = self.overlay_alpha
                temporal_alpha = self.temporal_alpha
                use_undistort = self.undistort
                mirror = self.mirror
                show_hud = self.show_hud
                show_legend = self.show_legend

            if target_fps > 0.0 and last_proc_mono > 0.0:
                min_period = 1.0 / target_fps
                elapsed = time.monotonic() - last_proc_mono
                if elapsed < min_period:
                    time.sleep(min_period - elapsed)

            with self._frame_lock:
                msg = self._latest_msg
                rx_mono = self._latest_rx_mono
                seq = self._latest_seq
                self._frame_event.clear()

            if msg is None or seq == last_seq_seen:
                continue

            last_seq_seen = seq
            last_proc_mono = time.monotonic()
            queue_wait_ms = max(0.0, (last_proc_mono - rx_mono) * 1000.0) if rx_mono > 0.0 else 0.0

            try:
                frame_rgb = self.bridge.imgmsg_to_cv2(msg, desired_encoding="rgb8")
            except Exception as exc:
                self.get_logger().warn(f"Error convirtiendo imagen: {exc}")
                continue

            undistorted_applied = False
            if use_undistort:
                frame_rgb, undistorted_applied = self._maybe_undistort(frame_rgb)
            else:
                with self._calib_lock:
                    is_cal = self.calibrated
                _ = is_cal

            result = self.segmenter.segment(
                frame_rgb,
                confidence_threshold=conf_thr,
                floor_confidence_threshold=floor_conf_thr,
                temporal_alpha=temporal_alpha,
            )

            now_mono = time.monotonic()
            if self._last_output_mono is not None:
                dt = now_mono - self._last_output_mono
                if dt > 0.0:
                    inst_fps = 1.0 / dt
                    self._fps_ema = inst_fps if self._fps_ema == 0.0 else (0.75 * self._fps_ema + 0.25 * inst_fps)
            self._last_output_mono = now_mono
            self._processed_count += 1

            with self._frame_lock:
                dropped = max(0, self._received_count - self._processed_count)
            with self._calib_lock:
                is_calibrated = self.calibrated

            cpu_pct = float(self.process.cpu_percent(interval=None))
            rss_mb = float(self.process.memory_info().rss) / (1024.0 * 1024.0)

            if self.pub_vis.get_subscription_count() > 0:
                hud_lines = (
                    f"{self.model_id} ({self.input_width}x{self.input_height}) | FPS: {self._fps_ema:4.1f}",
                    f"Inf: {result.inference_ms:5.1f}ms | Tot: {result.total_ms:5.1f}ms | Conf: {result.mean_confidence:4.2f}",
                    f"CPU: {cpu_pct:5.1f}% | RAM: {rss_mb:5.1f}MiB | Thr: {conf_thr:.2f}/{floor_conf_thr:.2f}",
                    f"Suelo:{result.class_ratios['floor']*100:4.0f}% Pared:{result.class_ratios['wall']*100:4.0f}% "
                    f"Obst:{result.class_ratios['obstacle']*100:4.0f}% Pers:{result.class_ratios['person']*100:4.0f}%",
                )

                vis_rgb = render_segmentation_rgb(
                    frame_rgb=frame_rgb,
                    mask=result.mask,
                    overlay_alpha=overlay_alpha,
                    mirror=mirror,
                    show_legend=show_legend,
                    show_hud=show_hud,
                    hud_lines=hud_lines,
                )

                vis_msg = self.bridge.cv2_to_imgmsg(vis_rgb, encoding="rgb8")
                vis_msg.header = msg.header
                self.pub_vis.publish(vis_msg)

            mask_msg = self.bridge.cv2_to_imgmsg(result.mask, encoding="mono8")
            mask_msg.header = msg.header
            self.pub_mask.publish(mask_msg)
            pub_latency_ms = max(0.0, (time.monotonic() - rx_mono) * 1000.0) if rx_mono > 0.0 else result.total_ms

            stamp_sec = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
            stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
            payload = {
                "model_id": self.model_id,
                "architecture": self.runtime_config.spec.architecture,
                "precision": self.runtime_config.spec.precision,
                "normalization": self.runtime_config.preprocess.normalization,
                "model_path": Path(self.model_path).name,
                "input_width": self.input_width,
                "input_height": self.input_height,
                "intra_op_threads": self.intra_op_threads,
                "target_fps": round(target_fps, 2),
                "inference_ms": round(result.inference_ms, 2),
                "preprocess_ms": round(result.preprocess_ms, 2),
                "postprocess_ms": round(result.postprocess_ms, 2),
                "total_ms": round(result.total_ms, 2),
                "queue_wait_ms": round(queue_wait_ms, 2),
                "pub_latency_ms": round(pub_latency_ms, 2),
                "fps": round(self._fps_ema, 2),
                "dropped_frames": dropped,
                "cpu_pct": round(cpu_pct, 1),
                "rss_mb": round(rss_mb, 2),
                "confidence_threshold": round(conf_thr, 2),
                "floor_confidence_threshold": round(floor_conf_thr, 2),
                "temporal_alpha": round(temporal_alpha, 2),
                "mean_confidence": round(result.mean_confidence, 3),
                "class_ratios": {k: result.class_ratios[k] for k in CLASS_KEYS},
                "calibrated": is_calibrated,
                "undistort": undistorted_applied,
                "mirror": mirror,
                "stamp_sec": round(stamp_sec, 6),
                "stamp_ns": stamp_ns,
            }
            metrics_msg = String()
            metrics_msg.data = json.dumps(payload, separators=(",", ":"))
            self.pub_metrics.publish(metrics_msg)

    def destroy_node(self) -> bool:
        self._stop_event.set()
        self._frame_event.set()
        if self._worker.is_alive():
            self._worker.join(timeout=2.0)
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PerceptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

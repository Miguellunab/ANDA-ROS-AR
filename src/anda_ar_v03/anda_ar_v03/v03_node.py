"""Nodo ROS 2 unificado para ANDA V0.3.0 (puente Carina/RGB + percepción ONNX + planificador)."""

from __future__ import annotations

from collections import deque
import copy
import dataclasses
import json
import os
from pathlib import Path
import socket
import struct
import threading
import time
from typing import Any, Dict, Optional

import cv2
from geometry_msgs.msg import Point, PoseStamped
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, Imu
from std_msgs.msg import Int32, String
from visualization_msgs.msg import Marker, MarkerArray

from anda_ar_v03.adaptive_metronome import (
    CUE_MODE_FIXED,
    AdaptiveCueConfig,
    AdaptiveMetronomeController,
    normalize_cue_mode,
)
from anda_ar_v03.audio_metronome import (
    AudioCueStatus,
    MetronomeController,
    classify_bpm_level,
    compute_assistance_modality,
)
from anda_ar_v03.calibration import load_calibration_config, resolve_heights, save_calibration_config
from anda_ar_v03.dev_dashboard import (
    compose_dev_dashboard,
    compose_preview_dashboard,
    compose_spatial_dashboard,
    compose_v033_dashboard,
    compose_v034_dashboard,
)
from anda_ar_v03.gait_cadence import GaitCadenceSnapshot, GaitCadenceTracker
try:
    from anda_ar_v03.gait_engine import EngineStatus, GaitEngine
except ImportError:
    EngineStatus = Any  # type: ignore[assignment,misc]
    GaitEngine = None  # type: ignore[assignment,misc]
from anda_ar_v03.live_video import AsyncVideoRecorder, RenderSnapshot, mux_audio_into_mp4
from anda_ar_v03.session_io import SessionRecorder
from anda_ar_v03.spatial_core import SpatialFloorCore, SpatialStatus

RGB_MAGIC_V1 = 0x41524742  # 'ARGB'
RGB_HDR_V1_FMT = "<IIIIQI"
RGB_HDR_V1_SIZE = struct.calcsize(RGB_HDR_V1_FMT)

RGB_MAGIC_V2 = 0x41524732  # 'ARG2'
RGB_HDR_V2_FMT = "<IIIIQQI"
RGB_HDR_V2_SIZE = struct.calcsize(RGB_HDR_V2_FMT)


def _recv_exact(sock: socket.socket, nbytes: int, stop_evt: threading.Event) -> Optional[bytes]:
    buf = bytearray()
    while len(buf) < nbytes and not stop_evt.is_set():
        try:
            chunk = sock.recv(nbytes - len(buf))
            if not chunk:
                return None
            buf.extend(chunk)
        except socket.timeout:
            continue
        except OSError:
            return None
    return bytes(buf) if len(buf) == nbytes else None


# Parametros tipo 'auto'|true|false: el YAML de lanzamiento convierte `true` en bool y el tipo fijo str
# abortaba el nodo (exit 1) al usar --audio. Con tipado dinamico se aceptan ambos.
_FLEX_PARAM = ParameterDescriptor(dynamic_typing=True)


class AndaV03Node(Node):
    """Coordina telemetría nativa VITURE, segmentación ECO, memoria espacial y visor Dev."""

    def __init__(self) -> None:
        super().__init__("anda_v03_node")
        cv2.setNumThreads(1)

        self.declare_parameter("calibration_file", "")
        self.declare_parameter("models_dir", os.environ.get("ANDA_MODELS_DIR", ""))
        self.declare_parameter("model_id", "auto")
        self.declare_parameter("eye_height_m", -1.0)
        self.declare_parameter("user_stature_m", -1.0)
        self.declare_parameter("physical_eye_height_m", -1.0)
        self.declare_parameter("perception_target_fps", -1.0)
        self.declare_parameter("engine_mode", "ai_v030")
        self.declare_parameter("auto_calibrate", True)
        self.declare_parameter("heading_mode", "auto")
        self.declare_parameter("heading_estimator", "")
        self.declare_parameter("tracker_health", "auto", _FLEX_PARAM)
        self.declare_parameter("show_tile_grid", False)
        self.declare_parameter("step_spacing_m", -1.0)
        self.declare_parameter("tile_grid_spacing_m", -1.0)
        self.declare_parameter("glasses_clean_mode", False)
        self.declare_parameter("preview_ui", False)
        self.declare_parameter("ui_mode", "")
        self.declare_parameter("down_gaze_enabled", "auto", _FLEX_PARAM)
        self.declare_parameter("near_proximity_enabled", "auto", _FLEX_PARAM)
        self.declare_parameter("motion_filter_rate_mode", "auto")
        self.declare_parameter("udp_rx_port", 50051)
        self.declare_parameter("udp_tx_port", 50052)
        self.declare_parameter("rgb_tcp_port", 50053)
        self.declare_parameter("ctrl_udp_port", 50054)
        self.declare_parameter("enable_rgb", True)
        self.declare_parameter("enable_perception", True)
        self.declare_parameter("record_dir", "")
        self.declare_parameter(
            "recordings_root",
            os.environ.get("ANDA_RECORDINGS_DIR", str(Path.home() / "anda-recordings")),
        )
        self.declare_parameter("save_debug_path", "")
        self.declare_parameter("enable_audio_engine", False)
        self.declare_parameter("audio_enabled", "auto", _FLEX_PARAM)
        self.declare_parameter("visual_enabled", "auto", _FLEX_PARAM)
        self.declare_parameter("audio_bpm", -1.0)
        self.declare_parameter("audio_volume", -1.0)
        self.declare_parameter("audio_device", "")
        self.declare_parameter("audio_cue_mode", "")
        self.declare_parameter("audio_nudge_pct", -1.0)
        self.declare_parameter("audio_max_gain_pct", -1.0)

        calib_file = str(self.get_parameter("calibration_file").value or "")
        self.calib = load_calibration_config(calib_file if calib_file else None)

        eye_override = float(self.get_parameter("eye_height_m").value)
        if eye_override > 0.2:
            self.calib.gait.eye_height_m = eye_override
        # Alturas separadas: la fisica (estatura / gafas) no cambia la de render salvo que no se fije esta ultima.
        stature = float(self.get_parameter("user_stature_m").value)
        phys_ovr = float(self.get_parameter("physical_eye_height_m").value)
        if stature > 0.5:
            self.calib.gait.user_stature_m = stature
        if phys_ovr > 0.2:
            self.calib.gait.physical_eye_height_m = phys_ovr
        phys_h, render_h = resolve_heights(
            self.calib.gait.user_stature_m,
            self.calib.gait.physical_eye_height_m,
            eye_override if eye_override > 0.2 else 0.0,
            self.calib.gait.render_height_gain,
        )
        if phys_h > 0.0:
            self.calib.gait.physical_eye_height_m = phys_h
        if eye_override <= 0.2 and (stature > 0.5 or phys_ovr > 0.2) and render_h > 0.0:
            self.calib.gait.eye_height_m = render_h
        fps_override = float(self.get_parameter("perception_target_fps").value)
        if fps_override > 0.0:
            self.calib.gait.perception_target_fps = fps_override
        spacing_override = float(self.get_parameter("step_spacing_m").value)
        if spacing_override > 0.15:
            self.calib.spatial_dev.step_spacing_m = spacing_override
        grid_override = float(self.get_parameter("tile_grid_spacing_m").value)
        if grid_override > 0.20:
            self.calib.spatial_dev.tile_grid_spacing_m = grid_override

        self.engine_mode = str(self.get_parameter("engine_mode").value or "ai_v030").strip().lower()
        models_dir = str(self.get_parameter("models_dir").value)
        model_id = str(self.get_parameter("model_id").value)
        enable_perc = bool(self.get_parameter("enable_perception").value) and (self.engine_mode != "spatial_dev")
        plan_period = 0.033 if self.engine_mode == "spatial_dev" else 0.040

        self.engine: Optional[GaitEngine] = None
        self.spatial_core: Optional[SpatialFloorCore] = None
        if self.engine_mode == "spatial_dev":
            auto_cal = bool(self.get_parameter("auto_calibrate").value)
            raw_hdg = str(self.get_parameter("heading_mode").value or "").strip()
            hdg_mode = None if raw_hdg in ("", "auto") else raw_hdg
            raw_dg = str(self.get_parameter("down_gaze_enabled").value or "").strip().lower()
            if raw_dg in ("true", "1", "yes"):
                self.calib.spatial_dev.down_gaze_enabled = True
            elif raw_dg in ("false", "0", "no"):
                self.calib.spatial_dev.down_gaze_enabled = False
            raw_he = str(self.get_parameter("heading_estimator").value or "").strip().lower()
            if raw_he in ("legacy", "gait_cycle"):
                self.calib.spatial_dev.heading_estimator = raw_he
            raw_th = str(self.get_parameter("tracker_health").value or "").strip().lower()
            if raw_th in ("true", "1", "yes", "on"):
                self.calib.spatial_dev.tracker_health_enabled = True
            elif raw_th in ("false", "0", "no", "off"):
                self.calib.spatial_dev.tracker_health_enabled = False
            raw_np = str(self.get_parameter("near_proximity_enabled").value or "").strip().lower()
            if raw_np in ("true", "1", "yes"):
                self.calib.spatial_dev.near_proximity_enabled = True
            elif raw_np in ("false", "0", "no"):
                self.calib.spatial_dev.near_proximity_enabled = False
            raw_mf = str(self.get_parameter("motion_filter_rate_mode").value or "").strip().lower()
            if raw_mf in ("adaptive", "fixed", "legacy_60hz"):
                self.calib.spatial_dev.motion_filter_rate_mode = raw_mf
            if (
                self.calib.spatial_dev.motion_filter_rate_mode != "legacy_60hz"
                and abs(float(self.calib.spatial_dev.motion_filter_fs_hz) - 30.303) < 0.2
            ):
                self.calib.spatial_dev.motion_filter_fs_hz = round(1.0 / plan_period, 3)
            show_grid = bool(self.get_parameter("show_tile_grid").value)
            self.spatial_core = SpatialFloorCore(
                self.calib,
                auto_calibrate_on_lock=auto_cal,
                heading_mode=hdg_mode,
                show_tile_grid=show_grid,
            )
        else:
            if GaitEngine is None:
                raise RuntimeError(
                    "GaitEngine requiere anda_ar_perception y anda_ar_v02 (use engine_mode:=spatial_dev)."
                )
            self.engine = GaitEngine(
                self.calib,
                models_dir=models_dir,
                model_id=model_id,
                enable_perception=enable_perc,
            )
        self._lock = threading.Lock()

        rx_port = int(self.get_parameter("udp_rx_port").value)
        tx_port = int(self.get_parameter("udp_tx_port").value)
        self.rgb_tcp_port = int(self.get_parameter("rgb_tcp_port").value)
        ctrl_udp_port = int(self.get_parameter("ctrl_udp_port").value)
        self.enable_rgb = bool(self.get_parameter("enable_rgb").value)
        self.recordings_root = Path(str(self.get_parameter("recordings_root").value))
        self.save_debug_path = str(self.get_parameter("save_debug_path").value or "")

        self.rx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.rx_sock.bind(("127.0.0.1", rx_port))
        self.rx_sock.setblocking(False)

        self.ctrl_sock: Optional[socket.socket] = None
        if ctrl_udp_port > 0:
            self.ctrl_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.ctrl_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.ctrl_sock.bind(("127.0.0.1", ctrl_udp_port))
            self.ctrl_sock.setblocking(False)

        self.tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.tx_addr = ("127.0.0.1", tx_port)

        self.pose_pub = self.create_publisher(PoseStamped, "/anda/pose", 10)
        self.imu_pub = self.create_publisher(Imu, "/anda/imu", 20)
        self.tracking_pub = self.create_publisher(Int32, "/anda/tracking_status", 10)
        self.rgb_comp_pub = self.create_publisher(CompressedImage, "/anda/rgb/image_raw/compressed", 5)
        self.lines_pub = self.create_publisher(MarkerArray, "/anda/v03/gait_lines", 10)
        self.status_pub = self.create_publisher(String, "/anda/v03/status", 10)
        self.debug_pub = self.create_publisher(CompressedImage, "/anda/v03/debug_image/compressed", 2)

        self.ctrl_sub = self.create_subscription(String, "/anda/v03/control", self._on_control, 10)

        self._stop_evt = threading.Event()
        self._frame_evt = threading.Event()
        self._render_evt = threading.Event()
        self._video_lock = threading.Lock()
        self._video: Optional[AsyncVideoRecorder] = None
        self._video_dir: Optional[Path] = None
        self._video_finalizers: list = []
        self._render_thread: Optional[threading.Thread] = None
        self._rgb_rx_count = 0
        self._render_count = 0
        self._plan_count = 0
        self._udp_rx_count = 0
        self._core_metrics_path = os.environ.get("ANDA_CORE_METRICS_PATH", "").strip()
        self._plan_ms_win: deque = deque(maxlen=120)
        self._metrics_prev_tp = time.monotonic()
        self._metrics_prev_counts = (0, 0, 0, 0)
        self._pending_bgr: Optional[np.ndarray] = None
        self._pending_cap_ns: int = 0
        self._pending_seq: int = 0

        self._show_seg = True
        self._hud_on = False
        self.glasses_clean_mode = bool(self.get_parameter("glasses_clean_mode").value) or bool(
            self.calib.spatial_dev.glasses_clean_mode
        )
        self.preview_ui = bool(self.get_parameter("preview_ui").value)
        raw_ui_mode = str(self.get_parameter("ui_mode").value or "").strip().lower()
        self.ui_mode = raw_ui_mode if raw_ui_mode else ("v032" if self.preview_ui else "legacy")
        if self.ui_mode in ("v033", "v034"):
            self.preview_ui = True
        self._selected_param = "spacing"
        self._save_toast = ""
        self._save_toast_until = 0.0
        self._highlight_proj = True
        self._param_rev = 0
        self._rec_start_ns = 0
        self._incident_seq = 0
        self._last_status_sp: Optional[SpatialStatus] = None

        raw_vis = str(self.get_parameter("visual_enabled").value or "").strip().lower()
        if raw_vis in ("true", "1", "yes", "on"):
            self._visual_enabled = True
        elif raw_vis in ("false", "0", "no", "off"):
            self._visual_enabled = False
        else:
            self._visual_enabled = bool(self.calib.audio_cueing.visual_enabled_on_start)

        raw_aud = str(self.get_parameter("audio_enabled").value or "").strip().lower()
        if raw_aud in ("true", "1", "yes", "on"):
            self.calib.audio_cueing.enabled_on_start = True
        elif raw_aud in ("false", "0", "no", "off"):
            self.calib.audio_cueing.enabled_on_start = False

        bpm_ovr = float(self.get_parameter("audio_bpm").value)
        if bpm_ovr > 0.0:
            self.calib.audio_cueing.bpm = float(np.clip(bpm_ovr, 30.0, 240.0))
        vol_ovr = float(self.get_parameter("audio_volume").value)
        if 0.0 <= vol_ovr <= 1.0:
            self.calib.audio_cueing.volume = float(vol_ovr)
        dev_ovr = str(self.get_parameter("audio_device").value or "").strip()

        raw_cue_mode = str(self.get_parameter("audio_cue_mode").value or "").strip()
        if raw_cue_mode:
            self.calib.audio_cueing.cue_mode = normalize_cue_mode(raw_cue_mode)
        max_gain_ovr = float(self.get_parameter("audio_max_gain_pct").value)
        if max_gain_ovr >= 0.0:
            self.calib.audio_cueing.max_gain_pct = float(np.clip(max_gain_ovr, 0.0, 10.0))
        else:
            self.calib.audio_cueing.max_gain_pct = float(np.clip(self.calib.audio_cueing.max_gain_pct, 0.0, 10.0))
        nudge_ovr = float(self.get_parameter("audio_nudge_pct").value)
        if nudge_ovr >= 0.0:
            self.calib.audio_cueing.nudge_pct = float(np.clip(nudge_ovr, 0.0, self.calib.audio_cueing.max_gain_pct))
        else:
            self.calib.audio_cueing.nudge_pct = float(
                np.clip(self.calib.audio_cueing.nudge_pct, 0.0, self.calib.audio_cueing.max_gain_pct)
            )

        self._gait_tracker = GaitCadenceTracker(fs_hz=60.0)
        self._last_pose_gen = 0
        self._pose_t0_ns: Optional[int] = None
        self._last_beat_ns_cache = 0
        self._cur_bpm_cache = float(self.calib.audio_cueing.bpm)
        self._pending_adaptive_bpm: Optional[tuple] = None
        ac_cfg = self.calib.audio_cueing
        self._adaptive_ctrl = AdaptiveMetronomeController(
            config=AdaptiveCueConfig(
                cue_mode=ac_cfg.cue_mode,
                nudge_pct=ac_cfg.nudge_pct,
                max_gain_pct=ac_cfg.max_gain_pct,
                min_bpm=ac_cfg.min_bpm,
                max_bpm=ac_cfg.max_bpm,
                max_step_bpm=ac_cfg.max_step_bpm,
                adjust_interval_s=ac_cfg.adjust_interval_s,
            ),
            initial_bpm=ac_cfg.bpm,
        )

        enable_audio_eng = bool(self.get_parameter("enable_audio_engine").value) or (self.ui_mode == "v034")
        self._metronome: Optional[MetronomeController] = None
        self._audio_recording_active = False
        if enable_audio_eng:
            self._metronome = MetronomeController(
                config=self.calib.audio_cueing,
                device_override=dev_ovr or None,
                on_beat=self._on_metronome_beat,
                on_state_change=self._on_metronome_state_change,
            )
            ok_audio = self._metronome.start()
            ast = self._current_audio_status()
            if ok_audio:
                self.get_logger().info(
                    f"Audio metronome ready: mode={ast.device_mode} dev='{ast.device_name}' "
                    f"viture={ast.device_matched_viture} sr={ast.sample_rate:.0f}Hz lat={ast.output_latency_ms:.1f}ms "
                    f"bpm={ast.bpm:.0f} vol={ast.volume:.2f} enabled={ast.audio_enabled}"
                )
            else:
                self.get_logger().warn(f"Audio metronome unavailable: {ast.backend_error}")

        self._recorder_lock = threading.Lock()
        self._recorder: Optional[SessionRecorder] = None
        rec_dir = str(self.get_parameter("record_dir").value or "")
        if rec_dir:
            self._start_recording(Path(rec_dir))

        self._last_debug_tp = 0.0
        self._last_save_tp = 0.0
        self._last_log_tp = time.monotonic()

        self._rgb_thread: Optional[threading.Thread] = None
        if self.enable_rgb:
            self._rgb_thread = threading.Thread(target=self._rgb_tcp_loop, daemon=True)
            self._rgb_thread.start()

        self._perc_thread: Optional[threading.Thread] = None
        if enable_perc and self.engine is not None and self.engine.segmenter is not None:
            self._perc_thread = threading.Thread(target=self._perception_loop, daemon=True)
            self._perc_thread.start()

        self._banner_sent = False
        self.poll_timer = self.create_timer(0.015, self._poll_udp)
        self.plan_timer = self.create_timer(plan_period, self._tick_plan)
        if self.engine_mode == "spatial_dev":
            self._render_thread = threading.Thread(target=self._render_loop, name="anda-render", daemon=True)
            self._render_thread.start()

        if self.engine_mode == "spatial_dev":
            assert self.spatial_core is not None
            ver_tag = "V0.3.4" if self.ui_mode == "v034" else ("V0.3.3" if self.ui_mode == "v033" else "V0.3.1")
            self.get_logger().info(
                f"ANDA {ver_tag} ready [spatial_dev, NO AI] | UDP :{rx_port} -> ROS2 -> UDP :{tx_port}, RGB TCP :{self.rgb_tcp_port} | "
                f"heading={self.spatial_core.cfg.heading_mode} prox={self.spatial_core.cfg.near_proximity_enabled} "
                f"motion_filter={self.spatial_core.cfg.motion_filter_rate_mode} auto_calib={self.spatial_core.auto_calibrate_on_lock} "
                f"visual={self._visual_enabled}"
            )
        else:
            assert self.engine is not None
            self.get_logger().info(
                f"ANDA V0.3.0 ready | UDP :{rx_port} -> ROS2 -> UDP :{tx_port}, RGB TCP :{self.rgb_tcp_port} | "
                f"model={self.engine.active_model_id}, proc={self.calib.gait.process_width}x{self.calib.gait.process_height}@{self.calib.gait.perception_target_fps:.1f}Hz"
            )

    def _current_audio_status(self) -> AudioCueStatus:
        with self._lock:
            st_cur = self._last_status_sp
            vis_en = self._visual_enabled
            gsnap: GaitCadenceSnapshot = self._gait_tracker.snapshot()
            actrl = self._adaptive_ctrl
            extra = {
                "cue_mode": actrl.mode,
                "adaptive_state": actrl.state,
                "baseline_cadence_spm": actrl.baseline_spm,
                "cap_bpm": actrl.cap_bpm,
                "target_bpm": actrl.desired_bpm,
                "nudge_pct": actrl.cfg.nudge_pct,
                "max_gain_pct": actrl.cfg.max_gain_pct,
                "step_count": gsnap.step_count,
                "cadence_confidence": gsnap.confidence,
                "step_length_m": gsnap.step_length_m,
                "step_cv_pct": gsnap.step_cv_pct,
                "last_step_beat_async_ms": gsnap.last_step_beat_async_ms,
                "calibration_progress": actrl.calibration_progress,
            }
        cad = gsnap.cadence_spm
        if self._metronome is not None:
            return self._metronome.get_status(
                visual_enabled=vis_en,
                estimated_cadence_spm=cad,
                extra_fields=extra,
            )
        ac = self.calib.audio_cueing
        return AudioCueStatus(
            visual_enabled=vis_en,
            audio_enabled=False,
            modality=compute_assistance_modality(vis_en, False),
            bpm=float(ac.bpm),
            bpm_level=classify_bpm_level(ac.bpm, ac.bpm_presets),
            bpm_presets=tuple(ac.bpm_presets),
            volume=float(ac.volume),
            device_name="Desactivado",
            device_uid="",
            device_transport="",
            device_matched_viture=False,
            device_mode="",
            sample_rate=48000.0,
            output_latency_ms=0.0,
            beat_count=0,
            last_beat_mono_ns=0,
            last_beat_error_ms=0.0,
            backend_ready=False,
            estimated_cadence_spm=cad,
            cue_mode=str(extra["cue_mode"]),
            adaptive_state=str(extra["adaptive_state"]),
            baseline_cadence_spm=extra["baseline_cadence_spm"],
            cap_bpm=extra["cap_bpm"],
            target_bpm=extra["target_bpm"],
            nudge_pct=float(extra["nudge_pct"]),
            max_gain_pct=float(extra["max_gain_pct"]),
            step_count=int(extra["step_count"]),
            cadence_confidence=float(extra["cadence_confidence"]),
            step_length_m=extra["step_length_m"],
            step_cv_pct=extra["step_cv_pct"],
            last_step_beat_async_ms=extra["last_step_beat_async_ms"],
            calibration_progress=float(extra["calibration_progress"]),
        )

    def _apply_adaptive_bpm(self, new_bpm: float, reason: str, is_initial_lock: bool, trigger: str) -> None:
        if self._metronome is None:
            return
        applied_bpm = self._metronome.set_bpm(float(new_bpm))
        self.calib.audio_cueing.bpm = applied_bpm
        with self._lock:
            self._cur_bpm_cache = applied_bpm
            actrl = self._adaptive_ctrl
            base_spm = actrl.baseline_spm
            cap_bpm = actrl.cap_bpm
            cue_mode = actrl.mode
            ad_state = actrl.state
            gsnap = self._gait_tracker.snapshot()
        ast = self._current_audio_status()
        if is_initial_lock:
            self._save_toast = f"BASE {base_spm:.1f} -> {applied_bpm:.1f} BPM" if base_spm is not None else f"LOCK {applied_bpm:.1f} BPM"
            self._save_toast_until = time.monotonic() + 3.0
        now_ns = time.monotonic_ns()
        with self._recorder_lock:
            if self._recorder is not None:
                self._recorder.write_audio_event(
                    {
                        "type": "ADAPTIVE_BPM_UPDATE",
                        "mono_ns": now_ns,
                        "t_rel_s": round(max(0.0, (now_ns - self._rec_start_ns) * 1e-9), 6) if self._rec_start_ns else 0.0,
                        "trigger": trigger,
                        "reason": reason,
                        "is_initial_lock": bool(is_initial_lock),
                        "bpm": applied_bpm,
                        "cue_mode": cue_mode,
                        "adaptive_state": ad_state,
                        "baseline_cadence_spm": base_spm,
                        "cap_bpm": cap_bpm,
                        "estimated_cadence_spm": gsnap.cadence_spm,
                        "cadence_confidence": gsnap.confidence,
                        "step_count": gsnap.step_count,
                        "audio_enabled": ast.audio_enabled,
                        "assistance_modality": ast.modality,
                    }
                )

    def _on_metronome_beat(self, beat_ev: Dict[str, Any]) -> None:
        act_ns = int(beat_ev.get("actual_output_mono_ns", 0))
        sched_ns = int(beat_ev.get("scheduled_mono_ns", 0))
        beat_bpm = float(beat_ev.get("bpm", self._cur_bpm_cache))
        pending_apply: Optional[tuple] = None
        with self._lock:
            st_cur = self._last_status_sp
            vis_en = self._visual_enabled
            if act_ns > 0:
                self._last_beat_ns_cache = act_ns
            self._cur_bpm_cache = beat_bpm
            self._gait_tracker.record_beat_for_async(act_ns, beat_bpm)
            if self._pending_adaptive_bpm is not None:
                pending_apply = self._pending_adaptive_bpm
                self._pending_adaptive_bpm = None
        if pending_apply is not None:
            pend_bpm, _, pend_reason, pend_lock = pending_apply
            self._apply_adaptive_bpm(pend_bpm, pend_reason, pend_lock, trigger="on_beat")
        motion_state = st_cur.motion_state if st_cur is not None else None
        ast = self._current_audio_status()
        rec_payload = {
            "type": "METRONOME_BEAT",
            "mono_ns": act_ns or int(beat_ev.get("render_callback_mono_ns", time.monotonic_ns())),
            "beat_index": int(beat_ev.get("beat_index", ast.beat_count)),
            "segment_beat_idx": int(beat_ev.get("segment_beat_idx", 0)),
            "scheduled_mono_ns": sched_ns,
            "render_callback_mono_ns": int(beat_ev.get("render_callback_mono_ns", 0)),
            "host_time_mono_ns": int(beat_ev.get("host_time_mono_ns", 0)),
            "actual_output_mono_ns": act_ns,
            "timing_error_ms": round(float(beat_ev.get("timing_error_ms", 0.0)), 4),
            "t_rel_scheduled_s": round(max(0.0, (sched_ns - self._rec_start_ns) * 1e-9), 6) if (self._rec_start_ns and sched_ns) else None,
            "t_rel_actual_s": round(max(0.0, (act_ns - self._rec_start_ns) * 1e-9), 6) if (self._rec_start_ns and act_ns) else None,
            "bpm": beat_bpm,
            "bpm_level": classify_bpm_level(beat_bpm, ast.bpm_presets),
            "volume": round(float(beat_ev.get("volume", ast.volume)), 3),
            "visual_enabled": vis_en,
            "audio_enabled": ast.audio_enabled,
            "assistance_modality": ast.modality,
            "motion_state": motion_state,
            "estimated_cadence_spm": ast.estimated_cadence_spm,
            "cue_mode": ast.cue_mode,
            "adaptive_state": ast.adaptive_state,
            "baseline_cadence_spm": ast.baseline_cadence_spm,
            "cap_bpm": ast.cap_bpm,
            "step_count": ast.step_count,
            "cadence_confidence": ast.cadence_confidence,
            "step_length_m": ast.step_length_m,
            "step_cv_pct": ast.step_cv_pct,
            "last_step_beat_async_ms": ast.last_step_beat_async_ms,
            "audio_device_name": ast.device_name,
            "audio_device_matched_viture": ast.device_matched_viture,
        }
        with self._recorder_lock:
            if self._recorder is not None:
                self._recorder.write_audio_event(rec_payload)
        self._render_evt.set()

    def _on_metronome_state_change(self, change_ev: Dict[str, Any]) -> None:
        now_ns = time.monotonic_ns()
        ast = self._current_audio_status()
        with self._recorder_lock:
            if self._recorder is not None:
                self._recorder.write_audio_event(
                    {
                        "type": f"AUDIO_ENGINE_{str(change_ev.get('kind', 'STATE')).upper()}",
                        "mono_ns": now_ns,
                        "t_rel_s": round(max(0.0, (now_ns - self._rec_start_ns) * 1e-9), 6) if self._rec_start_ns else 0.0,
                        "bpm": ast.bpm,
                        "bpm_level": ast.bpm_level,
                        "volume": ast.volume,
                        "visual_enabled": ast.visual_enabled,
                        "audio_enabled": ast.audio_enabled,
                        "assistance_modality": ast.modality,
                    }
                )

    def _start_recording(self, target_dir: Optional[Path] = None) -> Path:
        start_wav_path: Optional[Path] = None
        with self._lock:
            self._gait_tracker.reset(clear_total_steps=True)
        ast = self._current_audio_status()
        with self._recorder_lock:
            if self._recorder is not None:
                return self._recorder.root
            out = target_dir or (self.recordings_root / f"session_{time.strftime('%Y%m%d_%H%M%S')}")
            if self.ui_mode == "v034":
                ver = "0.3.4-preview"
            elif self.ui_mode == "v033":
                ver = "0.3.3-preview"
            elif self.engine_mode == "spatial_dev":
                ver = "0.3.1"
            else:
                ver = "0.3.0"
            self._rec_start_ns = time.monotonic_ns()
            self._recorder = SessionRecorder(
                out,
                meta={
                    "version": ver,
                    "engine_mode": self.engine_mode,
                    "calibration": self.calib.to_dict(),
                    "audio_device": {
                        "name": ast.device_name,
                        "uid": ast.device_uid,
                        "transport": ast.device_transport,
                        "matched_viture": ast.device_matched_viture,
                        "mode": ast.device_mode,
                        "sample_rate": ast.sample_rate,
                        "output_latency_ms": ast.output_latency_ms,
                    },
                },
            )
            self._recorder.write_event(
                self._rec_start_ns,
                "PARAMS_SNAPSHOT",
                {"param_rev": self._param_rev, "calibration": self.calib.to_dict()},
            )
            init_payload = {
                "visual_enabled": ast.visual_enabled,
                "audio_enabled": ast.audio_enabled,
                "assistance_modality": ast.modality,
                "bpm": ast.bpm,
                "bpm_level": ast.bpm_level,
                "volume": ast.volume,
                "device_name": ast.device_name,
                "device_uid": ast.device_uid,
                "matched_viture": ast.device_matched_viture,
                "sample_rate": ast.sample_rate,
                "output_latency_ms": ast.output_latency_ms,
            }
            self._recorder.write_event(self._rec_start_ns, "AUDIO_DEVICE_SELECTED", init_payload)
            self._recorder.write_audio_event(
                {"type": "ASSISTANCE_MODALITY_INITIAL", "mono_ns": self._rec_start_ns, "t_rel_s": 0.0, **init_payload}
            )
            self.get_logger().info(f"Recording session -> {out}")
            with self._video_lock:
                self._video_dir = out
                self._video = None
            if self._metronome is not None and ast.backend_ready:
                start_wav_path = out / "metronome_audio.wav"
                self._audio_recording_active = True
        if start_wav_path is not None and self._metronome is not None:
            rec_st = self._metronome.start_audio_recording(start_wav_path)
            if rec_st is not None:
                try:
                    (start_wav_path.parent / "audio_meta.json").write_text(
                        json.dumps(rec_st, indent=2) + "\n", encoding="utf-8"
                    )
                except OSError:
                    pass
        return out

    def _video_detach(self, audio_rec_info: Optional[Dict[str, Any]] = None) -> None:
        """Cierra el MP4 en un hilo aparte (el algoritmo no espera a ffmpeg)."""
        with self._video_lock:
            vid = self._video
            vdir = self._video_dir
            self._video = None
            self._video_dir = None
        if vid is None:
            return
        th = threading.Thread(
            target=self._finalize_video,
            args=(vid, vdir, audio_rec_info),
            name="anda-video-finalize",
        )
        th.start()
        self._video_finalizers.append(th)

    def _finalize_video(
        self,
        vid: AsyncVideoRecorder,
        vdir: Optional[Path],
        audio_rec_info: Optional[Dict[str, Any]] = None,
    ) -> None:
        stats = vid.close()
        if (
            audio_rec_info is not None
            and not stats.get("failed")
            and int(stats.get("first_write_mono_ns", 0)) > 0
            and int(audio_rec_info.get("audio_start_mono_ns", 0)) > 0
            and audio_rec_info.get("wav_path")
        ):
            wav_p = Path(str(audio_rec_info["wav_path"]))
            if wav_p.is_file():
                mux_res = mux_audio_into_mp4(
                    stats["video"],
                    wav_p,
                    stats["video"],
                    video_start_mono_ns=int(stats["first_write_mono_ns"]),
                    audio_start_mono_ns=int(audio_rec_info["audio_start_mono_ns"]),
                    video_duration_s=float(stats.get("duration_s", 0.0)),
                )
                stats["audio_mux"] = mux_res
                self.get_logger().info(
                    f"Audio mux MP4: ok={mux_res.get('mux_ok')} offset={mux_res.get('audio_offset_ms')}ms "
                    f"dur={mux_res.get('audio_duration_s')}s"
                )
        self.get_logger().info(
            f"Video MP4 listo: {stats['video']} | {stats['frames_written']} fotogramas, "
            f"{stats['effective_fps']} fps efectivos, {stats['frames_dropped']} descartados, enc={stats['encoder']}"
        )
        if vdir is not None:
            try:
                (vdir / "video_stats.json").write_text(json.dumps(stats, indent=2) + "\n", encoding="utf-8")
            except OSError:
                pass

    def _render_loop(self) -> None:
        """Compone el visor fuera del tick del algoritmo: publica al visor Mac y alimenta el MP4."""
        last_perf_tp = time.monotonic()
        perf_prev = (0, 0, 0)
        last_rec_rgb_ns = -1
        while not self._stop_evt.is_set():
            self._render_evt.wait(timeout=0.12)
            self._render_evt.clear()
            if self._stop_evt.is_set():
                break
            if self.spatial_core is None:
                continue
            now_s = time.monotonic()
            need_debug = self.debug_pub.get_subscription_count() > 0
            need_save = bool(self.save_debug_path) and (now_s - self._last_save_tp) >= 0.8
            with self._video_lock:
                rec_wanted = self._video_dir is not None
            if not (need_debug or need_save or rec_wanted):
                continue

            with self._lock:
                st_src = self._last_status_sp
                if st_src is None:
                    continue
                st_loc = dataclasses.replace(
                    st_src, lines_snapshot=[copy.copy(ln) for ln in st_src.lines_snapshot]
                )
                snap = RenderSnapshot(self.spatial_core, st_loc.recenter_gen)
            is_rec = rec_wanted
            toast = self._save_toast if now_s <= self._save_toast_until else ""
            try:
                if self.ui_mode == "v034":
                    ast = self._current_audio_status()
                    dash = compose_v034_dashboard(
                        snap,
                        st_loc,
                        audio_status=ast,
                        recording=is_rec,
                        selected_param=self._selected_param,
                        save_toast=toast,
                        highlight_projection_area=self._highlight_proj,
                        incident_count=self._incident_seq,
                    )
                elif self.ui_mode == "v033":
                    dash = compose_v033_dashboard(
                        snap,
                        st_loc,
                        recording=is_rec,
                        selected_param=self._selected_param,
                        save_toast=toast,
                        highlight_projection_area=self._highlight_proj,
                        incident_count=self._incident_seq,
                    )
                elif self.preview_ui:
                    dash = compose_preview_dashboard(
                        snap, st_loc, recording=is_rec, selected_param=self._selected_param, save_toast=toast
                    )
                else:
                    dash = compose_spatial_dashboard(snap, st_loc, recording=is_rec)
            except Exception as exc:  # no debe tumbar el hilo de render
                self.get_logger().warn(f"render error: {exc}")
                continue
            self._render_count += 1

            # 1) MP4 asincrono: solo fotogramas RGB nuevos reales (sin duplicados artificiales)
            if rec_wanted and snap.latest_rgb_mono_ns > 0 and snap.latest_rgb_mono_ns != last_rec_rgb_ns:
                last_rec_rgb_ns = snap.latest_rgb_mono_ns
                with self._video_lock:
                    if self._video_dir is not None and self._video is None:
                        vid = AsyncVideoRecorder(
                            self._video_dir / f"{self._video_dir.name}.mp4", dash.shape[1], dash.shape[0]
                        )
                        if vid.start():
                            self._video = vid
                            self.get_logger().info(f"Grabando MP4 ({vid.encoder}) -> {vid.out_path}")
                        else:
                            self._video_dir = None
                            self.get_logger().warn("No se pudo iniciar ffmpeg: sin MP4 en vivo (use export-video)")
                    cur_vid = self._video
                if cur_vid is not None:
                    cur_vid.submit(dash)

            # 2) Visor Mac / depuracion
            if need_debug or need_save:
                ok, enc = cv2.imencode(".jpg", dash, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
                if ok:
                    jpg_bytes = enc.tobytes()
                    if need_debug:
                        msg = CompressedImage()
                        msg.header.stamp = self.get_clock().now().to_msg()
                        msg.header.frame_id = "anda_dev_dashboard"
                        msg.format = "jpeg"
                        msg.data = jpg_bytes
                        self.debug_pub.publish(msg)
                    if need_save:
                        try:
                            p = Path(self.save_debug_path)
                            p.parent.mkdir(parents=True, exist_ok=True)
                            tmp = p.with_name(p.name + ".tmp")
                            tmp.write_bytes(jpg_bytes)
                            tmp.replace(p)
                            self._last_save_tp = now_s
                        except OSError:
                            pass

            if (now_s - last_perf_tp) >= 5.0:
                dt = now_s - last_perf_tp
                cur = (self._rgb_rx_count, self._render_count, self._plan_count)
                self.get_logger().info(
                    f"[perf] rgb={(cur[0] - perf_prev[0]) / dt:.1f}Hz render={(cur[1] - perf_prev[1]) / dt:.1f}Hz "
                    f"plan={(cur[2] - perf_prev[2]) / dt:.1f}Hz"
                )
                perf_prev = cur
                last_perf_tp = now_s

    def _stop_recording(self) -> None:
        audio_rec_info: Optional[Dict[str, Any]] = None
        rec_root: Optional[Path] = None
        should_stop_audio = False
        with self._recorder_lock:
            if self._recorder is None:
                return
            rec_root = self._recorder.root
            counts = self._recorder.close()
            self.get_logger().info(f"Recording stopped ({counts['poses']} poses, {counts['frames']} frames)")
            should_stop_audio = self._audio_recording_active
            self._audio_recording_active = False
            self._recorder = None

        if should_stop_audio and self._metronome is not None:
            audio_rec_info = self._metronome.stop_audio_recording()
            if (
                (audio_rec_info is None or int(audio_rec_info.get("audio_start_mono_ns", 0)) <= 0)
                and rec_root is not None
                and (rec_root / "audio_meta.json").is_file()
            ):
                try:
                    am = json.loads((rec_root / "audio_meta.json").read_text(encoding="utf-8"))
                    if int(am.get("audio_start_mono_ns", 0)) > 0:
                        merged = dict(audio_rec_info or {})
                        merged["audio_start_mono_ns"] = int(am["audio_start_mono_ns"])
                        merged.setdefault("wav_path", str(rec_root / "metronome_audio.wav"))
                        audio_rec_info = merged
                except Exception:
                    pass
            if audio_rec_info is not None and rec_root is not None:
                try:
                    (rec_root / "audio_meta.json").write_text(
                        json.dumps(audio_rec_info, indent=2) + "\n", encoding="utf-8"
                    )
                except OSError:
                    pass
                try:
                    meta_p = rec_root / "meta.json"
                    if meta_p.is_file():
                        m = json.loads(meta_p.read_text(encoding="utf-8"))
                        m["audio_recording"] = audio_rec_info
                        meta_p.write_text(json.dumps(m, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
                except Exception:
                    pass

        self._video_detach(audio_rec_info)
        if rec_root is not None:
            manifest = os.environ.get("ANDA_SESSION_MANIFEST", "").strip()
            mp4_path = rec_root / f"{rec_root.name}.mp4"
            if manifest and not mp4_path.is_file() and int(counts.get("frames", 0)) > 0 and int(counts.get("states", 0)) > 0:
                try:
                    mp = Path(manifest)
                    mp.parent.mkdir(parents=True, exist_ok=True)
                    with mp.open("a", encoding="utf-8") as fp:
                        fp.write(str(rec_root) + "\n")
                except OSError:
                    pass

    def _send_native_cmd(self, payload: dict) -> None:
        try:
            self.tx_sock.sendto(json.dumps(payload).encode("utf-8"), self.tx_addr)
        except OSError:
            pass

    def _record_event(self, event_type: str, payload: Optional[dict] = None) -> None:
        with self._recorder_lock:
            if self._recorder is not None:
                self._recorder.write_event(time.monotonic_ns(), event_type, payload)

    def _record_params_snapshot(self, trigger: str) -> None:
        self._param_rev += 1
        self._record_event(
            "PARAMS_SNAPSHOT",
            {"param_rev": self._param_rev, "trigger": trigger, "calibration": self.calib.to_dict()},
        )

    def _on_control(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        if isinstance(data, dict):
            self._handle_control_dict(data)

    def _handle_control_dict(self, data: dict) -> None:
        cmd = str(data.get("cmd", "")).lower()
        now_s = time.monotonic()
        if cmd == "recenter":
            self._send_native_cmd({"cmd": "recenter"})
            self._record_event("RECENTER_CMD")
        elif cmd == "toggle_seg":
            self._show_seg = not self._show_seg
        elif cmd == "toggle_hud":
            self._hud_on = not self._hud_on
            self._send_native_cmd({"cmd": "hud", "show": self._hud_on})
        elif cmd == "toggle_record":
            with self._recorder_lock:
                is_rec = self._recorder is not None
            if is_rec:
                self._stop_recording()
            else:
                self._start_recording()
        elif cmd == "eye_height_delta":
            delta = float(data.get("delta", 0.0))
            with self._lock:
                if self.spatial_core is not None:
                    self.spatial_core.adjust_floor_height(delta, now_s)
                elif self.engine is not None:
                    self.engine.set_eye_height(self.engine.eye_height_m + delta)
            self._record_event("HEIGHT_ADJUST", {"delta": delta})
            self._record_params_snapshot("eye_height_delta")
        elif cmd == "calibrate_floor" and self.spatial_core is not None:
            with self._lock:
                ok = self.spatial_core.calibrate_standing(now_s)
            if ok:
                self._record_event("FLOOR_CALIBRATED", {"eye_height_m": self.spatial_core.eye_height_m})
        elif cmd == "calibrate_touch" and self.spatial_core is not None:
            with self._lock:
                ok = self.spatial_core.calibrate_floor_touch(now_s)
            if ok:
                self._record_event("FLOOR_CALIBRATED_TOUCH", {"touch_offset_m": self.spatial_core.cfg.touch_offset_m})
        elif cmd == "toggle_grid" and self.spatial_core is not None:
            with self._lock:
                self.spatial_core.toggle_tile_grid(now_s)
        elif cmd == "toggle_heading_lock" and self.spatial_core is not None:
            with self._lock:
                mode_val = self.spatial_core.toggle_heading_mode(now_s)
            self._record_event("HEADING_MODE", {"mode": mode_val})
            self._record_params_snapshot("toggle_heading_lock")
        elif cmd == "cycle_heading_mode" and self.spatial_core is not None:
            with self._lock:
                mode_val = self.spatial_core.cycle_heading_mode(now_s)
            self._record_event("HEADING_MODE", {"mode": mode_val})
            self._record_params_snapshot("cycle_heading_mode")
        elif cmd in ("toggle_heading_estimator", "set_heading_estimator") and self.spatial_core is not None:
            with self._lock:
                if cmd == "set_heading_estimator":
                    est_val = self.spatial_core.set_heading_estimator(str(data.get("estimator", "")), now_s)
                else:
                    est_val = self.spatial_core.toggle_heading_estimator(now_s)
            self._record_event("HEADING_ESTIMATOR", {"estimator": est_val, "heading_mode": self.spatial_core.cfg.heading_mode})
            self.get_logger().info(
                f"Estimador de rumbo -> {'NUEVO (ciclo de marcha)' if est_val == 'gait_cycle' else 'ORIGINAL (ventana 0.45 s)'} "
                f"| modo={self.spatial_core.cfg.heading_mode}"
            )
            self._record_params_snapshot("toggle_heading_estimator")
        elif cmd == "toggle_tracker_health" and self.spatial_core is not None:
            with self._lock:
                on = self.spatial_core.toggle_tracker_health(now_s)
            self._record_event("TRACKER_HEALTH_GUARD", {"enabled": on})
            self.get_logger().info(f"Guarda de salud del tracker -> {'ON' if on else 'OFF'}")
            self._record_params_snapshot("toggle_tracker_health")
        elif cmd == "toggle_stable_hybrid" and self.spatial_core is not None:
            with self._lock:
                mode_val = self.spatial_core.toggle_stable_hybrid(now_s)
            self._record_event("HEADING_MODE", {"mode": mode_val})
            self._record_params_snapshot("toggle_stable_hybrid")
        elif cmd == "set_heading_mode" and self.spatial_core is not None:
            req_mode = str(data.get("mode", "")).strip()
            if req_mode in ("move_aligned", "hybrid_preview", "locked"):
                with self._lock:
                    self.spatial_core.cfg.heading_mode = req_mode
                    self.spatial_core.heading_tracker._reset_anticipation()
                    self.spatial_core._log_event(now_s, "HEADING_MODE", req_mode)
                self._record_event("HEADING_MODE", {"mode": req_mode})
                self._record_params_snapshot("set_heading_mode")
        elif cmd == "toggle_near_proximity" and self.spatial_core is not None:
            with self._lock:
                prox = self.spatial_core.toggle_near_proximity(now_s)
            self._record_event("NEAR_PROXIMITY", {"enabled": prox})
            self._record_params_snapshot("toggle_near_proximity")
        elif cmd == "set_near_proximity" and self.spatial_core is not None:
            en = bool(data.get("enabled", True))
            with self._lock:
                if bool(self.spatial_core.cfg.near_proximity_enabled) != en:
                    self.spatial_core.toggle_near_proximity(now_s)
            self._record_event("NEAR_PROXIMITY", {"enabled": en})
            self._record_params_snapshot("set_near_proximity")
        elif cmd == "toggle_motion_filter_mode" and self.spatial_core is not None:
            with self._lock:
                mf_mode = self.spatial_core.toggle_motion_filter_mode(now_s)
            self._record_event(
                "MOTION_FILTER_MODE",
                {"mode": mf_mode, "biquad_fs_hz": round(self.spatial_core.motion_filter._biquad.fs, 2)},
            )
            self._record_params_snapshot("toggle_motion_filter_mode")
        elif cmd == "set_motion_filter_mode" and self.spatial_core is not None:
            req_mf = str(data.get("mode", "")).strip().lower()
            if req_mf in ("adaptive", "fixed", "legacy_60hz"):
                with self._lock:
                    mf_mode = self.spatial_core.motion_filter.set_rate_mode(req_mf)
                    self.spatial_core.cfg.motion_filter_rate_mode = mf_mode
                self._record_event(
                    "MOTION_FILTER_MODE",
                    {"mode": mf_mode, "biquad_fs_hz": round(self.spatial_core.motion_filter._biquad.fs, 2)},
                )
                self._record_params_snapshot("set_motion_filter_mode")
        elif cmd == "toggle_projection_overlay":
            self._highlight_proj = not self._highlight_proj
        elif cmd in ("toggle_audio", "set_audio_enabled"):
            if self._metronome is not None:
                en = self._metronome.toggle_enabled() if cmd == "toggle_audio" else self._metronome.set_enabled(bool(data.get("enabled", False)))
                self.calib.audio_cueing.enabled_on_start = en
                ast = self._current_audio_status()
                self._save_toast = f"AUDIO {'ON' if en else 'OFF'} ({ast.bpm:.0f} BPM)"
                self._save_toast_until = now_s + 2.5
                self._record_event("AUDIO_TOGGLED", {"enabled": en, "bpm": ast.bpm, "volume": ast.volume, "modality": ast.modality})
                self._record_event("ASSISTANCE_MODALITY_CHANGED", {"visual_enabled": ast.visual_enabled, "audio_enabled": ast.audio_enabled, "modality": ast.modality})
                self._record_params_snapshot(cmd)
        elif cmd in ("toggle_visual", "set_visual_enabled"):
            with self._lock:
                self._visual_enabled = (not self._visual_enabled) if cmd == "toggle_visual" else bool(data.get("enabled", True))
                vis_now = self._visual_enabled
                st_cur = self._last_status_sp
            self.calib.audio_cueing.visual_enabled_on_start = vis_now
            if not vis_now:
                cur_gen = st_cur.recenter_gen if st_cur is not None else 1
                self._send_native_cmd({"gen": cur_gen, "quads": []})
            ast = self._current_audio_status()
            self._save_toast = f"VISUAL {'ON' if vis_now else 'OFF'} ({ast.modality})"
            self._save_toast_until = now_s + 2.5
            self._record_event("VISUAL_TOGGLED", {"visual_enabled": vis_now, "modality": ast.modality})
            self._record_event("ASSISTANCE_MODALITY_CHANGED", {"visual_enabled": ast.visual_enabled, "audio_enabled": ast.audio_enabled, "modality": ast.modality})
            self._record_params_snapshot(cmd)
        elif cmd in ("cycle_bpm_preset", "set_bpm_preset", "set_bpm"):
            if self._metronome is not None:
                if cmd == "cycle_bpm_preset":
                    new_bpm = self._metronome.cycle_bpm_preset()
                elif cmd == "set_bpm_preset":
                    new_bpm = self._metronome.set_bpm_preset_index(int(data.get("index", 0)))
                else:
                    new_bpm = self._metronome.set_bpm(float(data.get("bpm", 100.0)))
                self.calib.audio_cueing.bpm = new_bpm
                self.calib.audio_cueing.cue_mode = CUE_MODE_FIXED
                with self._lock:
                    self._adaptive_ctrl.notify_manual_bpm(new_bpm)
                    self._pending_adaptive_bpm = None
                    self._cur_bpm_cache = new_bpm
                ast = self._current_audio_status()
                self._save_toast = f"METRONOMO {new_bpm:.0f} BPM (manual)"
                self._save_toast_until = now_s + 2.5
                self._record_event("AUDIO_BPM_CHANGED", {"bpm": new_bpm, "bpm_level": ast.bpm_level, "cue_mode": ast.cue_mode, "audio_enabled": ast.audio_enabled, "modality": ast.modality})
                self._record_params_snapshot(cmd)
        elif cmd in ("cycle_cue_mode", "set_cue_mode"):
            cur_bpm = self._current_audio_status().bpm
            with self._lock:
                if cmd == "cycle_cue_mode":
                    new_mode = self._adaptive_ctrl.cycle_mode(current_bpm=cur_bpm)
                else:
                    new_mode = self._adaptive_ctrl.set_mode(str(data.get("mode", "adaptive")), current_bpm=cur_bpm)
                self._pending_adaptive_bpm = None
                ad_state = self._adaptive_ctrl.state
            self.calib.audio_cueing.cue_mode = new_mode
            self._save_toast = f"MODO METRONOMO: {new_mode.upper()}"
            self._save_toast_until = now_s + 2.5
            self._record_event("AUDIO_CUE_MODE_CHANGED", {"cue_mode": new_mode, "adaptive_state": ad_state})
            self._record_params_snapshot(cmd)
        elif cmd == "recalibrate_baseline":
            cur_bpm = self._current_audio_status().bpm
            with self._lock:
                self._adaptive_ctrl.recalibrate_baseline(current_bpm=cur_bpm)
                self._pending_adaptive_bpm = None
                ad_mode = self._adaptive_ctrl.mode
                ad_state = self._adaptive_ctrl.state
            self._save_toast = "BASE CADENCIA REINICIADA"
            self._save_toast_until = now_s + 2.5
            self._record_event("AUDIO_BASELINE_RESET", {"cue_mode": ad_mode, "adaptive_state": ad_state})
        elif cmd in ("adjust_volume", "set_volume"):
            if self._metronome is not None:
                if cmd == "adjust_volume":
                    new_vol = self._metronome.adjust_volume(float(data.get("delta", 0.0)))
                else:
                    new_vol = self._metronome.set_volume(float(data.get("volume", 0.7)))
                self.calib.audio_cueing.volume = new_vol
                ast = self._current_audio_status()
                self._save_toast = f"VOLUMEN {int(round(new_vol * 100))}%"
                self._save_toast_until = now_s + 2.0
                self._record_event("AUDIO_VOLUME_CHANGED", {"volume": new_vol, "bpm": ast.bpm, "audio_enabled": ast.audio_enabled})
                self._record_params_snapshot(cmd)
        elif cmd == "toggle_down_gaze" and self.spatial_core is not None:
            with self._lock:
                dg = self.spatial_core.toggle_down_gaze(now_s)
            self._record_event("DOWN_GAZE_GATE", {"enabled": dg})
            self._record_params_snapshot("toggle_down_gaze")
        elif cmd == "set_down_gaze" and self.spatial_core is not None:
            en = bool(data.get("enabled", True))
            with self._lock:
                if bool(self.spatial_core.cfg.down_gaze_enabled) != en:
                    self.spatial_core.toggle_down_gaze(now_s)
            self._record_event("DOWN_GAZE_GATE", {"enabled": en})
            self._record_params_snapshot("set_down_gaze")
        elif cmd == "select_param":
            p_name = str(data.get("param", "spacing"))
            if p_name in (
                "spacing",
                "width",
                "thickness",
                "max_lines",
                "min_dist",
                "gaze_angle",
                "gaze_enter",
                "gaze_exit",
                "eye_height",
                "pitch_offset",
                "hfov",
            ):
                self._selected_param = p_name
        elif cmd == "adjust_param" and self.spatial_core is not None:
            p_name = str(data.get("param", self._selected_param))
            delta = float(data.get("delta", 0.0))
            self._selected_param = p_name
            optics_cmd: Optional[dict] = None
            with self._lock:
                if p_name == "spacing":
                    self.spatial_core.set_line_spacing(self.spatial_core.cfg.step_spacing_m + delta, now_s)
                elif p_name == "width":
                    self.spatial_core.set_line_length(self.spatial_core.cfg.line_length_m + delta, now_s)
                elif p_name == "thickness":
                    self.spatial_core.set_line_thickness_cm(self.spatial_core.cfg.thickness_cm + delta, now_s)
                elif p_name == "max_lines":
                    self.spatial_core.set_max_lines(self.spatial_core.cfg.max_lines + int(round(delta)), now_s)
                elif p_name == "min_dist":
                    cur = (
                        self.spatial_core.cfg.near_min_dist_m
                        if self.spatial_core.cfg.near_proximity_enabled
                        else self.spatial_core.cfg.start_dist_m
                    )
                    self.spatial_core.set_min_dist_m(cur + delta, now_s)
                elif p_name in ("gaze_angle", "gaze_enter"):
                    self.spatial_core.set_down_gaze_enter_deg(self.spatial_core.cfg.down_gaze_enter_deg + delta, now_s)
                elif p_name == "gaze_exit":
                    self.spatial_core.set_down_gaze_exit_deg(self.spatial_core.cfg.down_gaze_exit_deg + delta, now_s)
                elif p_name == "eye_height":
                    self.spatial_core.adjust_floor_height(delta, now_s)
                elif p_name == "pitch_offset":
                    val = round(float(np.clip(self.calib.display_optics.pitch_offset_deg + delta, -20.0, 20.0)), 2)
                    self.calib.display_optics.pitch_offset_deg = val
                    self.calib.display_optics.calibrated = True
                    optics_cmd = {"cmd": "optics", "pitch_offset_deg": val}
                elif p_name == "hfov":
                    val = round(float(np.clip(self.calib.display_optics.hfov_deg + delta, 25.0, 75.0)), 2)
                    self.calib.display_optics.hfov_deg = val
                    self.calib.display_optics.calibrated = True
                    optics_cmd = {"cmd": "optics", "hfov": val}
            if optics_cmd is not None:
                self._send_native_cmd(optics_cmd)
            self._record_event("ADJUST_PARAM", {"param": p_name, "delta": delta})
            self._record_params_snapshot(f"adjust:{p_name}")
        elif cmd == "mark_incident":
            rec_dir = self._start_recording()
            self._incident_seq += 1
            now_ns = time.monotonic_ns()
            with self._lock:
                st_cur = self._last_status_sp
            inc_payload = {
                "mark_id": self._incident_seq,
                "wall_time": time.strftime("%Y-%m-%d %H:%M:%S"),
                "t_rel_s": round(max(0.0, (now_ns - self._rec_start_ns) * 1e-9), 3) if self._rec_start_ns else 0.0,
                "param_rev": self._param_rev,
                "recording_dir": str(rec_dir),
                "calibration": self.calib.to_dict(),
            }
            if st_cur is not None:
                inc_payload["state"] = {
                    "state_code": st_cur.state_code,
                    "motion_state": st_cur.motion_state,
                    "heading_mode": st_cur.heading_mode,
                    "heading_estimator": st_cur.heading_estimator,
                    "pose_status": st_cur.pose_status,
                    "pos_ros": [round(float(v), 4) for v in st_cur.pos_ros],
                    "ypr_deg": [round(float(v), 2) for v in st_cur.ypr_deg],
                    "v_comp_mps": round(float(st_cur.v_comp_mps), 3),
                    "az_rms": round(float(st_cur.az_rms), 3),
                    "effective_motion_hz": round(float(st_cur.effective_motion_hz), 2),
                    "motion_biquad_fs_hz": round(float(st_cur.motion_biquad_fs_hz), 2),
                    "motion_filter_rate_mode": st_cur.motion_filter_rate_mode,
                    "glasses_visible_lines": st_cur.glasses_visible_lines,
                    "world_lines": st_cur.world_lines,
                    "first_visible_dist_m": round(float(st_cur.first_visible_dist_m), 3)
                    if st_cur.first_visible_dist_m is not None
                    else None,
                }
            self._record_event("USER_INCIDENT_MARK", inc_payload)
            self._save_toast = f"INCIDENCIA #{self._incident_seq} MARCADA"
            self._save_toast_until = now_s + 3.5
            self.get_logger().warn(f"USER_INCIDENT_MARK #{self._incident_seq} -> {rec_dir}")
        elif cmd == "save_calibration":
            try:
                saved = save_calibration_config(self.calib)
                self._save_toast = f"GUARDADO OK: {Path(saved).name}"
                self._save_toast_until = now_s + 3.5
                self._record_event("CONFIG_SAVED", {"path": str(saved)})
                self.get_logger().info(f"Saved calibration to {saved}")
            except Exception as exc:
                self._save_toast = "ERROR AL GUARDAR"
                self._save_toast_until = now_s + 3.5
                self.get_logger().warn(f"Failed saving calibration: {exc}")
        elif cmd == "save_config_copy":
            try:
                orig_src = self.calib.source_path
                out_copy = self.recordings_root / "saved_configs" / f"anda_v033_{time.strftime('%Y%m%d_%H%M%S')}.yaml"
                saved = save_calibration_config(self.calib, path=out_copy)
                self.calib.source_path = orig_src
                self._save_toast = f"COPIA: {Path(saved).name}"
                self._save_toast_until = now_s + 3.5
                self._record_event("CONFIG_COPY_SAVED", {"path": str(saved)})
                self.get_logger().info(f"Saved calibration copy to {saved}")
            except Exception as exc:
                self._save_toast = "ERROR AL COPIAR"
                self._save_toast_until = now_s + 3.5
                self.get_logger().warn(f"Failed saving calibration copy: {exc}")
        elif cmd == "quit":
            self._send_native_cmd({"cmd": "quit"})
            self._record_event("QUIT_CMD")
            return
        self._render_evt.set()

    def _rgb_tcp_loop(self) -> None:
        while not self._stop_evt.is_set():
            sock: Optional[socket.socket] = None
            try:
                sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                sock.settimeout(1.0)
                sock.connect(("127.0.0.1", self.rgb_tcp_port))
                self.get_logger().info(f"Connected to AndaAR_v030 RGB TCP stream :{self.rgb_tcp_port}")
                while not self._stop_evt.is_set():
                    head4 = _recv_exact(sock, 4, self._stop_evt)
                    if head4 is None:
                        break
                    (magic,) = struct.unpack("<I", head4)
                    if magic == RGB_MAGIC_V2:
                        rest = _recv_exact(sock, RGB_HDR_V2_SIZE - 4, self._stop_evt)
                        if rest is None:
                            break
                        seq, w, h, sdk_ts_ns, cap_mono_ns, size = struct.unpack("<IIIQQI", rest)
                    elif magic == RGB_MAGIC_V1:
                        rest = _recv_exact(sock, RGB_HDR_V1_SIZE - 4, self._stop_evt)
                        if rest is None:
                            break
                        seq, w, h, sdk_ts_ns, size = struct.unpack("<IIIQI", rest)
                        cap_mono_ns = time.monotonic_ns()
                    else:
                        self.get_logger().warn(f"Invalid RGB magic 0x{magic:08X}")
                        break

                    if size == 0 or size > 16 * 1024 * 1024:
                        break
                    jpeg_bytes = _recv_exact(sock, size, self._stop_evt)
                    if jpeg_bytes is None:
                        break

                    with self._video_lock:
                        live_mp4 = (self.ui_mode in ("v033", "v034")) and (self._video_dir is not None)
                    if not live_mp4:
                        with self._recorder_lock:
                            if self._recorder is not None:
                                self._recorder.write_frame(jpeg_bytes, cap_mono_ns, sdk_ts_ns, seq, w, h)

                    comp_subs = self.rgb_comp_pub.get_subscription_count()
                    if comp_subs > 0:
                        comp = CompressedImage()
                        comp.header.stamp = self.get_clock().now().to_msg()
                        comp.header.frame_id = "anda_rgb_optical"
                        comp.format = "jpeg"
                        comp.data = jpeg_bytes
                        self.rgb_comp_pub.publish(comp)

                    arr = np.frombuffer(jpeg_bytes, dtype=np.uint8)
                    bgr = cv2.imdecode(arr, cv2.IMREAD_REDUCED_COLOR_2)
                    if bgr is None:
                        continue

                    pw = int(self.calib.gait.process_width)
                    ph = int(self.calib.gait.process_height)
                    proc_bgr = cv2.resize(bgr, (pw, ph), interpolation=cv2.INTER_AREA) if (bgr.shape[1] != pw or bgr.shape[0] != ph) else bgr

                    with self._lock:
                        if self.spatial_core is not None:
                            self.spatial_core.ingest_rgb_frame(proc_bgr, int(cap_mono_ns))
                        elif self.engine is not None:
                            self.engine.latest_rgb_bgr = proc_bgr
                            self.engine.latest_rgb_mono_ns = int(cap_mono_ns)
                            self._pending_bgr = proc_bgr
                            self._pending_cap_ns = int(cap_mono_ns)
                            self._pending_seq = int(seq)
                    if self.engine is not None:
                        self._frame_evt.set()
                    self._rgb_rx_count += 1
                    self._render_evt.set()
            except OSError:
                if not self._stop_evt.is_set():
                    time.sleep(0.4)
            finally:
                if sock is not None:
                    try:
                        sock.close()
                    except OSError:
                        pass

    def _perception_loop(self) -> None:
        target_fps = float(self.calib.gait.perception_target_fps)
        min_period = (1.0 / target_fps) if target_fps > 0.0 else 0.0
        last_start = 0.0
        last_processed_seq = -1

        while not self._stop_evt.is_set():
            if not self._frame_evt.wait(timeout=0.25):
                continue
            self._frame_evt.clear()

            now_m = time.monotonic()
            if min_period > 0.0 and (now_m - last_start) < min_period:
                time.sleep(max(0.0, min_period - (now_m - last_start)))

            with self._lock:
                bgr = self._pending_bgr
                cap_ns = self._pending_cap_ns
                seq = self._pending_seq
                expected_gen = self.engine.recenter_gen if self.engine.recenter_gen > 0 else None
                synced = self.engine.pose_buffer.lookup(cap_ns, expected_gen=expected_gen) if bgr is not None else None

            if bgr is None or seq == last_processed_seq or synced is None:
                continue

            last_start = time.monotonic()
            last_processed_seq = seq
            pkg = self.engine.compute_perception_update(bgr, cap_ns, synced)
            if pkg is None:
                continue

            with self._lock:
                self.engine.apply_perception_update(pkg, time.monotonic())

    def _poll_udp(self) -> None:
        now_s = time.monotonic()
        if self.ctrl_sock is not None:
            for _ in range(16):
                try:
                    cdata, _ = self.ctrl_sock.recvfrom(4096)
                except BlockingIOError:
                    break
                except OSError:
                    break
                try:
                    cdict = json.loads(cdata.decode("utf-8"))
                except Exception:
                    continue
                if isinstance(cdict, dict):
                    self._handle_control_dict(cdict)

        for _ in range(24):
            try:
                data, _ = self.rx_sock.recvfrom(8192)
            except BlockingIOError:
                break
            except OSError:
                break

            try:
                pkt = json.loads(data.decode("utf-8"))
            except Exception:
                continue
            self._udp_rx_count += 1

            with self._recorder_lock:
                if self._recorder is not None:
                    self._recorder.write_pose(pkt)

            pose = pkt.get("pose")
            if pose and len(pose) == 7:
                raw_mono = pkt.get("mono_ns")
                if raw_mono is not None and int(raw_mono) > 0:
                    mono_ns = int(raw_mono)
                    if self._pose_t0_ns is None or mono_ns < self._pose_t0_ns:
                        self._pose_t0_ns = mono_ns
                    pose_t_s = (mono_ns - self._pose_t0_ns) * 1e-9
                else:
                    mono_ns = time.monotonic_ns()
                    pose_t_s = time.monotonic()
                gen = int(pkt.get("gen", 1))
                status = int(pkt.get("status", 1))
                step_ev = None
                step_ctx = None
                with self._lock:
                    if self.spatial_core is not None:
                        sdk_epoch = int(pkt.get("sdk_epoch", 0))
                        latest = self.spatial_core.pose_buffer.latest
                        if sdk_epoch and (
                            not -0.01 <= now_s - mono_ns * 1e-9 <= 0.45
                            or (latest is not None and mono_ns <= latest.mono_ns)
                        ):
                            continue
                        if not self.spatial_core.accept_sdk_epoch(sdk_epoch, now_s):
                            continue
                        imu_agg = pkt.get("imu_agg")
                        has_imu = not sdk_epoch or (imu_agg and imu_agg[-1] > 0)
                        sample = self.spatial_core.ingest_gl_pose(
                            pose, mono_ns, gen, status, now_s, imu_6=pkt.get("imu") if has_imu else None
                        )
                        if status == 0 and self._last_pose_gen != 0 and gen != self._last_pose_gen:
                            self._gait_tracker.reset(clear_total_steps=False)
                        if status == 0:
                            self._last_pose_gen = gen
                        st_cur = self._last_status_sp
                        is_walk = bool(st_cur is not None and st_cur.motion_state == "WALKING")
                        v_comp = float(st_cur.v_comp_mps) if st_cur is not None else 0.0
                        step_ev = self._gait_tracker.push_pose(
                            t_s=pose_t_s,
                            mono_ns=mono_ns,
                            z_m=float(sample.pos_ros[2]),
                            is_walking=is_walk,
                            status_ok=(status == 0),
                            v_comp_mps=v_comp,
                            last_beat_mono_ns=self._last_beat_ns_cache,
                            bpm_hint=self._cur_bpm_cache,
                        )
                        if step_ev is not None:
                            step_ctx = (
                                self._cur_bpm_cache,
                                self._adaptive_ctrl.mode,
                                self._adaptive_ctrl.state,
                                self._gait_tracker.snapshot().cadence_spm,
                            )
                    else:
                        assert self.engine is not None
                        sample = self.engine.ingest_gl_pose(pose, mono_ns, gen, status, now_s)

                if step_ev is not None and step_ctx is not None:
                    ev_py_ns = time.monotonic_ns()
                    with self._recorder_lock:
                        if self._recorder is not None:
                            self._recorder.write_audio_event(
                                {
                                    "type": "STEP_DETECTED",
                                    "mono_ns": ev_py_ns,
                                    "pose_mono_ns": step_ev.mono_ns,
                                    "t_rel_s": round(max(0.0, (ev_py_ns - self._rec_start_ns) * 1e-9), 6)
                                    if self._rec_start_ns
                                    else None,
                                    "step_index": step_ev.step_index,
                                    "interval_s": step_ev.interval_s,
                                    "cadence_inst_spm": step_ev.cadence_inst_spm,
                                    "prominence_m": step_ev.prominence_m,
                                    "beat_async_ms": step_ev.beat_async_ms,
                                    "bpm": step_ctx[0],
                                    "cue_mode": step_ctx[1],
                                    "adaptive_state": step_ctx[2],
                                    "estimated_cadence_spm": step_ctx[3],
                                }
                            )

                stamp = self.get_clock().now().to_msg()
                ps = PoseStamped()
                ps.header.stamp = stamp
                ps.header.frame_id = "anda_world"
                ps.pose.position.x = float(sample.pos_ros[0])
                ps.pose.position.y = float(sample.pos_ros[1])
                ps.pose.position.z = float(sample.pos_ros[2])
                ps.pose.orientation.x = float(sample.quat_ros_xyzw[0])
                ps.pose.orientation.y = float(sample.quat_ros_xyzw[1])
                ps.pose.orientation.z = float(sample.quat_ros_xyzw[2])
                ps.pose.orientation.w = float(sample.quat_ros_xyzw[3])
                self.pose_pub.publish(ps)

                st_msg = Int32()
                st_msg.data = status
                self.tracking_pub.publish(st_msg)

            imu_agg = pkt.get("imu_agg")
            if imu_agg and len(imu_agg) == 6 and self.spatial_core is not None:
                with self._lock:
                    self.spatial_core.ingest_imu_agg(
                        imu_agg[:3], float(imu_agg[3]), float(imu_agg[4]), int(imu_agg[5]), now_s
                    )

            imu = pkt.get("imu")
            if imu and len(imu) == 6:
                if (not imu_agg) and self.spatial_core is not None:
                    with self._lock:
                        self.spatial_core.ingest_imu_sample(imu, now_s)
                im = Imu()
                im.header.stamp = self.get_clock().now().to_msg()
                im.header.frame_id = "anda_imu"
                im.linear_acceleration.x = float(imu[0])
                im.linear_acceleration.y = float(imu[1])
                im.linear_acceleration.z = float(imu[2])
                im.angular_velocity.x = float(imu[3])
                im.angular_velocity.y = float(imu[4])
                im.angular_velocity.z = float(imu[5])
                im.orientation_covariance[0] = -1.0
                self.imu_pub.publish(im)

    def _tick_plan(self) -> None:
        now_s = time.monotonic()
        if self.spatial_core is not None:
            if not self._banner_sent:
                self._banner_sent = True
                if self.glasses_clean_mode:
                    self._send_native_cmd({"cmd": "hud", "show": False})
                else:
                    self._send_native_cmd({"cmd": "banner", "text": "ANDA V0.3.1 [SPATIAL DEV - KNOWN FLAT FLOOR]"})
            t_step0 = time.perf_counter()
            ast_pre = self._current_audio_status() if self._metronome is not None else None
            aud_en_now = bool(ast_pre is not None and ast_pre.audio_enabled)
            fallback_apply: Optional[tuple] = None
            with self._lock:
                st_sp: SpatialStatus = self.spatial_core.step(now_s)
                self._last_status_sp = st_sp
                drained_events = self.spatial_core.drain_logged_events()
                latest_p = self.spatial_core.pose_buffer.latest
                latest_pose_ns = int(latest_p.mono_ns) if latest_p is not None else None
                gsnap = self._gait_tracker.snapshot()
                if self._metronome is not None:
                    decision = self._adaptive_ctrl.update(now_s, gsnap, audio_enabled=aud_en_now)
                    if decision.recommended_bpm is not None:
                        self._pending_adaptive_bpm = (
                            decision.recommended_bpm,
                            now_s,
                            decision.reason,
                            decision.is_initial_lock,
                        )
                    if self._pending_adaptive_bpm is not None:
                        pend_bpm, pend_t, pend_reason, pend_lock = self._pending_adaptive_bpm
                        if (now_s - pend_t) >= 0.85 or (not aud_en_now):
                            fallback_apply = self._pending_adaptive_bpm
                            self._pending_adaptive_bpm = None
            if fallback_apply is not None:
                fb_bpm, _, fb_reason, fb_lock = fallback_apply
                self._apply_adaptive_bpm(fb_bpm, fb_reason, fb_lock, trigger="tick_fallback")
            try:
                if not self._visual_enabled:
                    payload_dict = {"gen": st_sp.recenter_gen, "quads": []}
                else:
                    payload_dict = {"gen": st_sp.recenter_gen, "quads": st_sp.quads_gl}
                    if (not self.glasses_clean_mode) and st_sp.grid_lines_gl:
                        payload_dict["lines"] = st_sp.grid_lines_gl
                payload = json.dumps(payload_dict, separators=(",", ":")).encode("utf-8")
                self.tx_sock.sendto(payload, self.tx_addr)
            except OSError:
                pass
            self._plan_ms_win.append((time.perf_counter() - t_step0) * 1000.0)
            self._publish_spatial_markers_and_status(st_sp)
            self._plan_count += 1
            self._maybe_write_core_metrics(now_s, st_sp)

            ast_rec = self._current_audio_status()
            with self._recorder_lock:
                if self._recorder is not None:
                    now_ns = time.monotonic_ns()
                    for ev in drained_events:
                        self._recorder.write_event(now_ns, f"CORE_{ev.kind}", {"core_t_s": round(ev.t_s, 4), "detail": ev.detail})
                    self._recorder.write_state(
                        {
                            "mono_ns": now_ns,
                            "pose_mono_ns": latest_pose_ns,
                            "t_rel_s": round(max(0.0, (now_ns - self._rec_start_ns) * 1e-9), 4) if self._rec_start_ns else 0.0,
                            "gen": st_sp.recenter_gen,
                            "pose_status": st_sp.pose_status,
                            "pos_ros": [round(float(v), 4) for v in st_sp.pos_ros],
                            "ypr_deg": [round(float(v), 2) for v in st_sp.ypr_deg],
                            "state_code": st_sp.state_code,
                            "motion_state": st_sp.motion_state,
                            "is_moving": st_sp.is_moving,
                            "speed_mps": round(float(st_sp.speed_mps), 3),
                            "v_comp_mps": round(float(st_sp.v_comp_mps), 3),
                            "az_rms": round(float(st_sp.az_rms), 3),
                            "effective_motion_hz": round(float(st_sp.effective_motion_hz), 2),
                            "motion_biquad_fs_hz": round(float(st_sp.motion_biquad_fs_hz), 2),
                            "motion_filter_rate_mode": st_sp.motion_filter_rate_mode,
                            "estimated_cadence_spm": ast_rec.estimated_cadence_spm,
                            "cue_mode": ast_rec.cue_mode,
                            "adaptive_state": ast_rec.adaptive_state,
                            "baseline_cadence_spm": ast_rec.baseline_cadence_spm,
                            "cap_bpm": ast_rec.cap_bpm,
                            "target_bpm": ast_rec.target_bpm,
                            "step_count": ast_rec.step_count,
                            "cadence_confidence": ast_rec.cadence_confidence,
                            "step_length_m": ast_rec.step_length_m,
                            "step_cv_pct": ast_rec.step_cv_pct,
                            "last_step_beat_async_ms": ast_rec.last_step_beat_async_ms,
                            "visual_enabled": ast_rec.visual_enabled,
                            "audio_enabled": ast_rec.audio_enabled,
                            "assistance_modality": ast_rec.modality,
                            "metronome_bpm": ast_rec.bpm,
                            "metronome_bpm_level": ast_rec.bpm_level,
                            "metronome_volume": ast_rec.volume,
                            "metronome_beat_count": ast_rec.beat_count,
                            "heading_mode": st_sp.heading_mode,
                            "heading_estimator": st_sp.heading_estimator,
                            "tracker_health": st_sp.tracker_health,
                            "tracker_health_reason": st_sp.tracker_health_reason,
                            "tracker_risk": round(float(st_sp.tracker_risk), 3),
                            "tracker_guard_on": bool(st_sp.tracker_guard_on),
                            "floor_h_target_m": None if st_sp.floor_h_target_m is None else round(float(st_sp.floor_h_target_m), 3),
                            "z_floor_m": None if st_sp.z_floor_m is None else round(float(st_sp.z_floor_m), 3),
                            "track_heading_deg": round(float(st_sp.track_heading_deg), 2),
                            "move_heading_deg": round(float(st_sp.move_heading_deg), 2)
                            if st_sp.move_heading_deg is not None
                            else None,
                            "head_yaw_deg": round(float(st_sp.head_yaw_deg), 2),
                            "head_vs_track_deg": round(float(st_sp.head_vs_track_deg), 2),
                            "anticipate_progress": round(float(st_sp.anticipate_progress), 3),
                            "gaze_gate_enabled": st_sp.gaze_gate_enabled,
                            "gaze_down_active": st_sp.gaze_down_active,
                            "gaze_opacity": round(float(st_sp.gaze_opacity), 3),
                            "down_gaze_enter_deg": round(float(st_sp.down_gaze_enter_deg), 1),
                            "down_gaze_exit_deg": round(float(st_sp.down_gaze_exit_deg), 1),
                            "near_proximity_enabled": st_sp.near_proximity_enabled,
                            "near_min_dist_m": round(float(st_sp.near_min_dist_m), 3),
                            "first_visible_dist_m": round(float(st_sp.first_visible_dist_m), 3)
                            if st_sp.first_visible_dist_m is not None
                            else None,
                            "oled_near_bound_m": round(float(st_sp.oled_near_bound_m), 3)
                            if st_sp.oled_near_bound_m is not None
                            else None,
                            "wasted_near_oled_pct": round(float(st_sp.wasted_near_oled_pct), 1)
                            if st_sp.wasted_near_oled_pct is not None
                            else None,
                            "world_lines": st_sp.world_lines,
                            "glasses_visible_lines": st_sp.glasses_visible_lines,
                            "retiring_lines": st_sp.retiring_lines,
                            "param_rev": self._param_rev,
                            "cues": [
                                {
                                    "id": ln.line_id,
                                    "tr": ln.track_id,
                                    "row": ln.row_index,
                                    "x": round(float(ln.center_xy[0]), 4),
                                    "y": round(float(ln.center_xy[1]), 4),
                                    "z": round(float(ln.z_floor_m), 4),
                                    "d": round(float(ln.dist_along_track_m), 3),
                                    "len": round(float(ln.length_m), 3),
                                    "th_cm": round(float(ln.thickness_m * 100.0), 2),
                                    "op": round(float(ln.opacity), 3),
                                    "vis": bool(ln.in_glasses_fov),
                                    "ret": bool(ln.is_retiring),
                                }
                                for ln in st_sp.lines_snapshot
                            ],
                        }
                    )

            if (now_s - self._last_log_tp) >= 4.0:
                self._last_log_tp = now_s
                self.get_logger().info(
                    f"[V0.3.1] state={st_sp.state_code} vis={st_sp.glasses_visible_lines}/{st_sp.world_lines} "
                    f"calib={st_sp.floor_calib_state} H={st_sp.eye_height_m:.2f}m dist={st_sp.total_distance_m:.2f}m "
                    f"reason={st_sp.visibility_reason}"
                )
            return

        assert self.engine is not None
        with self._lock:
            st: EngineStatus = self.engine.step_plan(now_s)

        # Enviar quads (o lista vacía [] para borrar instantáneamente) a AndaAR_v030
        try:
            payload = json.dumps({"gen": st.recenter_gen, "quads": st.quads_gl}, separators=(",", ":")).encode("utf-8")
            self.tx_sock.sendto(payload, self.tx_addr)
        except OSError:
            pass

        # Publicar MarkerArray + estado JSON
        self._publish_markers_and_status(st)

        # Renderizar Dev Viewer solo si hay suscriptores o save_debug_path
        need_debug = self.debug_pub.get_subscription_count() > 0
        need_save = bool(self.save_debug_path) and (now_s - self._last_save_tp) >= 0.8
        if (need_debug and (now_s - self._last_debug_tp) >= 0.08) or need_save:
            with self._recorder_lock:
                is_rec = self._recorder is not None
            with self._lock:
                dash = compose_dev_dashboard(self.engine, st, show_segmentation=self._show_seg, recording=is_rec)
            ok, enc = cv2.imencode(".jpg", dash, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
            if ok:
                jpg_bytes = enc.tobytes()
                if need_debug:
                    msg = CompressedImage()
                    msg.header.stamp = self.get_clock().now().to_msg()
                    msg.header.frame_id = "anda_dev_dashboard"
                    msg.format = "jpeg"
                    msg.data = jpg_bytes
                    self.debug_pub.publish(msg)
                    self._last_debug_tp = now_s
                if need_save:
                    try:
                        p = Path(self.save_debug_path)
                        p.parent.mkdir(parents=True, exist_ok=True)
                        tmp = p.with_name(p.name + ".tmp")
                        tmp.write_bytes(jpg_bytes)
                        tmp.replace(p)
                        self._last_save_tp = now_s
                    except OSError:
                        pass

        if (now_s - self._last_log_tp) >= 4.0:
            self._last_log_tp = now_s
            self.get_logger().info(
                f"state={st.state_code} lines={st.active_lines} floor={st.floor_area_m2:.2f}m2 "
                f"model={st.model_id} inf={st.inference_ms:.1f}ms perc={st.perception_hz:.1f}Hz "
                f"sync={f'{st.sync_error_ms:.1f}ms' if st.sync_error_ms is not None else 'N/A'}"
            )

    def _publish_spatial_markers_and_status(self, st: SpatialStatus) -> None:
        stamp = self.get_clock().now().to_msg()
        ma = MarkerArray()
        clear_m = Marker()
        clear_m.header.stamp = stamp
        clear_m.header.frame_id = "anda_world"
        clear_m.ns = "gait_bars"
        clear_m.id = 0
        clear_m.action = Marker.DELETEALL
        ma.markers.append(clear_m)

        if st.lines_snapshot and st.z_floor_m is not None:
            m = Marker()
            m.header.stamp = stamp
            m.header.frame_id = "anda_world"
            m.ns = "gait_bars"
            m.id = 1
            m.type = Marker.LINE_LIST
            m.action = Marker.ADD
            m.scale.x = 0.035
            m.color.r = 0.0
            m.color.g = 0.9
            m.color.b = 0.25
            m.color.a = 1.0
            z_fl = float(st.z_floor_m)
            for ln in st.lines_snapshot:
                half_l = 0.5 * ln.length_m
                p0 = ln.center_xy - half_l * ln.tangent_xy
                p1 = ln.center_xy + half_l * ln.tangent_xy
                m.points.append(Point(x=float(p0[0]), y=float(p0[1]), z=z_fl))
                m.points.append(Point(x=float(p1[0]), y=float(p1[1]), z=z_fl))
            if m.points:
                ma.markers.append(m)
        self.lines_pub.publish(ma)

        status_msg = String()
        status_msg.data = json.dumps(
            {
                "version": "0.3.1",
                "mode": "spatial_dev",
                "state": st.state_code,
                "reason": st.visibility_reason,
                "floor_calib_state": st.floor_calib_state,
                "heading_mode": st.heading_mode,
                "heading_estimator": st.heading_estimator,
                "gen": st.recenter_gen,
                "pose_status": st.pose_status,
                "world_lines": st.world_lines,
                "glasses_visible": st.glasses_visible_lines,
                "rgb_visible": st.rgb_visible_lines,
                "eye_height_m": round(st.eye_height_m, 3),
                "z_floor_m": round(st.z_floor_m, 3) if st.z_floor_m is not None else None,
                "total_distance_m": round(st.total_distance_m, 3),
                "head_yaw_deg": round(st.head_yaw_deg, 1),
                "move_heading_deg": round(st.move_heading_deg, 1) if st.move_heading_deg is not None else None,
                "head_vs_move_deg": round(st.head_vs_move_deg, 1) if st.head_vs_move_deg is not None else None,
            }
        )
        self.status_pub.publish(status_msg)

    def _publish_markers_and_status(self, st: EngineStatus) -> None:
        stamp = self.get_clock().now().to_msg()
        ma = MarkerArray()
        clear_m = Marker()
        clear_m.header.stamp = stamp
        clear_m.header.frame_id = "anda_world"
        clear_m.ns = "gait_bars"
        clear_m.id = 0
        clear_m.action = Marker.DELETEALL
        ma.markers.append(clear_m)

        if st.lines_snapshot and st.z_floor_m is not None:
            m = Marker()
            m.header.stamp = stamp
            m.header.frame_id = "anda_world"
            m.ns = "gait_bars"
            m.id = 1
            m.type = Marker.LINE_LIST
            m.action = Marker.ADD
            m.scale.x = 0.035
            m.color.r = 0.0
            m.color.g = 0.9
            m.color.b = 0.25
            m.color.a = 1.0
            z_fl = float(st.z_floor_m)
            for ln in st.lines_snapshot:
                if ln.opacity <= 0.02:
                    continue
                p0 = ln.center_xy - ln.half_left_m * ln.tangent_xy
                p1 = ln.center_xy + ln.half_right_m * ln.tangent_xy
                m.points.append(Point(x=float(p0[0]), y=float(p0[1]), z=z_fl))
                m.points.append(Point(x=float(p1[0]), y=float(p1[1]), z=z_fl))
            if m.points:
                ma.markers.append(m)
        self.lines_pub.publish(ma)

        status_msg = String()
        status_msg.data = json.dumps(
            {
                "state": st.state_code,
                "gen": st.recenter_gen,
                "pose_status": st.pose_status,
                "lines": st.active_lines,
                "floor_area_m2": round(st.floor_area_m2, 3),
                "blocked_area_m2": round(st.blocked_area_m2, 3),
                "model_id": st.model_id,
                "inference_ms": round(st.inference_ms, 2),
                "perception_hz": round(st.perception_hz, 2),
                "sync_error_ms": round(st.sync_error_ms, 2) if st.sync_error_ms is not None else None,
            }
        )
        self.status_pub.publish(status_msg)

    def _maybe_write_core_metrics(self, now_s: float, st_sp: SpatialStatus) -> None:
        if not self._core_metrics_path:
            return
        dt = now_s - self._metrics_prev_tp
        if dt < 1.0:
            return
        cur = (self._plan_count, self._udp_rx_count, self._rgb_rx_count, self._render_count)
        prev = self._metrics_prev_counts
        self._metrics_prev_counts = cur
        self._metrics_prev_tp = now_s
        ms_arr = list(self._plan_ms_win)
        plan_ms_med = float(np.median(ms_arr)) if ms_arr else 0.0
        plan_ms_p95 = float(np.percentile(ms_arr, 95)) if ms_arr else 0.0
        with self._lock:
            params = self.spatial_core.live_parameters() if self.spatial_core else {}
        metrics = {
            "runtime": "ros2",
            "params": params,
            "ts_wall": time.time(),
            "plan_hz": round((cur[0] - prev[0]) / dt, 2),
            "udp_rx_hz": round((cur[1] - prev[1]) / dt, 2),
            "rgb_rx_hz": round((cur[2] - prev[2]) / dt, 2),
            "render_hz": round((cur[3] - prev[3]) / dt, 2),
            "plan_ms_med": round(plan_ms_med, 3),
            "plan_ms_p95": round(plan_ms_p95, 3),
            "state_code": st_sp.state_code,
            "motion_state": st_sp.motion_state,
            "heading_mode": st_sp.heading_mode,
            "near_proximity": bool(st_sp.near_proximity_enabled),
            "down_gaze_enabled": bool(st_sp.gaze_gate_enabled),
            "motion_filter_mode": st_sp.motion_filter_rate_mode,
            "effective_motion_hz": round(float(st_sp.effective_motion_hz), 2),
            "visible_lines": int(st_sp.glasses_visible_lines),
            "world_lines": int(st_sp.world_lines),
        }
        try:
            p = Path(self._core_metrics_path)
            p.parent.mkdir(parents=True, exist_ok=True)
            tmp = p.with_name(p.name + ".tmp")
            tmp.write_text(json.dumps(metrics, separators=(",", ":")) + "\n", encoding="utf-8")
            tmp.replace(p)
        except OSError:
            pass

    def destroy_node(self) -> None:
        self._stop_evt.set()
        self._frame_evt.set()
        self._render_evt.set()
        if self._render_thread is not None and self._render_thread.is_alive():
            self._render_thread.join(timeout=2.0)
        try:
            self._stop_recording()
        except KeyboardInterrupt:
            pass
        for th in list(self._video_finalizers):
            for _ in range(3):
                try:
                    th.join(timeout=30.0)
                    break
                except KeyboardInterrupt:
                    continue
        if self._metronome is not None:
            self._metronome.close()
        if self._rgb_thread is not None and self._rgb_thread.is_alive():
            self._rgb_thread.join(timeout=1.5)
        if self._perc_thread is not None and self._perc_thread.is_alive():
            self._perc_thread.join(timeout=1.5)
        self.rx_sock.close()
        if self.ctrl_sock is not None:
            self.ctrl_sock.close()
        self.tx_sock.close()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AndaV03Node()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

"""Runtime espacial directo (sin ROS 2) para ANDA UNO Q (base macOS v0.3.6)."""

from __future__ import annotations

import argparse
from collections import deque
import copy
import dataclasses
import json
import os
from pathlib import Path
import select
import signal
import socket
import struct
import threading
import time
from typing import Any, Deque, Dict, Optional

import cv2
import numpy as np

from anda_ar_v03.calibration import load_calibration_config, resolve_heights, save_calibration_config
from anda_ar_v03.dev_dashboard import compose_v033_dashboard
from anda_ar_v03.live_video import AsyncVideoRecorder, RenderSnapshot
from anda_ar_v03.session_io import SessionRecorder
from anda_ar_v03.spatial_core import SpatialFloorCore, SpatialStatus
from anda_ar_v03.web_viewer import WebViewerServer

RGB_MAGIC_V1 = 0x41524742
RGB_HDR_V1_FMT = "<IIIIQI"
RGB_HDR_V1_SIZE = struct.calcsize(RGB_HDR_V1_FMT)

RGB_MAGIC_V2 = 0x41524732
RGB_HDR_V2_FMT = "<IIIIQQI"
RGB_HDR_V2_SIZE = struct.calcsize(RGB_HDR_V2_FMT)

REPO_ROOT = Path(__file__).resolve().parents[3]
DEFAULT_PROFILE = REPO_ROOT / "config" / "v036" / "viture_v036_profile.yaml"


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


class DirectSpatialRuntime:
    """Ejecuta SpatialFloorCore directamente sobre UDP/TCP sin depender de ROS 2."""

    def __init__(
        self,
        profile_path: Optional[str | Path] = None,
        heading_mode: Optional[str] = None,
        near_proximity_enabled: Optional[bool] = None,
        down_gaze_enabled: Optional[bool] = None,
        motion_filter_rate_mode: Optional[str] = None,
        auto_calibrate: bool = True,
        show_tile_grid: bool = False,
        glasses_clean_mode: bool = True,
        step_spacing_m: float = -1.0,
        eye_height_m: float = -1.0,
        user_stature_m: float = -1.0,
        heading_estimator: Optional[str] = None,
        tracker_health_enabled: Optional[bool] = None,
        udp_rx_port: int = 50051,
        udp_tx_port: int = 50052,
        rgb_tcp_port: int = 50053,
        ctrl_udp_port: int = 50054,
        status_udp_port: int = 50055,
        enable_rgb: bool = False,
        web_port: int = 0,
        web_host: str = "0.0.0.0",
        record_dir: str = "",
        recordings_root: Optional[str | Path] = None,
        plan_period_s: float = 0.033,
        dev_fps: float = 6.0,
        core_metrics_path: str = "",
        native_metrics_path: str = "",
        rgb_device: str = "",
        rgb_fps: int = 15,
        floor_algorithm: str = "original",
        performance: str = "original",
    ) -> None:
        prof = Path(profile_path) if profile_path else DEFAULT_PROFILE
        self.calib = load_calibration_config(prof if prof.is_file() else None)
        if eye_height_m > 0.2:
            self.calib.gait.eye_height_m = float(eye_height_m)
        # Alturas separadas (igual que v03_node v0.3.6): la fisica (estatura) no cambia la de render si esta se fija.
        if user_stature_m > 0.5:
            self.calib.gait.user_stature_m = float(user_stature_m)
        phys_h, render_h = resolve_heights(
            self.calib.gait.user_stature_m,
            self.calib.gait.physical_eye_height_m,
            float(eye_height_m) if eye_height_m > 0.2 else 0.0,
            self.calib.gait.render_height_gain,
        )
        if phys_h > 0.0:
            self.calib.gait.physical_eye_height_m = phys_h
        if eye_height_m <= 0.2 and user_stature_m > 0.5 and render_h > 0.0:
            self.calib.gait.eye_height_m = render_h
        if heading_estimator in ("legacy", "gait_cycle"):
            self.calib.spatial_dev.heading_estimator = str(heading_estimator)
        if tracker_health_enabled is not None:
            self.calib.spatial_dev.tracker_health_enabled = bool(tracker_health_enabled)
        if step_spacing_m > 0.15:
            self.calib.spatial_dev.step_spacing_m = float(step_spacing_m)
        if heading_mode and heading_mode != "auto":
            self.calib.spatial_dev.heading_mode = str(heading_mode)
        if near_proximity_enabled is not None:
            self.calib.spatial_dev.near_proximity_enabled = bool(near_proximity_enabled)
        if down_gaze_enabled is not None:
            self.calib.spatial_dev.down_gaze_enabled = bool(down_gaze_enabled)
        if motion_filter_rate_mode and motion_filter_rate_mode != "auto":
            self.calib.spatial_dev.motion_filter_rate_mode = str(motion_filter_rate_mode).lower()

        self.plan_period_s = float(plan_period_s)
        if (
            self.calib.spatial_dev.motion_filter_rate_mode != "legacy_60hz"
            and abs(float(self.calib.spatial_dev.motion_filter_fs_hz) - 30.303) < 0.2
        ):
            self.calib.spatial_dev.motion_filter_fs_hz = round(1.0 / self.plan_period_s, 3)

        self.glasses_clean_mode = bool(glasses_clean_mode or self.calib.spatial_dev.glasses_clean_mode)
        if performance not in ("original", "optimized"):
            raise ValueError(f"Modo de rendimiento desconocido: {performance}")
        self.performance = performance
        self._efficient = performance == "optimized"
        self.floor_algorithm = floor_algorithm
        self._optimized = floor_algorithm == "optimized"
        self._pose_timeout_s = 0.20 if self._optimized else 0.45
        self._pose_packets_dropped = 0
        self.dev_fps = max(1.0, float(dev_fps))
        self._has_rgb_source = bool(enable_rgb or rgb_device)
        compute_rgb_vis = self._has_rgb_source or (
            not self._efficient and bool(web_port or record_dir)
        )
        self.spatial_core = SpatialFloorCore(
            self.calib,
            auto_calibrate_on_lock=bool(auto_calibrate),
            heading_mode=self.calib.spatial_dev.heading_mode,
            show_tile_grid=bool(show_tile_grid),
            batch_projection=self._optimized or self._efficient,
            optimize_geometry=self._efficient,
            compute_rgb_visibility=compute_rgb_vis,
        )

        self._lock = threading.Lock()
        self._stop_evt = threading.Event()
        self._render_evt = threading.Event()

        self.recordings_root = Path(
            recordings_root or os.environ.get("ANDA_RECORDINGS_DIR", str(Path.home() / "anda-recordings"))
        )
        self._recorder_lock = threading.Lock()
        self._recorder: Optional[SessionRecorder] = None
        self._video_lock = threading.Lock()
        self._video: Optional[AsyncVideoRecorder] = None
        self._video_dir: Optional[Path] = None
        self._video_finalizers: list[threading.Thread] = []

        self._selected_param = "spacing"
        self._save_toast = ""
        self._save_toast_until = 0.0
        self._highlight_proj = True
        self._param_rev = 0
        self._rec_start_ns = 0
        self._incident_seq = 0
        self._last_status: Optional[SpatialStatus] = None
        self._banner_sent = False

        self.rgb_tcp_port = int(rgb_tcp_port)
        self.enable_rgb = bool(enable_rgb)
        self.rgb_device = rgb_device
        self.rgb_fps = rgb_fps
        self.status_udp_port = int(status_udp_port)
        self._core_metrics_path = str(core_metrics_path or os.environ.get("ANDA_CORE_METRICS_PATH", "")).strip()
        self._native_metrics_path = str(native_metrics_path or os.environ.get("ANDA_NATIVE_METRICS_PATH", "")).strip()

        self.rx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.rx_sock.bind(("127.0.0.1", int(udp_rx_port)))
        self.rx_sock.setblocking(False)
        self.bound_rx_port = int(self.rx_sock.getsockname()[1])

        self.ctrl_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.ctrl_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.ctrl_sock.bind(("127.0.0.1", int(ctrl_udp_port)))
        self.ctrl_sock.setblocking(False)
        self.bound_ctrl_port = int(self.ctrl_sock.getsockname()[1])

        self.tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.tx_addr = ("127.0.0.1", int(udp_tx_port))
        self.status_addr = ("127.0.0.1", int(status_udp_port))

        self._plan_count = 0
        self._udp_rx_count = 0
        self._rgb_rx_count = 0
        self._pending_rgb: Optional[tuple[np.ndarray, int]] = None
        self._render_count = 0
        self._plan_ms_win: Deque[float] = deque(maxlen=120)
        self._metrics_prev_tp = time.monotonic()
        self._metrics_prev_counts = (0, 0, 0, 0)

        self.web_server: Optional[WebViewerServer] = None
        if int(web_port) > 0:
            self.web_server = WebViewerServer(
                host=web_host,
                port=int(web_port),
                ctrl_udp_port=self.bound_ctrl_port,
                status_provider=self.get_web_status_snapshot,
                on_cmd=self.handle_control_dict,
                native_metrics_path=self._native_metrics_path,
                core_metrics_path=self._core_metrics_path,
            )

        if record_dir:
            self._start_recording(Path(record_dir))

        self._rgb_thread: Optional[threading.Thread] = None
        self._render_thread: Optional[threading.Thread] = None

    def get_web_status_snapshot(self) -> Dict[str, Any]:
        with self._lock:
            st = self._last_status
            params = self.spatial_core.live_parameters()
            if st is None:
                return {"status": {"heading_mode": self.spatial_core.cfg.heading_mode}, "params": params}
            return {
                "status": {
                    "state_code": st.state_code,
                    "motion_state": st.motion_state,
                    "heading_mode": st.heading_mode,
                    "pose_status": st.pose_status,
                    "glasses_visible_lines": st.glasses_visible_lines,
                    "world_lines": st.world_lines,
                    "total_distance_m": st.total_distance_m,
                    "near_proximity_enabled": st.near_proximity_enabled,
                    "gaze_gate_enabled": st.gaze_gate_enabled,
                    "motion_filter_rate_mode": st.motion_filter_rate_mode,
                    "effective_motion_hz": st.effective_motion_hz,
                },
                "params": params,
            }

    def _send_native_cmd(self, payload: dict) -> None:
        try:
            self.tx_sock.sendto(json.dumps(payload, separators=(",", ":")).encode("utf-8"), self.tx_addr)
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

    def _start_recording(self, target_dir: Optional[Path] = None) -> Path:
        with self._recorder_lock:
            if self._recorder is not None:
                return self._recorder.root
            out = target_dir or (self.recordings_root / f"session_{time.strftime('%Y%m%d_%H%M%S')}")
            self._rec_start_ns = time.monotonic_ns()
            self._recorder = SessionRecorder(
                out,
                meta={
                    "version": "0.3.6-unoq-direct",
                    "engine_mode": "spatial_dev",
                    "performance": self.performance,
                    "floor_algorithm": self.floor_algorithm,
                    "calibration": self.calib.to_dict(),
                },
            )
            self._recorder.write_event(
                self._rec_start_ns,
                "PARAMS_SNAPSHOT",
                {"param_rev": self._param_rev, "calibration": self.calib.to_dict()},
            )
            with self._video_lock:
                self._video_dir = out if self._has_rgb_source or not self._efficient else None
                self._video = None
            return out

    def _video_detach(self) -> None:
        with self._video_lock:
            vid = self._video
            vdir = self._video_dir
            self._video = None
            self._video_dir = None
        if vid is None:
            return

        def _fin() -> None:
            stats = vid.close()
            if vdir is not None:
                try:
                    (vdir / "video_stats.json").write_text(json.dumps(stats, indent=2) + "\n", encoding="utf-8")
                except OSError:
                    pass

        th = threading.Thread(target=_fin, name="anda-direct-video-fin")
        th.start()
        self._video_finalizers.append(th)

    def _stop_recording(self) -> None:
        with self._recorder_lock:
            if self._recorder is None:
                return
            self._recorder.close()
            self._video_detach()
            self._recorder = None

    def handle_control_dict(self, data: Dict[str, Any]) -> None:
        cmd = str(data.get("cmd", "")).lower()
        now_s = time.monotonic()
        if cmd == "recenter":
            self._send_native_cmd({"cmd": "recenter"})
            self._record_event("RECENTER_CMD")
        elif cmd == "reset_vio":
            self._send_native_cmd({"cmd": "reset_vio"})
            self._record_event("RESET_VIO_CMD")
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
                self.spatial_core.adjust_floor_height(delta, now_s)
            self._record_event("HEIGHT_ADJUST", {"delta": delta})
            self._record_params_snapshot("eye_height_delta")
        elif cmd == "calibrate_floor":
            with self._lock:
                ok = self.spatial_core.calibrate_standing(now_s)
            if ok:
                self._record_event("FLOOR_CALIBRATED", {"eye_height_m": self.spatial_core.eye_height_m})
        elif cmd == "calibrate_touch":
            with self._lock:
                ok = self.spatial_core.calibrate_floor_touch(now_s)
            if ok:
                self._record_event("FLOOR_CALIBRATED_TOUCH", {"touch_offset_m": self.spatial_core.cfg.touch_offset_m})
        elif cmd == "toggle_grid":
            with self._lock:
                self.spatial_core.toggle_tile_grid(now_s)
        elif cmd == "toggle_heading_lock":
            with self._lock:
                mode_val = self.spatial_core.toggle_heading_mode(now_s)
            self._record_event("HEADING_MODE", {"mode": mode_val})
            self._record_params_snapshot("toggle_heading_lock")
        elif cmd == "cycle_heading_mode":
            with self._lock:
                mode_val = self.spatial_core.cycle_heading_mode(now_s)
            self._record_event("HEADING_MODE", {"mode": mode_val})
            self._record_params_snapshot("cycle_heading_mode")
        elif cmd in ("toggle_heading_estimator", "set_heading_estimator"):
            with self._lock:
                if cmd == "set_heading_estimator":
                    est_val = self.spatial_core.set_heading_estimator(str(data.get("estimator", "")), now_s)
                else:
                    est_val = self.spatial_core.toggle_heading_estimator(now_s)
                hdg = self.spatial_core.cfg.heading_mode
            self._record_event("HEADING_ESTIMATOR", {"estimator": est_val, "heading_mode": hdg})
            self._record_params_snapshot("toggle_heading_estimator")
        elif cmd == "toggle_tracker_health":
            with self._lock:
                on = self.spatial_core.toggle_tracker_health(now_s)
            self._record_event("TRACKER_HEALTH_GUARD", {"enabled": on})
            self._record_params_snapshot("toggle_tracker_health")
        elif cmd == "toggle_stable_hybrid":
            with self._lock:
                mode_val = self.spatial_core.toggle_stable_hybrid(now_s)
            self._record_event("HEADING_MODE", {"mode": mode_val})
            self._record_params_snapshot("toggle_stable_hybrid")
        elif cmd == "set_heading_mode":
            req_mode = str(data.get("mode", "")).strip()
            if req_mode in ("move_aligned", "hybrid_preview", "locked"):
                with self._lock:
                    self.spatial_core.cfg.heading_mode = req_mode
                    self.spatial_core.heading_tracker._reset_anticipation()
                    self.spatial_core._log_event(now_s, "HEADING_MODE", req_mode)
                self._record_event("HEADING_MODE", {"mode": req_mode})
                self._record_params_snapshot("set_heading_mode")
        elif cmd == "toggle_near_proximity":
            with self._lock:
                prox = self.spatial_core.toggle_near_proximity(now_s)
            self._record_event("NEAR_PROXIMITY", {"enabled": prox})
            self._record_params_snapshot("toggle_near_proximity")
        elif cmd == "set_near_proximity":
            en = bool(data.get("enabled", True))
            with self._lock:
                if bool(self.spatial_core.cfg.near_proximity_enabled) != en:
                    self.spatial_core.toggle_near_proximity(now_s)
            self._record_event("NEAR_PROXIMITY", {"enabled": en})
            self._record_params_snapshot("set_near_proximity")
        elif cmd == "toggle_motion_filter_mode":
            with self._lock:
                mf_mode = self.spatial_core.toggle_motion_filter_mode(now_s)
            self._record_event(
                "MOTION_FILTER_MODE",
                {"mode": mf_mode, "biquad_fs_hz": round(self.spatial_core.motion_filter._biquad.fs, 2)},
            )
            self._record_params_snapshot("toggle_motion_filter_mode")
        elif cmd == "set_motion_filter_mode":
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
        elif cmd == "toggle_down_gaze":
            with self._lock:
                dg = self.spatial_core.toggle_down_gaze(now_s)
            self._record_event("DOWN_GAZE_GATE", {"enabled": dg})
            self._record_params_snapshot("toggle_down_gaze")
        elif cmd == "set_down_gaze":
            en = bool(data.get("enabled", True))
            with self._lock:
                if bool(self.spatial_core.cfg.down_gaze_enabled) != en:
                    self.spatial_core.toggle_down_gaze(now_s)
            self._record_event("DOWN_GAZE_GATE", {"enabled": en})
            self._record_params_snapshot("set_down_gaze")
        elif cmd == "select_param":
            p_name = str(data.get("param", "spacing"))
            self._selected_param = p_name
        elif cmd == "adjust_param":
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
                st_cur = self._last_status
            inc_payload: Dict[str, Any] = {
                "mark_id": self._incident_seq,
                "wall_time": time.strftime("%Y-%m-%d %H:%M:%S"),
                "recording_dir": str(rec_dir),
                "calibration": self.calib.to_dict(),
            }
            if st_cur is not None:
                inc_payload["state"] = {
                    "state_code": st_cur.state_code,
                    "motion_state": st_cur.motion_state,
                    "heading_mode": st_cur.heading_mode,
                }
            self._record_event("USER_INCIDENT_MARK", inc_payload)
            self._save_toast = f"INCIDENCIA #{self._incident_seq} MARCADA"
            self._save_toast_until = now_s + 3.5
        elif cmd == "save_calibration":
            saved = save_calibration_config(self.calib)
            self._save_toast = f"GUARDADO OK: {Path(saved).name}"
            self._save_toast_until = now_s + 3.5
            self._record_event("CONFIG_SAVED", {"path": str(saved)})
        elif cmd == "save_config_copy":
            orig_src = self.calib.source_path
            out_copy = self.recordings_root / "saved_configs" / f"anda_v033_{time.strftime('%Y%m%d_%H%M%S')}.yaml"
            saved = save_calibration_config(self.calib, path=out_copy)
            self.calib.source_path = orig_src
            self._save_toast = f"COPIA: {Path(saved).name}"
            self._save_toast_until = now_s + 3.5
            self._record_event("CONFIG_COPY_SAVED", {"path": str(saved)})
        elif cmd == "quit":
            self._send_native_cmd({"cmd": "quit"})
            self._record_event("QUIT_CMD")
            self._stop_evt.set()
            return
        self._render_evt.set()

    def ingest_pose_packet(self, pkt: Dict[str, Any], now_s: Optional[float] = None) -> None:
        t_s = time.monotonic() if now_s is None else float(now_s)
        with self._recorder_lock:
            if self._recorder is not None:
                self._recorder.write_pose(pkt)

        pose = pkt.get("pose")
        imu_agg = pkt.get("imu_agg")
        imu = pkt.get("imu")
        with self._lock:
            if pose and len(pose) == 7:
                mono_ns = int(pkt.get("mono_ns", time.monotonic_ns()))
                gen = int(pkt.get("gen", 1))
                status = int(pkt.get("status", 1))
                sdk_epoch = int(pkt.get("sdk_epoch", 0))
                if self._optimized or sdk_epoch:
                    captured_s = mono_ns * 1e-9
                    latest = self.spatial_core.pose_buffer.latest
                    if (not -0.01 <= t_s - captured_s <= self._pose_timeout_s
                            or (latest is not None and mono_ns <= latest.mono_ns)):
                        self._pose_packets_dropped += 1
                        return
                    if latest is not None and status == 0 and (
                        latest.status != 0 or captured_s - latest.mono_ns * 1e-9 > self._pose_timeout_s
                    ):
                        self.spatial_core.reset_motion_after_pose_gap()
                    t_s = min(t_s, captured_s)
                if not self.spatial_core.accept_sdk_epoch(sdk_epoch, t_s):
                    self._pose_packets_dropped += 1
                    return
                imu_valid = imu and len(imu) == 6 and (not sdk_epoch or (imu_agg and imu_agg[-1] > 0))
                self.spatial_core.ingest_gl_pose(pose, mono_ns, gen, status, t_s, imu_6=imu if imu_valid else None)

            if imu_agg and len(imu_agg) == 6:
                self.spatial_core.ingest_imu_agg(
                    imu_agg[:3], float(imu_agg[3]), float(imu_agg[4]), int(imu_agg[5]), t_s
                )
            elif imu and len(imu) == 6:
                self.spatial_core.ingest_imu_sample(imu, t_s)

    def poll_udp(self) -> None:
        now_s = time.monotonic()
        for _ in range(16):
            try:
                cdata, _ = self.ctrl_sock.recvfrom(4096)
            except (BlockingIOError, OSError):
                break
            try:
                cdict = json.loads(cdata.decode("utf-8"))
            except Exception:
                continue
            if isinstance(cdict, dict):
                self.handle_control_dict(cdict)

        for _ in range(32):
            try:
                data, _ = self.rx_sock.recvfrom(8192)
            except (BlockingIOError, OSError):
                break
            try:
                pkt = json.loads(data.decode("utf-8"))
            except Exception:
                continue
            self._udp_rx_count += 1
            self.ingest_pose_packet(pkt, None if self._optimized else time.monotonic())

    def step_once(self, now_s: Optional[float] = None) -> SpatialStatus:
        t_s = time.monotonic() if now_s is None else float(now_s)
        if not self._banner_sent:
            self._banner_sent = True
            self._send_native_cmd({"cmd": "hud", "show": False})

        t0 = time.perf_counter()
        with self._lock:
            st = self.spatial_core.step(t_s, pose_stale_timeout_s=self._pose_timeout_s)
            self._last_status = st
            drained = self.spatial_core.drain_logged_events()
            latest_p = self.spatial_core.pose_buffer.latest
            latest_pose_ns = int(latest_p.mono_ns) if latest_p is not None else None

        payload_dict: Dict[str, Any] = {"gen": st.recenter_gen, "quads": st.quads_gl}
        if (not self.glasses_clean_mode) and st.grid_lines_gl:
            payload_dict["lines"] = st.grid_lines_gl
        try:
            self.tx_sock.sendto(json.dumps(payload_dict, separators=(",", ":")).encode("utf-8"), self.tx_addr)
        except OSError:
            pass
        self._plan_ms_win.append((time.perf_counter() - t0) * 1000.0)
        self._plan_count += 1

        if self.status_udp_port > 0:
            try:
                st_pkt = {
                    "state": st.state_code,
                    "motion_state": st.motion_state,
                    "heading_mode": st.heading_mode,
                    "heading_estimator": st.heading_estimator,
                    "tracker_health": st.tracker_health,
                    "is_moving": bool(st.is_moving),
                    "speed_mps": round(float(st.speed_mps), 3),
                    "visible_lines": int(st.glasses_visible_lines),
                    "world_lines": int(st.world_lines),
                }
                self.tx_sock.sendto(json.dumps(st_pkt, separators=(",", ":")).encode("utf-8"), self.status_addr)
            except OSError:
                pass

        with self._recorder_lock:
            if self._recorder is not None:
                now_ns = time.monotonic_ns()
                for ev in drained:
                    self._recorder.write_event(now_ns, f"CORE_{ev.kind}", {"core_t_s": round(ev.t_s, 4), "detail": ev.detail})
                self._recorder.write_state(
                    {
                        "mono_ns": now_ns,
                        "pose_mono_ns": latest_pose_ns,
                        "gen": st.recenter_gen,
                        "pose_status": st.pose_status,
                        "state_code": st.state_code,
                        "motion_state": st.motion_state,
                        "heading_mode": st.heading_mode,
                        "heading_estimator": st.heading_estimator,
                        "tracker_health": st.tracker_health,
                        "tracker_health_reason": st.tracker_health_reason,
                        "world_lines": st.world_lines,
                        "glasses_visible_lines": st.glasses_visible_lines,
                    }
                )

        self._maybe_write_core_metrics(t_s, st)
        return st

    def _maybe_write_core_metrics(self, now_s: float, st: SpatialStatus) -> None:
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
        with self._lock:
            params = self.spatial_core.live_parameters()
            latest = self.spatial_core.pose_buffer.latest
            compute_rgb_vis = self.spatial_core.compute_rgb_visibility
        metrics = {
            "runtime": "direct",
            "floor_algorithm": self.floor_algorithm,
            "performance": self.performance,
            "compute_rgb_visibility": compute_rgb_vis,
            "pose_packets_dropped": self._pose_packets_dropped,
            "pose_age_ms": round(max(0.0, (now_s - latest.mono_ns * 1e-9) * 1000), 2)
            if latest is not None else None,
            "params": params,
            "ts_wall": time.time(),
            "plan_hz": round((cur[0] - prev[0]) / dt, 2),
            "udp_rx_hz": round((cur[1] - prev[1]) / dt, 2),
            "rgb_rx_hz": round((cur[2] - prev[2]) / dt, 2),
            "render_hz": round((cur[3] - prev[3]) / dt, 2),
            "plan_ms_med": round(float(np.median(ms_arr)) if ms_arr else 0.0, 3),
            "plan_ms_p95": round(float(np.percentile(ms_arr, 95)) if ms_arr else 0.0, 3),
            "state_code": st.state_code,
            "motion_state": st.motion_state,
            "heading_mode": st.heading_mode,
            "heading_estimator": st.heading_estimator,
            "tracker_health": st.tracker_health,
            "tracker_health_reason": st.tracker_health_reason,
            "near_proximity": bool(st.near_proximity_enabled),
            "down_gaze_enabled": bool(st.gaze_gate_enabled),
            "motion_filter_mode": st.motion_filter_rate_mode,
            "effective_motion_hz": round(float(st.effective_motion_hz), 2),
            "visible_lines": int(st.glasses_visible_lines),
            "world_lines": int(st.world_lines),
        }
        try:
            p = Path(self._core_metrics_path)
            p.parent.mkdir(parents=True, exist_ok=True)
            tmp = p.with_name(p.name + ".tmp")
            tmp.write_text(json.dumps(metrics, separators=(",", ":")) + "\n", encoding="utf-8")
            tmp.replace(p)
        except OSError:
            pass

    def _rgb_tcp_loop(self) -> None:
        while not self._stop_evt.is_set():
            sock: Optional[socket.socket] = None
            try:
                sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                sock.settimeout(1.0)
                sock.connect(("127.0.0.1", self.rgb_tcp_port))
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
                        break
                    if size == 0 or size > 16 * 1024 * 1024:
                        break
                    jpeg_bytes = _recv_exact(sock, size, self._stop_evt)
                    if jpeg_bytes is None:
                        break
                    arr = np.frombuffer(jpeg_bytes, dtype=np.uint8)
                    self._ingest_rgb_jpeg(arr, cap_mono_ns, sdk_ts_ns, seq, w, h)
            except OSError:
                if not self._stop_evt.is_set():
                    time.sleep(0.4)
            finally:
                if sock is not None:
                    try:
                        sock.close()
                    except OSError:
                        pass

    def _open_rgb_device(self) -> cv2.VideoCapture:
        capture = cv2.VideoCapture(self.rgb_device, cv2.CAP_V4L2)
        if not capture.isOpened():
            capture.release()
            raise RuntimeError(f"No se pudo abrir la cámara V4L2 {self.rgb_device}")
        camera = self.calib.rgb_camera
        mjpg = cv2.VideoWriter_fourcc(*"MJPG")
        capture.set(cv2.CAP_PROP_FOURCC, mjpg)
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, camera.image_width)
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, camera.image_height)
        capture.set(cv2.CAP_PROP_FPS, self.rgb_fps)
        width = int(capture.get(cv2.CAP_PROP_FRAME_WIDTH))
        height = int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT))
        fps = capture.get(cv2.CAP_PROP_FPS)
        if (width, height) != (camera.image_width, camera.image_height):
            capture.release()
            raise RuntimeError(
                f"La cámara {self.rgb_device} negoció {width}x{height}; "
                f"el perfil requiere {camera.image_width}x{camera.image_height}"
            )
        if int(capture.get(cv2.CAP_PROP_FOURCC)) != mjpg or not capture.set(cv2.CAP_PROP_CONVERT_RGB, 0):
            capture.release()
            raise RuntimeError(f"La cámara {self.rgb_device} no admite captura V4L2 en MJPEG")
        print(f"RGB V4L2: {self.rgb_device} ({width}x{height} a {fps:g} FPS)", flush=True)
        return capture

    def _rgb_device_loop(self, capture: cv2.VideoCapture) -> None:
        camera = self.calib.rgb_camera
        seq = 0
        try:
            while not self._stop_evt.is_set():
                ok, jpeg = capture.read()
                if ok:
                    seq += 1
                    self._ingest_rgb_jpeg(jpeg, time.monotonic_ns(), 0, seq, camera.image_width, camera.image_height)
                elif not self._stop_evt.is_set():
                    print(f"No se pudo leer la cámara V4L2 {self.rgb_device}", flush=True)
                    break
        finally:
            capture.release()

    def _ingest_rgb_jpeg(
        self, jpeg: np.ndarray, cap_mono_ns: int, sdk_ts_ns: int, seq: int, width: int, height: int
    ) -> None:
        if self._optimized or self._efficient:
            # El plano del suelo no utiliza píxeles RGB. Conserva el MJPEG original de la grabación.
            with self._recorder_lock:
                if self._recorder is not None:
                    self._recorder.write_frame(jpeg.tobytes(), cap_mono_ns, sdk_ts_ns, seq, width, height)
            with self._lock:
                self._pending_rgb = (jpeg, cap_mono_ns)
        else:
            bgr = cv2.imdecode(jpeg, cv2.IMREAD_REDUCED_COLOR_2)
            if bgr is None:
                return
            with self._recorder_lock:
                if self._recorder is not None:
                    self._recorder.write_frame(jpeg.tobytes(), cap_mono_ns, sdk_ts_ns, seq, width, height)
            bgr = self._resize_rgb(bgr)
            with self._lock:
                self.spatial_core.ingest_rgb_frame(bgr, cap_mono_ns)
        self._rgb_rx_count += 1
        self._render_evt.set()

    def _resize_rgb(self, bgr: np.ndarray) -> np.ndarray:
        size = (int(self.calib.gait.process_width), int(self.calib.gait.process_height))
        if (bgr.shape[1], bgr.shape[0]) != size:
            return cv2.resize(bgr, size, interpolation=cv2.INTER_AREA)
        return bgr

    def _render_loop(self) -> None:
        last_rec_rgb_ns = -1
        last_web_render_tp = 0.0
        min_render_dt = 1.0 / max(1.0, float(self.dev_fps))
        while not self._stop_evt.is_set():
            self._render_evt.wait(timeout=0.12)
            self._render_evt.clear()
            if self._stop_evt.is_set():
                break
            need_web = self.web_server is not None and self.web_server.has_stream_clients()
            with self._video_lock:
                video_dir = self._video_dir
            rec_wanted = video_dir is not None
            if not (need_web or rec_wanted):
                continue

            now_m = time.monotonic()
            web_due = need_web and (now_m - last_web_render_tp) >= min_render_dt
            if not rec_wanted and not web_due:
                continue

            if self._optimized or self._efficient:
                # Bajo carga, el visor toma el JPEG más reciente y no acumula cuadros por decodificar.
                with self._lock:
                    pending, self._pending_rgb = self._pending_rgb, None
                if pending is not None:
                    jpeg, cap_mono_ns = pending
                    bgr = cv2.imdecode(jpeg, cv2.IMREAD_REDUCED_COLOR_2)
                    if bgr is not None:
                        bgr = self._resize_rgb(bgr)
                        with self._lock:
                            self.spatial_core.ingest_rgb_frame(bgr, cap_mono_ns)

            with self._lock:
                st_src = self._last_status
                if st_src is None:
                    continue
                rgb_ns = self.spatial_core.latest_rgb_mono_ns
                new_video_frame = rec_wanted and rgb_ns > 0 and rgb_ns != last_rec_rgb_ns
                if self._efficient and not (web_due or new_video_frame):
                    continue
                st_loc = dataclasses.replace(
                    st_src, lines_snapshot=[copy.copy(ln) for ln in st_src.lines_snapshot]
                )
                snap = RenderSnapshot(self.spatial_core, st_loc.recenter_gen)
            with self._recorder_lock:
                recording = self._recorder is not None
            toast = self._save_toast if time.monotonic() <= self._save_toast_until else ""
            try:
                dash = compose_v033_dashboard(
                    snap,
                    st_loc,
                    recording=recording,
                    selected_param=self._selected_param,
                    save_toast=toast,
                    highlight_projection_area=self._highlight_proj,
                    incident_count=self._incident_seq,
                )
            except Exception:
                continue
            self._render_count += 1
            publish_web = web_due if self._efficient else need_web
            if publish_web:
                last_web_render_tp = time.monotonic()

            if new_video_frame:
                with self._video_lock:
                    # Un render en curso puede pertenecer a una grabación que ya terminó.
                    if self._video_dir is video_dir and video_dir is not None:
                        last_rec_rgb_ns = rgb_ns
                        if self._video is None:
                            vid = AsyncVideoRecorder(
                                video_dir / f"{video_dir.name}.mp4", dash.shape[1], dash.shape[0]
                            )
                            if vid.start():
                                self._video = vid
                            else:
                                self._video_dir = None
                        if self._video is not None:
                            self._video.submit(dash)

            if publish_web and self.web_server is not None:
                ok, enc = cv2.imencode(".jpg", dash, [int(cv2.IMWRITE_JPEG_QUALITY), 75])
                if ok:
                    self.web_server.update_frame_jpeg(enc.tobytes())

    def run(self) -> None:
        if self.web_server is not None:
            port = self.web_server.start()
            print(f"ANDA Direct Web Viewer en http://{self.web_server.host}:{port}/", flush=True)
        if self.rgb_device:
            capture = self._open_rgb_device()
            self._rgb_thread = threading.Thread(
                target=self._rgb_device_loop, args=(capture,), name="anda-direct-rgb", daemon=True
            )
            self._rgb_thread.start()
        elif self.enable_rgb:
            self._rgb_thread = threading.Thread(target=self._rgb_tcp_loop, name="anda-direct-rgb", daemon=True)
            self._rgb_thread.start()
        if self.web_server is not None or self._video_dir is not None or self._has_rgb_source:
            self._render_thread = threading.Thread(target=self._render_loop, name="anda-direct-render", daemon=True)
            self._render_thread.start()

        print(
            f"ANDA UNO Q v0.3.6 ready [direct, NO ROS2] | rx=:{self.bound_rx_port} tx=:{self.tx_addr[1]} "
            f"ctrl=:{self.bound_ctrl_port} | heading={self.spatial_core.cfg.heading_mode} "
            f"prox={self.spatial_core.cfg.near_proximity_enabled} "
            f"motion_filter={self.spatial_core.cfg.motion_filter_rate_mode}",
            flush=True,
        )
        next_plan = time.monotonic()
        while not self._stop_evt.is_set():
            self.poll_udp()
            now_s = time.monotonic()
            if now_s >= next_plan:
                self.step_once(now_s)
                while next_plan <= now_s:
                    next_plan += self.plan_period_s
                now_s = time.monotonic()
            wait_s = max(0.0, min(0.02, next_plan - now_s))
            if wait_s > 0.0:
                try:
                    select.select([self.rx_sock, self.ctrl_sock], [], [], wait_s)
                except OSError:
                    time.sleep(min(wait_s, 0.005))

    def close(self) -> None:
        self._stop_evt.set()
        self._render_evt.set()
        if self._render_thread is not None and self._render_thread.is_alive():
            self._render_thread.join(timeout=1.5)
        if self._rgb_thread is not None and self._rgb_thread.is_alive():
            self._rgb_thread.join(timeout=1.5)
        self._stop_recording()
        for th in self._video_finalizers:
            th.join(timeout=15.0)
        if self.web_server is not None:
            self.web_server.stop()
        self.rx_sock.close()
        self.ctrl_sock.close()
        self.tx_sock.close()


def _parse_tri_bool(val: str) -> Optional[bool]:
    s = str(val or "").strip().lower()
    if s in ("true", "1", "yes"):
        return True
    if s in ("false", "0", "no"):
        return False
    return None


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="ANDA UNO Q Direct Spatial Runtime v0.3.6 (sin ROS 2)")
    parser.add_argument("--profile", default=str(DEFAULT_PROFILE))
    parser.add_argument("--heading-mode", default="auto")
    parser.add_argument("--near-proximity", default="auto")
    parser.add_argument("--down-gaze", default="auto")
    parser.add_argument("--motion-filter-rate-mode", default="auto")
    parser.add_argument("--no-auto-calibrate", action="store_true")
    parser.add_argument("--grid", action="store_true")
    parser.add_argument("--spacing", type=float, default=-1.0)
    parser.add_argument("--eye-height", type=float, default=-1.0)
    parser.add_argument("--estatura", type=float, default=-1.0, help="Estatura del usuario en metros (deriva alturas)")
    parser.add_argument("--heading-estimator", default="auto", choices=("auto", "legacy", "gait_cycle"))
    parser.add_argument("--tracker-health", default="auto", help="auto|on|off")
    parser.add_argument("--udp-rx-port", type=int, default=50051)
    parser.add_argument("--udp-tx-port", type=int, default=50052)
    parser.add_argument("--rgb-tcp-port", type=int, default=50053)
    parser.add_argument("--ctrl-udp-port", type=int, default=50054)
    parser.add_argument("--status-udp-port", type=int, default=50055)
    parser.add_argument("--enable-rgb", action="store_true")
    parser.add_argument("--rgb-device", default="", help="Dispositivo de cámara RGB V4L2")
    parser.add_argument("--floor-algorithm", choices=("original", "optimized"), default="original")
    parser.add_argument("--performance", choices=("original", "optimized"), default="original")
    parser.add_argument("--rgb-fps", type=int, default=15, help="Frecuencia solicitada a V4L2")
    parser.add_argument("--dev-fps", type=float, default=6.0, help="Limite FPS de composicion del visor web")
    parser.add_argument("--web-port", type=int, default=0)
    parser.add_argument("--web-host", default="0.0.0.0")
    parser.add_argument("--record-dir", default="")
    parser.add_argument("--core-metrics", default=os.environ.get("ANDA_CORE_METRICS_PATH", ""))
    parser.add_argument("--native-metrics", default=os.environ.get("ANDA_NATIVE_METRICS_PATH", ""))
    args = parser.parse_args(argv)
    if args.rgb_device and args.rgb_fps <= 0:
        parser.error("--rgb-fps debe ser positivo")

    cv2.setNumThreads(1)

    rt = DirectSpatialRuntime(
        profile_path=args.profile,
        heading_mode=args.heading_mode,
        near_proximity_enabled=_parse_tri_bool(args.near_proximity),
        down_gaze_enabled=_parse_tri_bool(args.down_gaze),
        motion_filter_rate_mode=args.motion_filter_rate_mode,
        auto_calibrate=not args.no_auto_calibrate,
        show_tile_grid=args.grid,
        step_spacing_m=args.spacing,
        eye_height_m=args.eye_height,
        user_stature_m=args.estatura,
        heading_estimator=None if args.heading_estimator == "auto" else args.heading_estimator,
        tracker_health_enabled=_parse_tri_bool(args.tracker_health.replace("on", "true").replace("off", "false")),
        udp_rx_port=args.udp_rx_port,
        udp_tx_port=args.udp_tx_port,
        rgb_tcp_port=args.rgb_tcp_port,
        ctrl_udp_port=args.ctrl_udp_port,
        status_udp_port=args.status_udp_port,
        enable_rgb=args.enable_rgb,
        dev_fps=args.dev_fps,
        web_port=args.web_port,
        web_host=args.web_host,
        record_dir=args.record_dir,
        core_metrics_path=args.core_metrics,
        native_metrics_path=args.native_metrics,
        rgb_device=args.rgb_device,
        rgb_fps=args.rgb_fps,
        floor_algorithm=args.floor_algorithm,
        performance=args.performance,
    )

    def _sig(_signum: int, _frame: Any) -> None:
        rt._stop_evt.set()

    signal.signal(signal.SIGINT, _sig)
    signal.signal(signal.SIGTERM, _sig)

    try:
        rt.run()
    finally:
        rt.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

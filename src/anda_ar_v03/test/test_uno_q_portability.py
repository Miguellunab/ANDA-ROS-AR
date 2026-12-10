"""Pruebas de portabilidad UNO Q para ANDA V0.3.3 Preview."""

from __future__ import annotations

import builtins
import json
from pathlib import Path
import socket
import sys
import time
import urllib.request

import numpy as np

from anda_ar_v03.calibration import load_calibration_config
from anda_ar_v03.direct_runtime import DirectSpatialRuntime
from anda_ar_v03.perf_monitor import (
    PerfSampler,
    parse_kgsl_gpubusy,
    parse_meminfo,
    parse_proc_stat,
    read_cpu_freq_mhz,
    read_gpu_stats,
    read_power_watts,
    read_thermal_zones,
)
from anda_ar_v03.pose_buffer import (
    batch_quads_visible_in_display,
    display_camera_transform_gl,
    gl_pose_to_ros,
    quad_visible_in_display,
)
from anda_ar_v03.spatial_core import SpatialFloorCore
from anda_ar_v03.verify_v033_preview import V033_PROFILE, _compare_with_baseline, _run_synthetic_verification
from anda_ar_v03.web_viewer import WebViewerServer


def _ros_ypr_to_gl(pos_ros: list[float], yaw_deg: float, pitch_deg: float) -> list[float]:
    import math

    cy = math.cos(math.radians(yaw_deg) * 0.5)
    sy = math.sin(math.radians(yaw_deg) * 0.5)
    cp = math.cos(math.radians(pitch_deg) * 0.5)
    sp = math.sin(math.radians(pitch_deg) * 0.5)
    w = cp * cy
    x = -sp * sy
    y = sp * cy
    z = cp * sy
    return [float(-pos_ros[1]), float(pos_ros[2]), float(-pos_ros[0]), float(w), float(-y), float(z), float(-x)]


def test_direct_runtime_matches_spatial_core_exactly(tmp_path: Path):
    calib = load_calibration_config(V033_PROFILE)
    ref = SpatialFloorCore(calib, auto_calibrate_on_lock=True, heading_mode="hybrid_preview")
    rt = DirectSpatialRuntime(
        profile_path=V033_PROFILE,
        udp_rx_port=0,
        udp_tx_port=59991,
        ctrl_udp_port=0,
        status_udp_port=0,
        web_port=0,
        recordings_root=tmp_path / "rec",
        core_metrics_path=str(tmp_path / "core_metrics.json"),
    )
    try:
        for i in range(50):
            t_s = i * 0.033
            px = max(0.0, (i - 10) * 0.025)
            p7 = _ros_ypr_to_gl([px, 0.0, 1.65], 0.0, 48.0)
            imu = [0.0, 0.0, 9.72, 0.0, 0.0, 0.0]

            ref.ingest_imu_agg(imu[:3], 0.05, 5.0, 16, t_s)
            ref.ingest_gl_pose(p7, int(t_s * 1e9), 1, 0, t_s)
            st_ref = ref.step(t_s)

            rt.ingest_pose_packet(
                {
                    "mono_ns": int(t_s * 1e9),
                    "gen": 1,
                    "status": 0,
                    "pose": p7,
                    "imu_agg": [imu[0], imu[1], imu[2], 0.05, 5.0, 16],
                },
                now_s=t_s,
            )
            st_rt = rt.step_once(now_s=t_s)

            assert st_rt.state_code == st_ref.state_code
            assert st_rt.motion_state == st_ref.motion_state
            assert st_rt.heading_mode == st_ref.heading_mode
            assert st_rt.world_lines == st_ref.world_lines
            assert st_rt.glasses_visible_lines == st_ref.glasses_visible_lines
            assert len(st_rt.quads_gl) == len(st_ref.quads_gl)
            assert np.allclose(st_rt.quads_gl, st_ref.quads_gl, atol=1e-6)
    finally:
        rt.close()


def test_direct_runtime_mode_and_param_controls(tmp_path: Path):
    rt = DirectSpatialRuntime(
        profile_path=V033_PROFILE,
        udp_rx_port=0,
        udp_tx_port=59992,
        ctrl_udp_port=0,
        status_udp_port=0,
        web_port=0,
        recordings_root=tmp_path / "rec",
    )
    try:
        assert rt.spatial_core.cfg.heading_mode == "hybrid_preview"
        rt.handle_control_dict({"cmd": "set_heading_mode", "mode": "move_aligned"})
        assert rt.spatial_core.cfg.heading_mode == "move_aligned"
        rt.handle_control_dict({"cmd": "set_near_proximity", "enabled": False})
        assert rt.spatial_core.cfg.near_proximity_enabled is False
        rt.handle_control_dict({"cmd": "set_down_gaze", "enabled": False})
        assert rt.spatial_core.cfg.down_gaze_enabled is False
        rt.handle_control_dict({"cmd": "set_motion_filter_mode", "mode": "legacy_60hz"})
        assert rt.spatial_core.motion_filter.rate_mode == "legacy_60hz"
        rt.handle_control_dict({"cmd": "adjust_param", "param": "spacing", "delta": 0.04})
        assert abs(rt.spatial_core.cfg.step_spacing_m - 0.46) < 1e-4
    finally:
        rt.close()


def test_dev_dashboard_imports_without_v030_ai_packages(monkeypatch):
    real_import = builtins.__import__

    def _blocked_import(name, globals=None, locals=None, fromlist=(), level=0):
        if name.startswith("anda_ar_perception") or name.startswith("anda_ar_v02") or name.startswith("onnxruntime"):
            raise ImportError(f"Simulated missing package: {name}")
        return real_import(name, globals, locals, fromlist, level)

    for k in list(sys.modules):
        if k == "anda_ar_v03.dev_dashboard" or k.startswith("anda_ar_perception") or k.startswith("anda_ar_v02"):
            monkeypatch.delitem(sys.modules, k, raising=False)

    monkeypatch.setattr(builtins, "__import__", _blocked_import)
    import anda_ar_v03.dev_dashboard as dd

    assert dd.CLASS_COLORS_BGR is None
    assert dd.render_memory_map_bgr is None
    assert callable(dd.compose_v033_dashboard)


def test_perf_monitor_parsers_and_sampler(tmp_path: Path):
    proc = tmp_path / "proc"
    sysfs = tmp_path / "sys"
    (proc / "101").mkdir(parents=True)
    (proc / "102").mkdir(parents=True)
    (sysfs / "class" / "kgsl" / "kgsl-3d0").mkdir(parents=True)
    (sysfs / "class" / "thermal" / "thermal_zone0").mkdir(parents=True)
    (sysfs / "class" / "power_supply" / "usb").mkdir(parents=True)

    assert parse_proc_stat("cpu  100 0 50 850 0 0 0 0\n") == (850, 1000)
    mem = parse_meminfo("MemTotal:        2048000 kB\nMemAvailable:    1024000 kB\n")
    assert mem["ram_total_mb"] == 2000.0
    assert mem["ram_used_mb"] == 1000.0
    assert parse_kgsl_gpubusy("250 1000\n") == 25.0

    (proc / "stat").write_text("cpu  100 0 50 850 0 0 0 0\n", encoding="utf-8")
    (proc / "meminfo").write_text("MemTotal:        2048000 kB\nMemAvailable:    1024000 kB\n", encoding="utf-8")
    (proc / "101" / "stat").write_text("101 (anda_ar) S 1 101 101 0 -1 0 0 0 0 0 10 5 0 0\n", encoding="utf-8")
    (proc / "101" / "status").write_text("Name:\tanda_ar\nVmRSS:\t   20480 kB\n", encoding="utf-8")
    (proc / "102" / "stat").write_text("102 (worker) S 101 101 101 0 -1 0 0 0 0 0 20 10 0 0\n", encoding="utf-8")
    (proc / "102" / "status").write_text("Name:\tworker\nVmRSS:\t   40960 kB\n", encoding="utf-8")

    (sysfs / "class" / "kgsl" / "kgsl-3d0" / "gpubusy").write_text("400 1000\n", encoding="utf-8")
    (sysfs / "class" / "kgsl" / "kgsl-3d0" / "gpuclk").write_text("845000000\n", encoding="utf-8")
    (sysfs / "class" / "thermal" / "thermal_zone0" / "type").write_text("cpu-0-0\n", encoding="utf-8")
    (sysfs / "class" / "thermal" / "thermal_zone0" / "temp").write_text("48500\n", encoding="utf-8")
    (sysfs / "class" / "power_supply" / "usb" / "power_now").write_text("3250000\n", encoding="utf-8")

    assert read_gpu_stats(sysfs) == {"gpu_pct": 40.0, "gpu_mhz": 845.0}
    assert read_thermal_zones(sysfs)["temp_max_c"] == 48.5
    assert read_power_watts(sysfs) == 3.25

    pid_file = tmp_path / "anda.pids"
    pid_file.write_text("101\n", encoding="utf-8")
    nat_p = tmp_path / "native.json"
    core_p = tmp_path / "core.json"
    nat_p.write_text(json.dumps({"render_fps": 60.0, "pose_hz": 60.0}), encoding="utf-8")
    core_p.write_text(json.dumps({"runtime": "direct", "plan_hz": 30.3}), encoding="utf-8")

    sampler = PerfSampler(pid_file=pid_file, native_metrics_path=nat_p, core_metrics_path=core_p, proc_root=proc, sys_root=sysfs)
    s0 = sampler.sample()
    assert s0["anda_procs"] == 2
    assert s0["anda_rss_mb"] == 60.0

    # Segundo sample con ticks incrementados
    (proc / "stat").write_text("cpu  140 0 60 1800 0 0 0 0\n", encoding="utf-8")
    (proc / "101" / "stat").write_text("101 (anda_ar) S 1 101 101 0 -1 0 0 0 0 0 25 10 0 0\n", encoding="utf-8")
    s1 = sampler.sample()
    assert s1["cpu_total_pct"] == 5.0
    assert s1["anda_cpu_pct"] is not None and s1["anda_cpu_pct"] > 0.0
    assert s1["gpu_pct"] == 40.0
    assert s1["temp_max_c"] == 48.5
    assert s1["power_w"] == 3.25


def test_web_viewer_serves_status_and_forwards_udp_cmd(tmp_path: Path):
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(("127.0.0.1", 0))
    rx.settimeout(1.0)
    ctrl_port = rx.getsockname()[1]

    nat_p = tmp_path / "native.json"
    nat_p.write_text(json.dumps({"render_fps": 59.9, "gl_renderer": "FD702"}), encoding="utf-8")
    srv = WebViewerServer(
        host="127.0.0.1",
        port=0,
        ctrl_udp_port=ctrl_port,
        status_provider=lambda: {"status": {"heading_mode": "hybrid_preview"}, "params": {"spacing": "0.42"}},
        native_metrics_path=str(nat_p),
    )
    port = srv.start()
    try:
        with urllib.request.urlopen(f"http://127.0.0.1:{port}/", timeout=2.0) as r:
            html = r.read().decode("utf-8")
            assert r.status == 200
            assert "ANDA V0.3.3" in html

        with urllib.request.urlopen(f"http://127.0.0.1:{port}/status.json", timeout=2.0) as r:
            st = json.loads(r.read().decode("utf-8"))
            assert st["status"]["heading_mode"] == "hybrid_preview"
            assert st["native"]["gl_renderer"] == "FD702"

        req = urllib.request.Request(
            f"http://127.0.0.1:{port}/cmd",
            data=json.dumps({"cmd": "set_heading_mode", "mode": "move_aligned"}).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with urllib.request.urlopen(req, timeout=2.0) as r:
            assert r.status == 200

        pkt, _ = rx.recvfrom(1024)
        assert json.loads(pkt.decode("utf-8")) == {"cmd": "set_heading_mode", "mode": "move_aligned"}
    finally:
        srv.stop()
        rx.close()


def test_synthetic_verification_and_baseline_comparator(tmp_path: Path):
    rows = _run_synthetic_verification()
    assert len(rows) == 2

    fake_row = {
        "session": "P01_B01_Cabeza_Estatica",
        "heading_mode": "hybrid_preview",
        "motion_rate_mode": "adaptive",
        "walking_pct": 0.0,
        "az_rms_median": 0.015,
        "total_distance_m": 0.01,
        "first_vis_med_m": 0.9,
        "max_drift_mm": 0.0,
        "abrupt_wipes": 0,
        "realign_move": 0,
        "realign_gaze": 0,
    }
    base_p = tmp_path / "base.json"
    base_p.write_text(json.dumps({"rows": [fake_row]}), encoding="utf-8")
    assert _compare_with_baseline([fake_row], base_p) is True

    bad_row = dict(fake_row, walking_pct=5.0)
    assert _compare_with_baseline([bad_row], base_p) is False


def test_batch_quads_visible_matches_scalar_parity():
    calib = load_calibration_config(V033_PROFILE)
    pose7 = _ros_ypr_to_gl([0.0, 0.0, 1.65], 0.0, 48.0)
    pos_ros, quat_ros = gl_pose_to_ros(pose7)
    tf = display_camera_transform_gl(pos_ros, quat_ros, calib.display_optics)

    # 1) Completely inside FOV (about 1.4m ahead on floor z=0)
    q_in = np.array(
        [[1.2, -0.3, 0.0], [1.2, 0.3, 0.0], [1.25, 0.3, 0.0], [1.25, -0.3, 0.0]],
        dtype=np.float64,
    )
    # 2) Far off to the side / out of horizontal FOV
    q_out = np.array(
        [[1.4, 4.0, 0.0], [1.4, 4.6, 0.0], [1.45, 4.6, 0.0], [1.45, 4.0, 0.0]],
        dtype=np.float64,
    )
    # 3) Completely behind camera
    q_behind = np.array(
        [[-2.0, -0.3, 0.0], [-2.0, 0.3, 0.0], [-1.95, 0.3, 0.0], [-1.95, -0.3, 0.0]],
        dtype=np.float64,
    )
    # 4) Straddling near_z plane (one edge near eye, one edge ahead)
    q_straddle = np.array(
        [[-0.2, -0.25, 1.55], [-0.2, 0.25, 1.55], [1.2, 0.25, 1.15], [1.2, -0.25, 1.15]],
        dtype=np.float64,
    )

    quads = np.stack([q_in, q_out, q_behind, q_straddle])
    batch = batch_quads_visible_in_display(
        quads, pos_ros, quat_ros, calib.display_optics, cam_transform=tf
    )
    scalar = np.array(
        [
            quad_visible_in_display(q, pos_ros, quat_ros, calib.display_optics, cam_transform=tf)
            for q in quads
        ],
        dtype=bool,
    )
    assert np.array_equal(batch, scalar)
    assert bool(batch[0]) is True
    assert bool(batch[1]) is False
    assert bool(batch[2]) is False


def test_spatial_core_eco_skips_rgb_visibility_without_changing_quads():
    calib_a = load_calibration_config(V033_PROFILE)
    calib_b = load_calibration_config(V033_PROFILE)
    core_rgb = SpatialFloorCore(calib_a, auto_calibrate_on_lock=True, heading_mode="hybrid_preview", compute_rgb_visibility=True)
    core_eco = SpatialFloorCore(calib_b, auto_calibrate_on_lock=True, heading_mode="hybrid_preview", compute_rgb_visibility=False)

    for i in range(40):
        t_s = i * 0.033
        px = max(0.0, (i - 8) * 0.025)
        p7 = _ros_ypr_to_gl([px, 0.0, 1.65], 0.0, 48.0)
        imu = [0.0, 0.0, 9.72, 0.0, 0.0, 0.0]

        core_rgb.ingest_imu_agg(imu[:3], 0.04, 4.0, 16, t_s)
        core_rgb.ingest_gl_pose(p7, int(t_s * 1e9), 1, 0, t_s)
        st_rgb = core_rgb.step(t_s)

        core_eco.ingest_imu_agg(imu[:3], 0.04, 4.0, 16, t_s)
        core_eco.ingest_gl_pose(p7, int(t_s * 1e9), 1, 0, t_s)
        st_eco = core_eco.step(t_s)

        assert st_eco.state_code == st_rgb.state_code
        assert st_eco.motion_state == st_rgb.motion_state
        assert st_eco.glasses_visible_lines == st_rgb.glasses_visible_lines
        assert st_eco.rgb_visible_lines == 0
        assert st_eco.first_visible_dist_m == st_rgb.first_visible_dist_m
        assert np.allclose(st_eco.quads_gl, st_rgb.quads_gl, atol=1e-6)


def test_direct_runtime_defers_rgb_and_forwards_reset_vio(tmp_path: Path):
    tx_rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    tx_rx.bind(("127.0.0.1", 0))
    tx_rx.settimeout(1.0)
    tx_port = tx_rx.getsockname()[1]

    rt = DirectSpatialRuntime(
        profile_path=V033_PROFILE,
        udp_rx_port=0,
        udp_tx_port=tx_port,
        ctrl_udp_port=0,
        status_udp_port=0,
        web_port=0,
        floor_algorithm="optimized",
        recordings_root=tmp_path / "rec",
    )
    try:
        # Enqueue JPEG payload in optimized mode without viewer/recorder: decode stays deferred & ECO skips RGB projection
        assert rt.spatial_core.compute_rgb_visibility is False
        rt._ingest_rgb_jpeg(np.zeros(4, dtype=np.uint8), 123456, 0, 1, 640, 360)
        assert rt._rgb_rx_count == 1
        assert rt._pending_rgb is not None
        assert rt.spatial_core.latest_rgb_bgr is None

        rt.handle_control_dict({"cmd": "reset_vio"})
        pkt, _ = tx_rx.recvfrom(1024)
        assert json.loads(pkt.decode("utf-8")) == {"cmd": "reset_vio"}
    finally:
        rt.close()
        tx_rx.close()


def test_perf_monitor_cpu_freq_and_devfreq(tmp_path: Path):
    sysfs = tmp_path / "sys"
    (sysfs / "devices" / "system" / "cpu" / "cpu0" / "cpufreq").mkdir(parents=True)
    (sysfs / "devices" / "system" / "cpu" / "cpu1" / "cpufreq").mkdir(parents=True)
    (sysfs / "class" / "devfreq" / "5900000.gpu").mkdir(parents=True)

    (sysfs / "devices" / "system" / "cpu" / "cpu0" / "cpufreq" / "scaling_cur_freq").write_text("1800000\n", encoding="utf-8")
    (sysfs / "devices" / "system" / "cpu" / "cpu1" / "cpufreq" / "scaling_cur_freq").write_text("1200000\n", encoding="utf-8")
    (sysfs / "class" / "devfreq" / "5900000.gpu" / "cur_freq").write_text("355200000\n", encoding="utf-8")
    (sysfs / "class" / "devfreq" / "5900000.gpu" / "load").write_text("12@355200000Hz\n", encoding="utf-8")

    assert read_cpu_freq_mhz(sysfs) == 1500.0
    assert read_gpu_stats(sysfs) == {"gpu_pct": 12.0, "gpu_mhz": 355.2}

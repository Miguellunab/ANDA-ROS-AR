"""Pruebas de salud del tracker, recuperacion sin recalibrar y alturas separadas (research/robust-walking-heading)."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest

from anda_ar_v03.calibration import AndaCalibrationConfig, resolve_heights
from anda_ar_v03.spatial_core import SpatialFloorCore
from anda_ar_v03.tracker_health import TrackerHealthConfig, TrackerHealthMonitor, YawBridge

from test_v031_spatial import _ros_ypr_to_gl_pose

DT = 1.0 / 30.0


def _walk_stream(mon: TrackerHealthMonitor, t0: float, dur: float, speed=0.35, z0=1.6, fn=None):
    """Marcha recta con balanceo; ``fn(t, pos)`` puede distorsionar la pose. Devuelve ultimo reporte y tiempo."""
    t = t0
    x = 0.0
    rep = None
    while t < t0 + dur:
        x += speed * DT
        pos = np.array([x, 0.05 * math.sin(2 * math.pi * 0.5 * t), z0 + 0.02 * math.sin(2 * math.pi * 1.0 * t)])
        if fn is not None:
            pos = fn(t, pos)
        rep = mon.update(t, pos, 1, False)
        t += DT
    return rep, t


def test_monitor_clean_walk_has_no_false_alarm():
    mon = TrackerHealthMonitor()
    for speed in (0.2, 0.5, 1.0):
        mon.reset()
        rep, _ = _walk_stream(mon, 0.0, 30.0, speed=speed)
        assert rep.state == "HEALTHY", speed


def test_monitor_flags_jump_speed_vertical_and_recovers():
    def jump(t, p):
        return p + np.array([0.6, 0.0, 0.0]) if t >= 10.0 else p

    def vdrift(t, p):
        return p + np.array([0.0, 0.0, 0.4 * min(max(t - 10.0, 0.0), 3.0)])

    def burst(t, p):
        return p + np.array([2.5 * min(max(t - 10.0, 0.0), 1.5), 0.0, 0.0])

    for fn, bound_s in ((jump, 0.2), (vdrift, 1.6), (burst, 1.0)):
        mon = TrackerHealthMonitor()
        t = 0.0
        first_bad = None
        recovered = None
        x = 0.0
        while t < 24.0:
            x += 0.35 * DT
            pos = fn(t, np.array([x, 0.05 * math.sin(math.pi * t), 1.6]))
            rep = mon.update(t, pos, 1, False)
            if rep.state != "HEALTHY" and first_bad is None:
                first_bad = t
            if rep.recovered and recovered is None:
                recovered = t
            t += DT
        assert first_bad is not None and first_bad - 10.0 <= bound_s, (fn.__name__, first_bad)
        assert recovered is not None and recovered > first_bad, fn.__name__
        assert mon.state == "HEALTHY"


def test_monitor_initial_acquisition_is_not_an_episode():
    mon = TrackerHealthMonitor()
    for k in range(10):
        mon.mark_lost(k * DT)
    rep = mon.update(10 * DT, np.array([0.0, 0.0, 1.6]), 1, False)
    assert rep.state == "HEALTHY" and not rep.recovered


def test_monitor_loss_after_healthy_requires_stabilisation():
    mon = TrackerHealthMonitor()
    _, t = _walk_stream(mon, 0.0, 5.0)
    for k in range(30):
        mon.mark_lost(t + k * DT)
    t += 30 * DT
    rep = mon.update(t, np.array([9.0, 9.0, 0.0]), 2, False)
    assert rep.state == "DEGRADED"
    got = None
    for k in range(1, 80):
        rep = mon.update(t + k * DT, np.array([9.0, 9.0, 0.0]), 2, False)
        if rep.recovered:
            got = rep
            break
    assert got is not None and got.frame_reset and got.z_ref == pytest.approx(0.0, abs=1e-6)


def test_yaw_bridge_integrates_gyro_about_gravity():
    br = YawBridge()
    t = 0.0
    while t < 2.0:
        # cabeza erguida: cuerpo (-ay, ax, az) = (0, 0, g); giro alrededor de z de 0.5 rad/s
        br.ingest(t, [0.0, 0.0, 9.81, 0.0, 0.0, 0.5])
        t += 0.01
    assert br.delta_deg(0.0, 1.99) == pytest.approx(math.degrees(0.5 * 1.99), abs=1.0)
    # sin movimiento de giro, el acumulado no cambia
    br.reset()
    for k in range(100):
        br.ingest(k * 0.01, [0.0, 0.0, 9.81, 0.0, 0.0, 0.0])
    assert abs(br.delta_deg(0.0, 0.99)) < 0.1


def _core() -> SpatialFloorCore:
    calib = AndaCalibrationConfig()
    calib.gait.eye_height_m = 2.15
    return SpatialFloorCore(calib, auto_calibrate_on_lock=True)


def _drive(core, t0, dur, fn=None, status=0, gen=1, yaw=0.0, speed=0.35):
    t = t0
    x = 0.4 * (t0 - 1.0)
    last = None
    while t < t0 + dur:
        x += speed * DT
        pos = np.array([x, 0.05 * math.sin(math.pi * t), 1.55])
        if fn is not None:
            pos = fn(t, pos)
        core.ingest_gl_pose(_ros_ypr_to_gl_pose(pos, yaw, 35.0), int(t * 1e9), gen, status, t, imu_6=[0.0, 0.0, 9.81, 0.0, 0.0, 0.0])
        last = core.step(t)
        t += DT
    return last, t


def test_core_vertical_drift_is_reanchored_and_height_calibration_kept():
    core = _core()
    st, t = _drive(core, 1.0, 12.0)
    assert st.state_code == "ACTIVE_VISIBLE"
    h0 = st.current_height_above_floor_m
    assert h0 == pytest.approx(2.15, abs=0.1)

    def drift(tt, p):
        return p + np.array([0.0, 0.0, -0.45 * min(max(tt - 13.0, 0.0), 3.0)])  # baja 1.35 m

    st2, t = _drive(core, t, 3.0, fn=drift)
    assert st2.state_code == "TRACKING_LOST" and st2.tracker_health != "HEALTHY"
    assert st2.lines_snapshot == [] and st2.quads_gl == []
    st3, t = _drive(core, t, 6.0, fn=lambda tt, p: drift(tt, p))
    assert st3.state_code == "ACTIVE_VISIBLE"
    # misma altura de calibracion que antes, sin recalibrar y sin cambiar el tamaño de las lineas
    assert st3.current_height_above_floor_m == pytest.approx(2.15, abs=0.15)
    assert any(ev.kind == "TRACKER_RECOVERED" for ev in core.events)


def test_core_floor_follows_slow_vertical_drift_without_blackout():
    core = _core()
    st, t = _drive(core, 1.0, 5.0)
    z_before = core.z_floor_m

    def slow(tt, p):
        return p + np.array([0.0, 0.0, 0.03 * (tt - 6.0)])  # 3 cm/s hacia arriba durante 20 s

    for _ in range(1):
        st, t = _drive(core, t, 20.0, fn=slow)
        assert st.state_code == "ACTIVE_VISIBLE"
    assert core.z_floor_m > z_before + 0.2  # el suelo siguio la deriva
    assert st.current_height_above_floor_m == pytest.approx(2.15, abs=0.25)


def test_core_frame_reset_with_loss_reanchors_to_gaze_heading():
    core = _core()
    st, t = _drive(core, 1.0, 10.0, yaw=0.0)
    for k in range(60):  # perdida 2 s
        core.ingest_gl_pose(_ros_ypr_to_gl_pose(np.zeros(3) + [0, 0, 1.55], 0.0, 35.0), int(t * 1e9), 1, 1, t)
        core.step(t)
        t += DT
    # vuelve en marco nuevo (gen 2) con la cabeza mirando a +80 grados del nuevo cero
    st, t = _drive(core, t, 6.0, gen=2, yaw=80.0, speed=0.0)
    assert st.state_code == "ACTIVE_VISIBLE"
    assert st.track_heading_deg == pytest.approx(80.0, abs=5.0)
    assert st.current_height_above_floor_m == pytest.approx(2.15, abs=0.15)


def test_guard_can_be_toggled_for_field_comparison():
    core = _core()
    _drive(core, 1.0, 3.0)
    assert core.toggle_tracker_health(3.0) is False
    st = core.step(3.1)
    assert st.tracker_guard_on is False
    assert core.toggle_tracker_health(3.2) is True


def test_height_relations_separate_physical_and_render():
    phys, render = resolve_heights(stature_m=1.70)
    assert phys == pytest.approx(1.65, abs=0.01) and render == pytest.approx(2.15, abs=0.02)
    phys2, render2 = resolve_heights(stature_m=1.50)
    assert phys2 < phys and render2 == pytest.approx(phys2 * 2.15 / 1.65, abs=1e-6)
    phys3, render3 = resolve_heights(render_height_m=2.15)
    assert render3 == 2.15 and phys3 == pytest.approx(1.65, abs=0.01)
    _, render4 = resolve_heights(stature_m=1.70, render_height_m=2.0)
    assert render4 == 2.0


def test_launch_passes_flexible_params_as_strings():
    """El YAML de parametros convertia ``true`` en bool y el nodo (str) abortaba: deben ir como ParameterValue(str)."""
    src = (Path(__file__).resolve().parents[1] / "launch" / "anda_v030.launch.py").read_text(encoding="utf-8")
    for key in ("audio_enabled", "visual_enabled", "down_gaze_enabled", "near_proximity_enabled"):
        line = next(l for l in src.splitlines() if f'"{key}"' in l and "LaunchConfiguration" in l)
        assert "ParameterValue" in line and "value_type=str" in line, key

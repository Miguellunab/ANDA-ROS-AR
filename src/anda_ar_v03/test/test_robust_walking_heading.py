"""Pruebas del estimador de rumbo robusto al balanceo lateral (research/robust-walking-heading)."""

from __future__ import annotations

import math

import numpy as np

from anda_ar_v03.calibration import AndaCalibrationConfig, calibration_from_dict
from anda_ar_v03.heading_estimator import GaitCycleHeadingEstimator
from anda_ar_v03.spatial_core import SpatialFloorCore

from test_v031_spatial import _ros_ypr_to_gl_pose


def _walk(core: SpatialFloorCore, legs, speed=0.3, sway_amp=0.06, sway_hz=0.5, head_yaw=None, dt=1.0 / 30.0, at=None):
    """Camina por tramos [(rumbo_deg, duración_s)] con balanceo lateral sinusoidal de la cabeza."""
    t = 1.0
    base = np.zeros(2)
    out = []
    phase = 0.0
    at = sorted(at or [], key=lambda a: a[0])
    for heading_deg, dur in legs:
        u = np.array([math.cos(math.radians(heading_deg)), math.sin(math.radians(heading_deg))])
        n = np.array([-u[1], u[0]])
        for _ in range(int(dur / dt)):
            base = base + u * speed * dt
            phase += 2.0 * math.pi * sway_hz * dt
            xy = base + n * sway_amp * math.sin(phase)
            yaw = heading_deg if head_yaw is None else head_yaw
            core.ingest_gl_pose(_ros_ypr_to_gl_pose(np.array([xy[0], xy[1], 1.55]), yaw, 35.0), int(t * 1e9), 1, 0, t)
            while at and t >= at[0][0]:
                at.pop(0)[1](t)
            st = core.step(t)
            out.append((t, st))
            t += dt
    return out


def _core(estimator: str) -> SpatialFloorCore:
    calib = AndaCalibrationConfig()
    calib.spatial_dev.heading_estimator = estimator
    calib.spatial_dev.motion_filter_rate_mode = "adaptive"
    return SpatialFloorCore(calib, auto_calibrate_on_lock=True, heading_mode="move_aligned")


def _realigns(core: SpatialFloorCore) -> int:
    return sum(1 for ev in core.events if ev.kind == "TRACK_REALIGNED_TO_MOVE")


def test_estimator_cancels_sway_over_one_stride():
    est = GaitCycleHeadingEstimator()
    est.note_cadence(0.0, 60.0)  # 60 pasos/min -> zancada 2.0 s
    t = 0.0
    obs = None
    for k in range(int(6.0 * 30)):
        t = k / 30.0
        est.note_cadence(t, 60.0)
        # avance 0.25 m/s hacia -75 deg con balanceo de 6 cm a 0.5 Hz perpendicular
        h = math.radians(-75.0)
        u = np.array([math.cos(h), math.sin(h)])
        n = np.array([-u[1], u[0]])
        xy = u * 0.25 * t + n * 0.06 * math.sin(2.0 * math.pi * 0.5 * t)
        obs = est.update(t, xy, True)
    assert obs is not None and obs.dir_xy is not None
    ang = math.degrees(math.atan2(obs.dir_xy[1], obs.dir_xy[0]))
    assert abs(ang + 75.0) < 4.0
    assert obs.window_s > 1.8 and obs.stride_source == "imu"


def test_estimator_uncertainty_grows_when_slow():
    def sigma_at(speed: float) -> float:
        est = GaitCycleHeadingEstimator()
        obs = None
        for k in range(150):
            t = k / 30.0
            est.note_cadence(t, 60.0)
            obs = est.update(t, np.array([speed * t, 0.0]), True)
        assert obs is not None and obs.dir_xy is not None
        return obs.sigma_deg

    # marcha muy lenta: mayor incertidumbre; marcha normal: la ventana adaptativa acorta el retardo (sigma <= objetivo)
    assert sigma_at(0.12) > sigma_at(0.25)
    assert sigma_at(0.5) <= GaitCycleHeadingEstimator().sigma_target_deg


def test_straight_slow_walk_with_sway_has_stable_heading_unlike_legacy():
    def max_dev(core: SpatialFloorCore) -> float:
        dev = [
            abs(st.move_heading_deg)
            for t, st in _walk(core, [(0.0, 20.0)])
            if t > 5.0 and st.move_heading_deg is not None
        ]
        return max(dev)

    new = _core("gait_cycle")
    old = _core("legacy")
    dev_new, dev_old = max_dev(new), max_dev(old)
    assert _realigns(new) == 0
    assert dev_new < 8.0  # ciclo completo: el balanceo se cancela
    assert dev_old > 20.0  # ventana de 0.45 s: el balanceo se mezcla con el avance


def test_real_turn_is_recognized_with_sway_and_without_head_cooperation():
    core = _core("gait_cycle")
    # la cabeza permanece mirando a 0 deg (no coopera) mientras el cuerpo gira 90 deg a la izquierda
    steps = _walk(core, [(0.0, 8.0), (90.0, 10.0)], head_yaw=0.0)
    t_turn = 1.0 + 8.0
    realign_t = [ev.t_s for ev in core.events if ev.kind == "TRACK_REALIGNED_TO_MOVE" and ev.t_s >= t_turn]
    assert realign_t, "no se reconoció el giro real"
    assert realign_t[0] - t_turn <= 3.0
    assert abs(steps[-1][1].track_heading_deg - 90.0) < 20.0


def test_anchored_lines_keep_world_coordinates_through_realign():
    core = _core("gait_cycle")
    seen: dict[int, np.ndarray] = {}
    for t, st in _walk(core, [(0.0, 6.0), (90.0, 8.0)]):
        for ln in st.lines_snapshot:
            if ln.line_id in seen:
                assert np.linalg.norm(ln.center_xy - seen[ln.line_id]) < 1e-9
            seen[ln.line_id] = ln.center_xy.copy()
    assert len(seen) > 5


def test_config_roundtrip_and_legacy_switch():
    calib = AndaCalibrationConfig()
    d = calib.to_dict()
    assert d["spatial_dev"]["heading_estimator"] == "gait_cycle"
    d["spatial_dev"]["heading_estimator"] = "legacy"
    assert calibration_from_dict(d).spatial_dev.heading_estimator == "legacy"
    # perfiles/sesiones antiguas sin la clave usan el estimador nuevo por defecto
    d["spatial_dev"].pop("heading_estimator")
    assert calibration_from_dict(d).spatial_dev.heading_estimator == "gait_cycle"


def test_live_estimator_toggle_is_independent_of_heading_mode_and_logged():
    core = _core("gait_cycle")
    seen = {}

    def toggle(t):
        seen["mode_before"] = core.cfg.heading_mode
        seen["r_before"] = _realigns(core)
        assert core.toggle_heading_estimator(t) == "legacy"
        assert core.cfg.heading_mode == seen["mode_before"]  # el modo estable/hibrido no cambia
        assert core.motion_filter.heading_estimator_mode == "legacy"

    out = _walk(core, [(0.0, 26.0)], at=[(7.0, toggle)])
    assert out[5][1].heading_estimator == "gait_cycle" and out[-1][1].heading_estimator == "legacy"
    assert [ev.detail for ev in core.events if ev.kind == "HEADING_ESTIMATOR"] == ["legacy"]
    # antes de conmutar el rumbo es estable; con legacy activo reaparece el vaiven del estimador original
    dev = lambda a, b: max(abs(st.move_heading_deg) for t, st in out if a <= t < b and st.move_heading_deg is not None)
    assert dev(5.5, 7.0) < 8.0
    assert dev(12.0, 27.0) > 20.0
    assert core.toggle_heading_estimator(99.0) == "gait_cycle"
    assert core.set_heading_estimator("legacy", 99.1) == "legacy"


def test_toggle_back_and_forth_matches_pure_estimators():
    # Un nucleo que arranca en gait_cycle y se conmuta a legacy debe comportarse como uno legacy puro
    # (tras vaciar el historial del estimador entrante).
    pure = _core("legacy")
    _walk(pure, [(0.0, 20.0)])
    switched = _core("gait_cycle")
    switched.set_heading_estimator("legacy", 0.0)
    _walk(switched, [(0.0, 20.0)])
    assert _realigns(switched) == _realigns(pure)


def test_dashboard_shows_active_estimator_and_viewer_key_exists():
    import cv2  # noqa: F401
    from anda_ar_v03.dev_dashboard import compose_v034_dashboard
    from anda_ar_v03.dev_viewer_node import V034_KEYBINDINGS

    assert V034_KEYBINDINGS.get("e") == "toggle_heading_estimator"
    core = _core("gait_cycle")
    st_new = _walk(core, [(0.0, 1.0)])[-1][1]
    img_new = compose_v034_dashboard(core, st_new)
    core.toggle_heading_estimator(10.0)
    st_old = _walk(core, [(0.0, 0.5)])[-1][1]
    img_old = compose_v034_dashboard(core, st_old)
    assert st_new.heading_estimator == "gait_cycle" and st_old.heading_estimator == "legacy"
    assert img_new.shape == img_old.shape == (820, 1280, 3)
    assert (img_new != img_old).any()

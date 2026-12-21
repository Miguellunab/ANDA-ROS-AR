"""Mejora experimental ``centrado``: las filas siguen de lado a la persona, sin seguir el balanceo del paso."""
import math

import numpy as np
import pytest

from anda_ar_v03.calibration import AndaCalibrationConfig, calibration_from_dict
from anda_ar_v03.lab_run import MEJORAS, MEJORAS_POR_DEFECTO
from anda_ar_v03.spatial_core import SpatialFloorCore, SpatialTrack

DT = 1.0 / 30.0


def _core(on):
    core = SpatialFloorCore(AndaCalibrationConfig())
    core.cfg.lane_recenter_enabled = on
    core.z_floor_m = 0.0
    core.track = SpatialTrack.create(1, np.zeros(2), np.array([1.0, 0.0]))
    return core


def _walk(core, lateral, seconds, v=0.5):
    """Camina hacia +x; ``lateral(t)`` es el desvío hacia la derecha. Devuelve desvío y salto lateral máximo de las filas cercanas."""
    off, jump, last = [], 0.0, {}
    for i in range(int(seconds / DT)):
        t = i * DT
        core._update_track_rows(np.array([v * t, -lateral(t)]), t, DT)
        for ln in core.track.lines_by_row.values():
            s, u = core.track.world_to_local(ln.center_xy)
            if 0.15 < s - v * t < 0.8:
                off.append((t, u - lateral(t)))
                jump = max(jump, abs(u - last.get(ln.line_id, u)))
            last[ln.line_id] = u
    return off, jump


def test_andando_en_diagonal_las_lineas_cercanas_siguen_a_la_persona():
    diagonal = lambda t: 0.5 * t * math.tan(math.radians(12.0))
    antes, _ = _walk(_core(False), diagonal, 6.0)
    ahora, jump = _walk(_core(True), diagonal, 6.0)
    assert max(abs(u) for _, u in antes) > 0.30          # así era: P01, 18-dic 12:16, hasta 43 cm
    assert max(abs(u) for _, u in ahora) < 0.13
    assert jump <= 0.2 * DT + 1e-6                        # cerca se deslizan, no saltan


def test_el_balanceo_del_paso_no_las_mueve():
    _, jump = _walk(_core(True), lambda t: 0.04 * math.sin(2 * math.pi * t / 2.4), 8.0)
    assert jump == 0.0


def test_no_cambia_separacion_ni_rumbo():
    core = _core(True)
    _walk(core, lambda t: 0.12 * t, 5.0)
    rows = sorted(core.track.lines_by_row.items())
    s = [core.track.world_to_local(ln.center_xy)[0] for _, ln in rows]
    assert np.allclose(np.diff(s), core.cfg.step_spacing_m * np.diff([k for k, _ in rows]))
    assert all(np.allclose(ln.normal_xy, [1.0, 0.0]) for _, ln in rows)


def test_apagada_por_defecto_y_se_guarda_en_la_configuracion():
    assert "centrado" in MEJORAS and "centrado" not in MEJORAS_POR_DEFECTO
    cfg = AndaCalibrationConfig()
    assert cfg.spatial_dev.lane_recenter_enabled is False
    cfg.spatial_dev.lane_recenter_enabled = True
    cfg.spatial_dev.lane_recenter_near_mps = 0.17
    back = calibration_from_dict(cfg.to_dict()).spatial_dev
    assert back.lane_recenter_enabled is True and back.lane_recenter_near_mps == pytest.approx(0.17)

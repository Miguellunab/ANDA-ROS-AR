"""Mejora experimental ``giro``: la pista sigue antes los giros del cuerpo y no reacciona a un vistazo."""
import math
from types import SimpleNamespace

import numpy as np

from anda_ar_v03.calibration import SpatialDevConfig
from anda_ar_v03.lab_run import MEJORAS, MEJORAS_POR_DEFECTO
from anda_ar_v03.spatial_core import SpatialHeadingTracker

TRACK = np.array([1.0, 0.0])


def _run(yaw_at, pos_at, t_end, enabled=True, **over):
    """Primer instante en que la pista se reorienta y hacia dónde; None si no ocurre."""
    cfg = SpatialDevConfig(heading_mode="move_aligned")
    for field, values in MEJORAS["giro"].items():
        setattr(cfg, field, over.get(field, values[int(enabled)]))
    tr = SpatialHeadingTracker(cfg)
    still = SimpleNamespace(is_walking=False, is_handling=False, is_paused=True, v_comp_mps=0.0, move_dir_xy=None,
                            omega_yaw_rads=0.0, gyr_rms=0.0, pause_duration_s=0.0)
    for i in range(int(t_end * 60)):
        t = i / 60.0
        y = math.radians(yaw_at(t))
        new = tr.update(np.array(pos_at(t)), np.array([0.0, 0.0, math.sin(y / 2), math.cos(y / 2)]), TRACK, t, motion=still)
        if new is not None:
            return t, math.degrees(math.atan2(new[1], new[0]))
    return None


def _ramp(t, t0, t1, deg):
    return deg * min(1.0, max(0.0, (t - t0) / (t1 - t0)))


def test_media_vuelta_en_el_sitio_sin_esperar_la_pausa():
    hit = _run(lambda t: _ramp(t, 1.0, 2.0, 175.0), lambda t: (0.0, 0.0), 4.0)
    assert hit is not None and hit[0] < 2.4 and abs(hit[1]) > 150.0


def test_vistazo_parado_no_mueve_la_pista():
    assert _run(lambda t: _ramp(t, 1.0, 1.5, 80.0), lambda t: (0.0, 0.0), 5.0) is None


def test_vistazo_andando_recto_no_mueve_la_pista():
    assert _run(lambda t: _ramp(t, 1.0, 1.5, 70.0), lambda t: (0.6 * t, 0.0), 5.0) is None


def test_giro_andando_sigue_a_cabeza_y_avance():
    def pos(t):
        return (0.6 * min(t, 1.5), 0.6 * max(0.0, t - 1.5))

    hit = _run(lambda t: _ramp(t, 1.0, 1.6, 90.0), pos, 4.0)
    assert hit is not None and hit[0] < 2.3 and abs(hit[1] - 90.0) < 10.0


def test_giro_andando_no_queda_en_diagonal():
    """P01, 18-dic: con la cabeza aún girando a ~60°/s la pista saltaba a 45° y tardaba más de 1 s en llegar a 90°."""
    def pos(t):
        return (0.6 * min(t, 1.2), 0.6 * max(0.0, t - 1.2))

    def yaw(t):
        return _ramp(t, 1.0, 2.5, 90.0)

    antes, hit = _run(yaw, pos, 4.0, turn_lead_s=0.0), _run(yaw, pos, 4.0)
    assert antes is not None and antes[1] < 50.0          # así era: primer salto a media vuelta
    assert hit is not None and hit[0] <= antes[0] and 65.0 < hit[1] < 110.0


def _tracker_marcha(yaw_at, media_at, **over):
    """Andando: la media de zancada dice ``media_at(t)``. Devuelve todos los cambios de pista (t, rumbo)."""
    cfg = SpatialDevConfig(heading_mode="move_aligned", heading_estimator="gait_cycle")
    for field, value in {**{f: v[1] for f, v in MEJORAS["giro"].items()}, **over}.items():
        setattr(cfg, field, value)
    tr, track, pos, out = SpatialHeadingTracker(cfg), TRACK, np.zeros(2), []
    for i in range(int(5.0 * 60)):
        t = i / 60.0
        y, m = math.radians(yaw_at(t)), math.radians(media_at(t))
        walk = SimpleNamespace(is_walking=True, is_handling=False, is_paused=False, v_comp_mps=0.5, omega_yaw_rads=0.0, gyr_rms=0.3,
                               pause_duration_s=0.0, move_dir_xy=np.array([math.cos(m), math.sin(m)]), heading_sigma_deg=4.0,
                               heading_window_s=1.2, heading_fast_dir_xy=None, heading_fast_sigma_deg=None)
        # el avance real va entre la media y la cabeza
        g = math.radians(0.5 * (yaw_at(t) + media_at(t)))
        pos = pos + 0.5 / 60.0 * np.array([math.cos(g), math.sin(g)])
        new = tr.update(pos, np.array([0.0, 0.0, math.sin(y / 2), math.cos(y / 2)]), track, t, motion=walk)
        if new is not None:
            track = new / np.linalg.norm(new)
            tr.note_realigned(t)
            out.append((t, math.degrees(math.atan2(new[1], new[0]))))
    return out


def test_la_marcha_no_salta_en_diagonal_mientras_la_cabeza_gira():
    """P01, 18-dic 11:46: la media de zancada movía la pista a medio giro y la corrección llegaba 1,4-2,4 s después."""
    yaw, media = (lambda t: _ramp(t, 1.0, 2.6, 90.0)), (lambda t: _ramp(t, 1.0, 3.4, 90.0))
    solo_marcha = dict(turn_path_min_m=9.0, turn_body_deg=170.0)         # sin la vía rápida, que taparía el fallo
    antes, out = _tracker_marcha(yaw, media, turn_wait_max_s=0.0, **solo_marcha), _tracker_marcha(yaw, media, **solo_marcha)
    assert antes and antes[0][1] < 45.0                                  # así era: primer salto muy corto
    assert out and out[0][0] > antes[0][0] and out[0][1] > antes[0][1] + 5.0 and len(out) <= len(antes)
    tr = SpatialHeadingTracker(SpatialDevConfig(turn_fast_enabled=True, turn_wait_max_s=1.0))
    diag = np.array([math.cos(math.radians(40.0)), math.sin(math.radians(40.0))])
    tr.head_fwd_xy, tr.head_vs_track_deg = np.array([math.cos(math.radians(60.0)), math.sin(math.radians(60.0))]), 60.0
    tr._turn_rate, tr._turn_seen, tr._turn_path_dev = 60.0, (10.0, 1.0), 50.0
    assert tr._wait_turn(diag, TRACK, 10.0) is None                      # girando: espera
    tr._turn_rate, tr.head_vs_track_deg, tr.head_fwd_xy = 2.0, 90.0, np.array([0.0, 1.0])
    assert np.allclose(tr._wait_turn(diag, TRACK, 10.3), [0.0, 1.0])    # frenó: a donde quedó la cabeza


def test_la_espera_tiene_tope_y_no_sigue_un_vistazo():
    tr = SpatialHeadingTracker(SpatialDevConfig(turn_fast_enabled=True, turn_wait_max_s=0.5))
    d = np.array([math.cos(math.radians(30.0)), math.sin(math.radians(30.0))])
    tr.head_vs_track_deg, tr._turn_rate, tr._turn_seen, tr._turn_path_dev = 70.0, 60.0, (10.0, 1.0), None
    assert tr._wait_turn(d, TRACK, 10.0) is None and tr._wait_turn(d, TRACK, 10.3) is None
    assert np.allclose(tr._wait_turn(d, TRACK, 10.55), d)                # tope; sin avance hacia la cabeza, vale la marcha
    tr._turn_rate = -60.0                                                # la cabeza vuelve: no retiene
    assert np.allclose(tr._wait_turn(d, TRACK, 12.0), d)


def test_apagada_por_defecto():
    assert "giro" in MEJORAS and "giro" not in MEJORAS_POR_DEFECTO
    assert SpatialDevConfig().turn_fast_enabled is False
    assert _run(lambda t: _ramp(t, 1.0, 2.0, 175.0), lambda t: (0.0, 0.0), 4.0, enabled=False) is None

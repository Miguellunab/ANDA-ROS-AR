"""Geometría de ANDA LAB (15-dic): postura, rejilla oculta, aval de la cabeza, mirada corta, separación e interruptores."""

import argparse
import json
import math

import numpy as np
import pytest

from anda_ar_v03 import lab_run
from anda_ar_v03.calibration import AndaCalibrationConfig, calibration_from_dict, load_calibration_config
from anda_ar_v03.direct_runtime import DEFAULT_PROFILE
from anda_ar_v03.lab_run import MEJORAS, MEJORAS_POR_DEFECTO, LabRuntime, native_command, parse_mejoras
from anda_ar_v03.spatial_core import SpatialFloorCore, SpatialHeadingTracker

H = 1.62
F, U = 0.08, 0.19


class Person:
    """Ojos de una persona que inclina la cabeza: bajan y avanzan como un cuello real. Pose GL a 60 Hz."""

    def __init__(self, core, yaw=0.0):
        self.core, self.t, self.yaw, self.pitch, self.x, self.y = core, 50.0, yaw, 0.0, 0.0, 0.0
        self.drop = True

    def pose(self):
        p, a = math.radians(self.pitch), math.radians(self.yaw)
        z = -(F * math.sin(p) + U * (1 - math.cos(p))) if self.drop else 0.0
        cy, sy, cp, sp = math.cos(a / 2), math.sin(a / 2), math.cos(-p / 2), math.sin(-p / 2)
        # GL: x derecha, y arriba, z atrás; giro en Y (izquierda +) y luego cabeceo en X (abajo -)
        return [-self.y, z, -self.x, cy * cp, cy * sp, sy * cp, -sy * sp]

    def run(self, s, pitch=None, yaw=None, v=0.0, course=None):
        n = int(round(s * 60)); p0, y0 = self.pitch, self.yaw; out = []
        c = math.radians(self.yaw if course is None else course)
        for i in range(n):
            k = (i + 1) / n
            self.pitch = p0 if pitch is None else p0 + (pitch - p0) * k
            self.yaw = y0 if yaw is None else y0 + (yaw - y0) * k
            self.x += v / 60 * math.cos(c); self.y += v / 60 * math.sin(c); self.t += 1 / 60
            self.core.ingest_gl_pose(self.pose(), int(self.t * 1e9), 1, 0, self.t)
            if i % 2:
                out.append(self.core.step(self.t))
        return out


def make_core(**over):
    calib = load_calibration_config(DEFAULT_PROFILE)
    calib.gait.eye_height_m = H
    for k, v in over.items():
        assert hasattr(calib.spatial_dev, k)
        setattr(calib.spatial_dev, k, v)
    return SpatialFloorCore(calib, heading_mode="hybrid_preview", compute_rgb_visibility=False)


def test_por_defecto_todo_apagado_y_la_configuracion_se_conserva():
    cfg = AndaCalibrationConfig().spatial_dev
    for fields in MEJORAS.values():
        for name, (off, _on) in fields.items():
            assert getattr(cfg, name) == off
    calib = load_calibration_config(DEFAULT_PROFILE)
    for fields in MEJORAS.values():
        for name, (_off, on) in fields.items():
            setattr(calib.spatial_dev, name, on)
    back = calibration_from_dict(json.loads(json.dumps(calib.to_dict())))
    assert back.spatial_dev == calib.spatial_dev


@pytest.mark.parametrize("enabled, error_max, error_min", [(True, 0.02, 0.0), (False, 0.30, 0.10)])
def test_mirar_al_suelo_no_hunde_el_suelo(enabled, error_max, error_min):
    core = make_core(posture_comp_enabled=enabled)
    p = Person(core)
    p.run(1.0)
    p.run(0.6, pitch=70.0)
    st = p.run(40.0)[-1]
    true_height = H - F * math.sin(math.radians(70)) - U * (1 - math.cos(math.radians(70)))
    err = abs(st.current_height_above_floor_m - true_height)
    assert error_min <= err <= error_max


def test_calibrar_ya_inclinado_da_el_mismo_suelo_que_erguido():
    core = make_core(posture_comp_enabled=True)
    p = Person(core)
    p.pitch = 75.0
    st = p.run(1.0)[-1]
    assert st.z_floor_m == pytest.approx(-H, abs=0.01)


def shifts(core):
    return [e for e in core.drain_logged_events() if e.kind == "GRID_REPHASE"]


def test_la_rejilla_solo_se_recoloca_oculta_y_deja_la_primera_fila_junto_al_borde():
    core = make_core(posture_comp_enabled=True, gaze_rephase_enabled=True, display_height_px=1080)
    p = Person(core)
    p.run(2.0)
    p.run(0.4, pitch=58.0)
    st = p.run(1.0)[-1]
    assert len(shifts(core)) == 1 and st.quads_gl
    before = {r: ln.center_xy.copy() for r, ln in core.track.lines_by_row.items()}
    p.run(0.3, pitch=66.0)
    p.run(0.3, pitch=50.0)
    p.run(0.3, pitch=58.0)
    assert not shifts(core)                                          # con las líneas a la vista no se mueve nada
    for r, ln in core.track.lines_by_row.items():
        if r in before:
            assert np.allclose(ln.center_xy, before[r])
    p.run(0.3, pitch=20.0)
    p.run(0.3, pitch=58.0)
    assert not shifts(core)                                          # apartar la vista un momento tampoco


def test_la_espera_de_la_rejilla_tiene_tope():
    core = make_core(gaze_rephase_enabled=True, display_height_px=1080)
    p = Person(core)
    p.run(2.0)
    p.run(2.0, pitch=41.0)
    states = p.run(2.0, pitch=85.0)                                  # 22°/s: no llega a asentarse
    first = next(i for i, s in enumerate(states) if s.gaze_opacity > 0.5)
    assert first / 30.0 <= core.cfg.gaze_settle_max_s + 0.3


def realigns(core):
    return [e for e in core.drain_logged_events() if e.kind in ("TRACK_ANTICIPATED_GAZE", "TRACK_REALIGNED_TO_MOVE")]


def test_parado_un_vistazo_corto_no_mueve_la_pista_pero_un_giro_de_cuerpo_si():
    for small, expected in ((0.0, 1), (75.0, 0)):
        core = make_core(gaze_small_turn_deg=small)
        p = Person(core)
        p.run(0.5, pitch=60.0)
        p.run(2.0)
        realigns(core)
        p.run(0.2, yaw=40.0)
        p.run(0.9)
        p.run(0.2, yaw=0.0)
        assert len(realigns(core)) == expected
    p.run(0.6, yaw=120.0)
    p.run(0.9)
    assert len(realigns(core)) == 1


def quieto_core():
    core = make_core(gaze_small_turn_deg=50.0, gaze_body_turn_deg=75.0)
    p = Person(core)
    p.run(0.5, pitch=60.0)
    p.run(2.0)
    realigns(core)
    return core, p


def test_quieto_girar_solo_la_cabeza_no_reorienta_y_el_cuerpo_si():
    core, p = quieto_core()
    p.run(0.4, yaw=60.0)
    p.run(4.0)
    p.run(0.4, yaw=-60.0)
    p.run(4.0)
    p.run(0.4, yaw=0.0)
    assert realigns(core) == []
    p.run(0.6, yaw=110.0)
    p.run(1.2)
    assert len(realigns(core)) == 1


def test_quieto_el_giro_pendiente_se_aplica_al_primer_paso_hacia_ese_lado():
    core, p = quieto_core()
    p.run(0.4, yaw=60.0)
    p.run(2.0)
    assert realigns(core) == []
    p.run(0.6, v=0.5)
    ev = realigns(core)
    assert len(ev) == 1 and "pendiente" in ev[0].detail
    h = core.track.heading_xy
    assert abs(math.degrees(math.atan2(h[1], h[0])) - 60.0) < 5.0


def test_quieto_mirar_a_un_lado_y_seguir_recto_no_reorienta():
    core, p = quieto_core()
    p.run(0.4, yaw=60.0)
    p.run(2.0)
    p.run(0.3, yaw=0.0)
    p.run(3.0, v=0.6, course=0.0)
    assert realigns(core) == []


def heading_case(head_deg, support, seconds=0.5):
    """Evidencia de marcha a +35° de la pista con la cabeza a head_deg; devuelve el rumbo nuevo o None."""
    cfg = AndaCalibrationConfig().spatial_dev
    cfg.heading_head_support = support
    tr = SpatialHeadingTracker(cfg)
    a, h = math.radians(35.0), math.radians(head_deg)
    tr.head_fwd_xy = np.array([math.cos(h), math.sin(h)])
    tr._head_avg_xy = tr.head_fwd_xy
    for i in range(int(seconds * 30)):
        hit = tr._scale_check("fine", np.array([math.cos(a), math.sin(a)]), 5.0, np.array([1.0, 0.0]), 10 + i / 30, 1.0)
        if hit:
            return math.degrees(math.atan2(hit[0][1], hit[0][0]))
    return None


def test_la_marcha_que_se_aleja_de_la_cabeza_necesita_mas_evidencia():
    assert heading_case(0.0, False) == pytest.approx(35.0)
    assert heading_case(0.0, True) is None                           # vaivén: la cabeza sigue en la pista
    assert heading_case(35.0, True) == pytest.approx(35.0, abs=0.1)
    assert heading_case(-60.0, True, seconds=2.0) == pytest.approx(35.0)   # sostenida: manda la marcha


def test_la_cabeza_nunca_fija_el_rumbo():
    assert heading_case(90.0, True) == pytest.approx(35.0)           # avala el lado, pero el rumbo es el de la marcha


@pytest.fixture
def runtime(tmp_path):
    rt = LabRuntime(tmp_path, eye_height_m=H, mejoras=MEJORAS_POR_DEFECTO, step_spacing_m=0.33,
                    udp_rx_port=0, udp_tx_port=0, rgb_tcp_port=0, ctrl_udp_port=0, status_udp_port=0)
    yield rt
    rt.close()


def test_interruptores_en_marcha_y_separacion(runtime):
    core = runtime.spatial_core
    assert core.cfg.posture_comp_enabled and core.cfg.gaze_rephase_enabled and core.cfg.heading_head_support
    assert core.cfg.floor_vio_scale == 1.0 and core.cfg.step_spacing_m == 0.33
    p = Person(core)
    p.pitch = 70.0
    on = p.run(1.0)[-1].z_floor_m
    runtime.handle_control_dict({"cmd": "lab_mejora", "name": "postura", "on": False})
    off = p.run(0.2)[-1].z_floor_m
    assert on - off == pytest.approx(F * math.sin(math.radians(70)) + U * (1 - math.cos(math.radians(70))), abs=0.005)
    runtime.handle_control_dict({"cmd": "lab_mejora", "name": "postura", "on": True})
    assert p.run(0.2)[-1].z_floor_m == pytest.approx(on, abs=0.005)
    runtime.handle_control_dict({"cmd": "lab_mejora", "name": "no existe", "on": True})
    runtime.handle_control_dict({"cmd": "lab_spacing", "m": 0.36})
    assert core.cfg.step_spacing_m == 0.36
    rows = sorted(core.track.world_to_local(l.center_xy)[0] for l in (p.run(0.2), core.track.lines_by_row)[1].values())
    assert np.allclose(np.diff(rows), 0.36)


def test_opciones_de_arranque(tmp_path):
    assert parse_mejoras("ninguna") == [] and parse_mejoras("postura, rumbo") == ["postura", "rumbo"]
    with pytest.raises(argparse.ArgumentTypeError):
        parse_mejoras("posturas")
    args = argparse.Namespace(native="app", eye_height=H, cache_dir="", mock=False, tap="t", config="c",
                              render_predict_ms=30.0, smooth_rot_ms=0.0, eye_mm=[0.0, -20.0, 30.0])
    cmd = native_command(args, tmp_path)
    i = cmd.index("--lite-eye-mm")
    assert cmd[i + 1:i + 4] == ["0", "-20", "30"]
    args.eye_mm = None
    assert "--lite-eye-mm" not in native_command(args, tmp_path)
    assert lab_run.LINE_SPACING_M == 0.33 and lab_run.ORIGINAL_SPACING_M == 0.42


def test_con_la_pose_en_los_ojos_el_suelo_es_el_mismo(tmp_path):
    """Punto del motor 30 mm delante y 20 mm encima de los ojos: corregir ojo y postura a la vez no mueve el suelo."""
    down, back = 0.020, 0.030
    drop = lambda p: F * math.sin(p) + U * (1 - math.cos(p))
    rt = LabRuntime(tmp_path, eye_height_m=H, mejoras=["postura"], eye_mm=[0.0, -1e3 * down, 1e3 * back],
                    udp_rx_port=0, udp_tx_port=0, rgb_tcp_port=0, ctrl_udp_port=0, status_udp_port=0)
    try:
        core = rt.spatial_core
        for deg in (0.0, 40.0, 80.0):
            p = math.radians(deg)
            eye_z = -drop(p) + back * math.sin(p) - down * math.cos(p)
            quat = np.array([0.0, math.sin(p / 2), 0.0, math.cos(p / 2)])
            assert core._z_upright(np.array([0.0, 0.0, eye_z]), quat) == pytest.approx(-down, abs=1e-6)
    finally:
        rt.close()


# ---- vibración del altavoz (16-dic)
@pytest.mark.parametrize("filtro,cruda,lp,manipulando", [
    (False, 4500.0, 40.0, True),    # el fallo: el metrónomo parecía una mano en las gafas
    (True, 4500.0, 40.0, False),    # con el filtro, caminar con sonido es caminar
    (True, 4500.0, 600.0, True),    # una mano de verdad se sigue viendo, también con sonido
    (True, 4500.0, None, True),     # app nativa antigua, sin jerk_lp: como siempre
    (False, 100.0, 600.0, False),   # apagado, el dato nuevo no cambia nada
])
def test_vibracion_del_metronomo_no_es_manipular_las_gafas(filtro, cruda, lp, manipulando):
    core = make_core(vibration_filter_enabled=filtro)
    for i in range(30):
        core.ingest_imu_agg([0.0, 9.72, 0.0], 0.05, cruda, 33, i / 30, lp)
    m = core.motion_filter.update(np.zeros(2), np.array([0.0, 0.0, 0.0, 1.0]), np.array([1.0, 0.0]), 29 / 30)
    assert m.is_handling is manipulando


def test_vibracion_va_encendida_y_se_apaga_en_marcha(runtime):
    assert runtime.spatial_core.cfg.vibration_filter_enabled
    runtime.handle_control_dict({"cmd": "lab_mejora", "name": "vibracion", "on": False})
    assert not runtime.spatial_core.cfg.vibration_filter_enabled
    pkt = {"pose": [0, 0, 0, 1, 0, 0, 0], "mono_ns": 10**9, "gen": 1, "status": 0, "imu_agg": [0, 9.72, 0, 0.05, 4500.0, 33], "jerk_lp": 40.0}
    runtime.handle_control_dict({"cmd": "lab_mejora", "name": "vibracion", "on": True})
    runtime._optimized = False
    runtime.ingest_pose_packet(pkt, 1.0)   # el dato llega del paquete UDP al filtro de movimiento
    assert runtime.spatial_core.motion_filter._jerk_hist[-1][1] == pytest.approx(40.0 * 850.0 / 300.0)

"""Mejora experimental ``recuperacion``: menos espera con las líneas ocultas tras recuperar el seguimiento, sin quitar la guarda."""
from anda_ar_v03.calibration import SpatialDevConfig
from anda_ar_v03.lab_run import MEJORAS, MEJORAS_POR_DEFECTO
from anda_ar_v03.tracker_health import TrackerHealthConfig, TrackerHealthMonitor


def _espera(after, same, gen_despues=1, salto=False):
    """Segundos desde que vuelve la pose hasta que el monitor la da por sana (None si no ocurre en 3 s)."""
    m = TrackerHealthMonitor(TrackerHealthConfig(recover_after_s=after, recover_same_frame_s=same))
    for i in range(120):
        m.update(i / 60.0, (0.0, 0.0, 1.6), 1, False, 1.6)
    m.mark_lost(2.0)
    for i in range(30):
        m.mark_lost(2.0 + i / 60.0)
    t0 = 2.5
    for i in range(180):
        t = t0 + i / 60.0
        z = 1.6 + (0.3 if salto and i == 12 else 0.0)
        if m.update(t, (0.0, 0.0, z), gen_despues, False, 1.6).recovered:
            return t - t0
    return None


def test_por_defecto_espera_como_antes():
    assert abs(_espera(1.2, 1.2) - 1.2) < 0.05
    assert abs(_espera(1.2, 1.2, gen_despues=2) - 1.2) < 0.05


def test_mismo_marco_espera_menos():
    assert abs(_espera(0.9, 0.6) - 0.6) < 0.05


def test_marco_nuevo_espera_lo_del_marco_nuevo():
    assert abs(_espera(0.9, 0.6, gen_despues=2) - 0.9) < 0.05


def test_un_salto_sigue_bloqueando_la_recuperacion():
    antes = _espera(1.2, 1.2, salto=True)
    ahora = _espera(0.9, 0.6, salto=True)
    assert antes is not None and ahora is not None and ahora > 0.6 and ahora >= antes - 0.7


def test_apagada_por_defecto():
    assert "recuperacion" in MEJORAS and "recuperacion" not in MEJORAS_POR_DEFECTO
    d = SpatialDevConfig()
    assert d.health_recover_after_s == 1.2 == d.health_recover_same_frame_s

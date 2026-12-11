"""Tests de la fusion espacial UNO Q (sin hardware). Ejecutar con pytest desde el worktree."""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sf_estimators import Fusion, FusionParams, make  # noqa: E402
from sf_replay import replay  # noqa: E402
from sf_synthetic import make_run, truth_metrics  # noqa: E402

FLAG_RESET, FLAG_TJUMP = 1, 2


@pytest.fixture(scope="module")
def synth():
    run, tr = make_run(seed=1)
    res = {e: replay(run, make(e)) for e in ("raw", "fusion", "ema3")}
    return run, tr, {e: truth_metrics(run, r, tr, e) for e, r in res.items()}


def test_fusion_reduce_vibracion_y_saltos(synth):
    _, _, m = synth
    raw, fu = m["raw"]["marcha"], m["fusion"]["marcha"]
    assert fu["anchor_hf_px_rms"] < 0.8 * raw["anchor_hf_px_rms"]
    assert fu["frame_jump_px_max"] < 0.5 * raw["frame_jump_px_max"]
    assert fu["pos_err_mm_rms"] <= raw["pos_err_mm_rms"]


def test_fusion_no_retrasa_movimientos_reales(synth):
    """Un giro de 40 grados y un paso lateral de 0,3 m deben seguirse sin el retraso de un suavizado (EMA)."""
    _, _, m = synth
    for mov in ("giro40", "paso_lateral"):
        assert m["fusion"][mov]["pos_err_mm_max"] <= m["raw"][mov]["pos_err_mm_max"] + 5.0
        assert m["fusion"][mov]["pos_err_mm_max"] < 0.5 * m["ema3"][mov]["pos_err_mm_max"]


def _feed(f, t0, n, pos_fn, status=0, gen=1):
    out = None
    for k in range(n):
        t = t0 + k / 60.0
        for j in range(17):
            f.imu(t - (16 - j) * 1e-3, np.array([0.0, 0.0, 9.80665]), np.zeros(3))
        out = f.pose(t, pos_fn(t), np.array([1.0, 0, 0, 0]), status, gen)
    return out


def test_tracking_perdido_invalida_y_reinicia():
    f = Fusion(FusionParams())
    _feed(f, 0.0, 60, lambda t: np.zeros(3))
    o = f.pose(1.1, np.zeros(3), np.array([1.0, 0, 0, 0]), 2, 1)
    assert not o.valid  # sin seguimiento: nunca una pose fusionada valida (las gafas se ponen en negro)
    o = _feed(f, 1.2, 1, lambda t: np.array([0.5, 0, 0]))
    assert o.flags & FLAG_RESET and np.allclose(o.pos, [0.5, 0, 0])


def test_salto_grande_se_muestra_sin_ocultar():
    """Una correccion de Carina mayor que reset_gate_m se muestra entera en esa pose."""
    f = Fusion(FusionParams())
    _feed(f, 0.0, 60, lambda t: np.zeros(3))
    o = _feed(f, 1.0, 1, lambda t: np.array([0.0, 0.0, 0.40]))
    assert o.flags & FLAG_TJUMP and abs(o.pos[2] - 0.40) < 1e-6


def test_desviacion_acotada():
    """La fusion nunca se separa de Carina mas que max_dev_m."""
    p = FusionParams()
    f = Fusion(p)
    rng = np.random.default_rng(0)
    devs = []
    for k in range(600):
        t = k / 60.0
        for j in range(17):
            f.imu(t - (16 - j) * 1e-3, np.array([0.0, 0.0, 9.80665]) + rng.normal(0, 2.0, 3), np.zeros(3))
        c = np.array([0.0, 0.0, 0.1 * (k // 10 % 2)])
        o = f.pose(t, c, np.array([1.0, 0, 0, 0]), 0, 1)
        devs.append(np.linalg.norm(o.pos - c))
    assert max(devs) <= p.max_dev_m + 1e-9

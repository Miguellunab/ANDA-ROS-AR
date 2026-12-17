"""Pruebas del prototipo adaptativo (sin placa ni gafas).
  PYTHONPATH=<pydeps>:src/anda_ar_v03:research/anda_lab_adaptativo python3 -m pytest research/anda_lab_adaptativo -v
"""
from __future__ import annotations
import os, sys
from pathlib import Path
import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[1] / "src/anda_ar_v03")]
from adaptativo import AdaptativoLab  # noqa: E402
from cadencia_imu import ImuStepTracker  # noqa: E402
from reproductor import Planificador, pulsos, RATE  # noqa: E402

SES = Path("/Volumes/HumanDev/ANDA/Results/anda-lab-20261214/sesiones")
AUDIO = next((p for p in (Path(os.getenv("ANDA_AUDIO_PY", "/nonexistent")), Path.home() / "anda-oficina-audio/anda_audio.py",
              Path("/Volumes/HumanDev/ANDA/worktrees/agent-codex-audio-dp/ANDA-ROS-AR/tools/audio_dp24/anda_audio.py")) if p.is_file()), None)


def imu_marcha(spm, seg, t0=0.0, amp=1.5, fs=1000.0, ruido=0.15, seed=1):
    rng = np.random.default_rng(seed)
    t = t0 + np.arange(int(seg * fs)) / fs
    a = 9.8 + amp * np.sin(2 * np.pi * spm / 60.0 * t) + ruido * rng.standard_normal(len(t))
    return [(float(x), 0.0, 0.0, float(y)) for x, y in zip(t, a)]


def correr(lab, muestras, motor_ok=True):
    out = []
    for t, ax, ay, az in muestras:
        lab.set_tracking(motor_ok(t) if callable(motor_ok) else motor_ok)
        lab.push_imu(t, ax, ay, az)
        s = lab.tick(t)
        if s: out.append((t, s))
    return out


# ---------------------------------------------------------------- planificador
def test_planificador_rampa_y_limites():
    p = Planificador(50, rampa_bpm_s=6.0); p.fijar(200); assert p.objetivo == 140
    p.fijar(10); assert p.objetivo == 30
    p.fijar(float("nan")); assert p.objetivo == 30
    p = Planificador(50, 6.0); p.fijar(83)
    previos, bpms = 50.0, []
    for _ in range(30):
        n = p.siguiente(); bpms.append(p.bpm)
        assert abs(p.bpm - previos) <= 6.0 * 60.0 / previos + 1e-9      # rampa por pulso
        previos = p.bpm
    assert bpms[-1] == pytest.approx(83.0)


def test_planificador_fase_continua():
    p = Planificador(97.3); total = sum(p.siguiente() for _ in range(200))
    assert total == pytest.approx(200 * 60 * RATE / 97.3, abs=1)         # sin deriva por redondeo


@pytest.mark.skipif(AUDIO is None, reason="falta anda_audio.py")
def test_flujo_sin_cortes_ni_clics_al_cambiar_bpm():
    os.environ["ANDA_AUDIO_PY"] = str(AUDIO)
    import reproductor
    audio = reproductor.cargar_audio()
    p = Planificador(50, 6.0); regs = []; ordenes = {5: 83.0, 20: 60.0}
    k = [0]
    def recibir():
        k[0] += 1
        if k[0] in ordenes: p.fijar(ordenes[k[0]])
    bloques = list(pulsos(p, audio, recibir=recibir, seconds=40, log=regs.append))
    assert max(r["bpm"] for r in regs) <= 83.0 + 1e-6 and min(r["bpm"] for r in regs) >= 50 - 1e-6
    import array
    pcm = array.array("i"); pcm.frombytes(b"".join(bloques))
    x = np.array(pcm, dtype=np.int64)[0::2] / float(audio.MAX)
    # cada pulso empieza y acaba en ~0 (envolvente), y el salto máximo entre muestras no supera el del propio timbre
    ref = np.array(array.array("i", audio.beat("madera", 0.68)), dtype=np.int64)[0::2] / float(audio.MAX)
    assert np.max(np.abs(np.diff(x))) <= np.max(np.abs(np.diff(ref))) * 1.001
    pos = np.cumsum([0] + [len(b) // audio.FRAME for b in bloques])
    for s in pos[1:-1]:
        assert abs(x[s]) < 1e-3 and abs(x[s - 1]) < 1e-3                  # frontera de pulso en silencio
    # el pulso nunca se corta: el periodo mínimo (≥ 140 BPM → 20571 muestras) supera la duración del timbre (10560)
    assert min(len(b) // audio.FRAME for b in bloques) > 10560


# ---------------------------------------------------------------- controlador
def test_marcha_sintetica_bloquea_y_respeta_limites():
    lab = AdaptativoLab(50.0)
    out = correr(lab, imu_marcha(100, 25))
    assert 90 <= lab.imu.snapshot().cadence_spm <= 110
    assert lab.ctrl.baseline_spm is not None
    base, cap = lab.ctrl.baseline_spm, lab.ctrl.cap_bpm
    assert cap == pytest.approx(base * 1.10, abs=0.2)
    assert max(s.bpm for _, s in out) <= cap + 0.05
    cambios = [(t, s.bpm) for (t, s), (_, p) in zip(out[1:], out) if s.bpm != p.bpm]
    for (t1, b1), (t0, b0) in zip(cambios[2:], cambios[1:]):
        assert abs(b1 - b0) <= 0.8 + 0.05 and t1 - t0 >= 2.5 - 0.05      # tras el bloqueo inicial


def test_quieto_sin_seguimiento_y_sin_imu():
    lab = AdaptativoLab(50.0)
    out = correr(lab, imu_marcha(100, 25), motor_ok=lambda t: t < 6.0)      # el motor pierde seguimiento a los 6 s
    tras = [s.bpm for t, s in out if t > 7.0]
    assert len(set(tras)) == 1                                              # BPM congelado
    assert all(s.motivo == "sin_seguimiento" for t, s in out if t > 7.0)
    lab2 = AdaptativoLab(50.0)
    out2 = correr(lab2, imu_marcha(100, 12)); b = out2[-1][1].bpm
    s = lab2.tick(out2[-1][0] + 2.0)                                        # el IMU calla 2 s
    assert s.bpm == b and s.motivo == "sin_imu"


def test_parado_no_dispara_nada():
    lab = AdaptativoLab(50.0)
    out = correr(lab, [(t, 0.0, 0.0, 9.8 + 0.02 * np.sin(40 * t)) for t in np.arange(0, 30, 0.001)])
    assert lab.imu.step_count == 0 and all(s.bpm == 50.0 for _, s in out)


def test_baja_cadencia_sigue_el_tope():
    lab = AdaptativoLab(50.0)
    out = correr(lab, imu_marcha(100, 20) + imu_marcha(70, 40, t0=20.0, seed=2))
    assert max(s.bpm for _, s in out) <= lab.ctrl.cfg.max_bpm
    cad = lab.imu.snapshot().cadence_spm
    assert cad is not None and cad < 80                                    # sigue la bajada


# ---------------------------------------------------------------- sesiones reales
@pytest.mark.skipif(not (SES / "2026-12-14_10-55-30_Miguel_04-Marcha-3m/sensores_1.bin").is_file(), reason="sin datos")
def test_replay_real_marcha_3m_y_controles_sin_pasos():
    from replay_sesion import replay
    r = replay(SES / "2026-12-14_10-55-30_Miguel_04-Marcha-3m")
    assert r["violaciones_tope"] == 0 and r["baseline_spm"] is not None
    assert r["tope_bpm"] <= r["baseline_spm"] * 1.10 + 0.1
    assert all(abs(b - a) <= 0.8 + 0.05 for _, a, b in r["cambios"][1:])
    for n in ("2026-12-14_10-40-54_Miguel_01-Estabilidad", "2026-12-14_10-47-20_Miguel_02-Rotacion-cabeza"):
        c = replay(SES / n)
        assert c["pasos_imu"] == 0 and c["bpm_final"] == 50.0

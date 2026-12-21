"""ANDA LAB: armado, ocultación y re-anclaje ante pérdidas, grabación/reproducción y derivación del motor."""

import io
import json
import math
import os
from pathlib import Path
import shutil
import struct
import subprocess
import threading

import numpy as np
import pytest

from anda_ar_v03.lab_record import pack, read_packets, record
from anda_ar_v03.lab_replay import expand, report
import argparse
import time

from anda_ar_v03 import lab_run
from anda_ar_v03.lab_run import ArmGate, BackgroundWriter, LabRuntime, native_command, _AsyncFile

ROOT = Path(__file__).resolve().parents[3]
H = 1.6


class Walk:
    """Imita a la app nativa: pose GL relativa al último re-anclaje, a 60 Hz, con la cabeza mirando al frente (-Z)."""

    def __init__(self, rt: LabRuntime) -> None:
        self.rt, self.t, self.gen = rt, 100.0, 1
        self.z, self.ref = 0.0, 0.0
        self.status = None
        self.sent = []
        rt._send_native_cmd = self._cmd

    def _cmd(self, payload):
        self.sent.append(payload)
        if payload.get("cmd") == "recenter":
            self.recenter()

    def recenter(self):
        self.gen, self.ref = self.gen + 1, self.z

    def run(self, seconds, speed=0.0, status=0, jump=0.0):
        """Devuelve los estados del núcleo (30 Hz)."""
        self.z += jump
        states = []
        for i in range(int(round(seconds * 60))):
            self.t += 1 / 60
            self.z += speed / 60
            # La cabeza nunca está del todo quieta: balanceo de ±0,4° en rumbo (sin él serían gafas apoyadas).
            half = math.radians(0.4 * math.sin(2 * math.pi * 0.4 * self.t)) / 2
            pose = [0.0, 0.0, -(self.z - self.ref), math.cos(half), 0.0, math.sin(half), 0.0]
            self.rt.ingest_pose_packet({"pose": pose, "mono_ns": int(self.t * 1e9), "gen": self.gen,
                                        "status": status}, self.t)
            if i % 2:
                states.append(self.rt.spatial_core.step(self.t))
        return states


@pytest.fixture
def rt(tmp_path):
    runtime = LabRuntime(tmp_path, arm_delay_s=3.0, eye_height_m=H, down_gaze_enabled=False,
                         udp_rx_port=0, ctrl_udp_port=0, udp_tx_port=9, status_udp_port=0)
    yield runtime
    runtime.close()


def _armed(rt):
    walk = Walk(rt)
    walk.run(1.0, speed=0.3)  # se ponen las gafas y se mueven
    before = walk.run(1.5)
    assert not any(s.quads_gl for s in before) and not rt.armed
    walk.run(4.0)
    assert rt.armed and walk.sent == [{"cmd": "recenter"}]
    return walk


def test_sin_lineas_hasta_estar_quieto_y_suelo_a_la_altura_de_los_ojos(rt):
    walk = _armed(rt)
    st = walk.run(0.5)[-1]
    assert st.quads_gl and st.z_floor_m == pytest.approx(-H, abs=0.02)


def _feed(gate, seconds, sway_deg, step_m=0.0, t0=0.0, pitch=68.0, force=False):
    """Cabeza mirando al suelo a 30 Hz; devuelve si la compuerta llegó a abrirse."""
    opened = False
    for i in range(int(seconds * 30)):
        t = t0 + i / 30
        ypr = (sway_deg * math.sin(2 * math.pi * 0.4 * t), pitch, 0.0)
        opened = gate.update(t, True, (i * step_m, 0.0, 0.0), ypr, force) or opened
    return opened


def test_cabeza_quieta_mirando_al_suelo_ancla_sin_gestos():
    # El fallo del 14-dic: quieto, sin girar 20° ni moverse 15 cm, no anclaba nunca.
    assert _feed(ArmGate(3.0), 10.0, sway_deg=0.4)


def test_gafas_apoyadas_en_una_mesa_no_anclan():
    gate = ArmGate(0.0)
    assert not _feed(gate, 30.0, sway_deg=0.04)
    assert "apoyadas" in gate.reason and gate.alive_deg < 0.1
    # moverlas y dejarlas en la mesa tampoco: manda el micro-movimiento de los últimos 6 s
    _feed(gate, 2.0, sway_deg=30.0, step_m=0.02, t0=30.0)
    assert not _feed(gate, 20.0, sway_deg=0.04, t0=40.0)


def test_caminando_no_ancla_y_recentrar_solo_exige_quietud():
    gate = ArmGate(0.0)
    assert not _feed(gate, 8.0, sway_deg=1.0, step_m=0.02)
    assert "en movimiento" in gate.reason
    assert _feed(ArmGate(60.0), 3.0, sway_deg=0.0, force=True)
    assert not gate.update(9.0, False, (0, 0, 0), (0, 0, 0), True) and "sin pose" in gate.reason


def test_el_diagnostico_dice_por_que_no_hay_lineas(rt, tmp_path):
    walk = Walk(rt)
    walk.run(2.0)
    assert rt.lines_reason.startswith("sin anclar")
    walk.run(6.0)
    assert rt.lines_reason == "líneas en pantalla"
    rt._lines_fp.flush()
    text = report(tmp_path)
    assert "Anclado: sí" in text and "sin anclar" in text


@pytest.mark.parametrize("lost_s,reanchor", [(0.2, False), (1.5, True)])
def test_perdida_oculta_y_recupera_sin_mover_el_suelo(rt, lost_s, reanchor):
    walk = _armed(rt)
    assert walk.run(3.0, speed=0.6)[-1].quads_gl
    lost = walk.run(lost_s, speed=0.6, status=1)
    assert lost and not any(s.quads_gl for s in lost[1:])
    if reanchor:  # la app nativa re-ancla tras >=0.35 s sin seguimiento
        walk.recenter()
    back = walk.run(4.0, speed=0.6)
    assert not back[0].quads_gl, "debe esperar a que la pose sea estable"
    final = back[-1]
    assert final.quads_gl and final.z_floor_m == pytest.approx(-H, abs=0.05)
    assert rt.losses >= 1
    # las líneas vuelven delante de la persona (-Z), no donde quedaron
    ahead = [-(np.mean(q[2::3]) - (-(walk.z - walk.ref))) for q in final.quads_gl]
    assert max(ahead) > 1.0 and min(ahead) > -0.5


def test_salto_sin_aviso_del_motor_oculta_las_lineas(rt):
    walk = _armed(rt)
    walk.run(2.0, speed=0.6)
    after = walk.run(0.3, speed=0.6, jump=0.6)
    assert not after[-1].quads_gl and after[-1].state_code == "TRACKING_LOST"


def _sensor_stream():
    img = np.tile(np.arange(64, dtype=np.uint8) * 3, (48, 1))
    body = struct.pack("<II", 64, 48) + img.tobytes() + img[:, ::-1].tobytes()
    imu = struct.pack("<6d", 0.1, 0.2, 0.3, 0.0, 0.0, 9.8)
    return pack(b"I", 1000, 2000, imu) + pack(b"F", 3000, 4000, body) + pack(b"I", 5000, 6000, imu), img


def test_grabar_y_reproducir_conserva_imu_y_tiempos(tmp_path):
    raw, img = _sensor_stream()
    stats = record(io.BytesIO(raw), str(tmp_path / "s.bin"), quality=95, stop_images_mb=0, stop_all_mb=0)
    assert stats == {"imu": 2, "frames": 1, "frames_skipped_disk": 0}
    out = io.BytesIO()
    assert expand(io.BytesIO((tmp_path / "s.bin").read_bytes()), out) == 1
    a, b = list(read_packets(io.BytesIO(raw))), list(read_packets(io.BytesIO(out.getvalue())))
    assert [p[:3] for p in a] == [p[:3] for p in b]
    assert a[0] == b[0] and a[2] == b[2] and len(a[1][3]) == len(b[1][3])
    assert np.abs(np.frombuffer(b[1][3], np.uint8, 64 * 48, 8).astype(int) - img.ravel()).mean() < 4


def test_con_poco_disco_se_conserva_la_imu(tmp_path):
    raw, _ = _sensor_stream()
    stats = record(io.BytesIO(raw), str(tmp_path / "s.bin"), stop_images_mb=1 << 40, stop_all_mb=0)
    assert stats == {"imu": 2, "frames": 0, "frames_skipped_disk": 1}


def test_informe_cuenta_perdidas(tmp_path):
    rows = [(1.0, 0), (2.0, 1), (3.0, 0), (3.5, 0), (4.0, 1)]
    (tmp_path / "motor.jsonl").write_text("ruido\n" + "".join(
        json.dumps({"k": "p", "t": int(t * 1e9), "valid": v, "e": 0}) + "\n" for t, v in rows))
    text = report(tmp_path)
    assert "Pérdidas del motor: 1, 1.0 s" in text


@pytest.mark.skipif(not (shutil.which("g++") or shutil.which("clang++")), reason="sin compilador")
def test_derivacion_no_altera_la_entrada_del_motor(tmp_path):
    tap_bin = tmp_path / "anda_tap"
    subprocess.run([shutil.which("g++") or "clang++", "-std=c++17", "-O1", "-pthread",
                    str(ROOT / "native/anda_lab_tap/anda_tap.cpp"), "-o", str(tap_bin)], check=True)
    engine = tmp_path / "engine.sh"
    engine.write_text(f"#!/bin/sh\necho \"$@\"\ncat > {tmp_path}/engine.in\n")
    engine.chmod(0o755)
    fifo = tmp_path / "tap.fifo"
    os.mkfifo(fifo)
    copied = bytearray()

    def reader():
        with open(fifo, "rb") as fp:
            copied.extend(fp.read())

    th = threading.Thread(target=reader, daemon=True)
    th.start()
    packet, _ = _sensor_stream()
    env = dict(os.environ, ANDA_LAB_ENGINE=str(engine), ANDA_LAB_TAP=str(fifo))
    proc = subprocess.Popen([str(tap_bin), "cfg.yaml", "backend=1"], env=env, stdin=subprocess.PIPE,
                            stdout=subprocess.PIPE)
    assert proc.stdout.readline() == b"cfg.yaml backend=1\n"
    import time
    time.sleep(0.3)  # el grabador ya está conectado
    for _ in range(50):
        proc.stdin.write(packet)
        proc.stdin.flush()
    time.sleep(0.5)
    proc.stdin.close()
    assert proc.wait(timeout=10) == 0
    th.join(timeout=5)
    assert (tmp_path / "engine.in").read_bytes() == packet * 50
    assert bytes(copied) == packet * 50


# ---- 15-dic: arranque rápido, E/S fuera del bucle, suavizado de giro y predicción del render


def _first_open(gate, sway_deg, seconds=20.0, pitch=68.0):
    for i in range(int(seconds * 30)):
        t = i / 30
        if gate.update(t, True, (0.0, 0.0, 0.0), (sway_deg * math.sin(2 * math.pi * 0.4 * t), pitch, 0.0)):
            return t
    return None


def test_quieto_con_las_gafas_puestas_ancla_unos_2_s_tras_la_primera_pose():
    # Antes: 12 s de espera fija (líneas a los 14,6 s en las 5 sesiones del 14-dic). Ahora solo las ventanas de
    # quietud y de gafas puestas, sobre la micro-oscilación real de la cabeza (mediana ~1° por segundo).
    t = _first_open(ArmGate(lab_run.ARM_DELAY_S), sway_deg=0.4)
    assert t is not None and 1.9 <= t <= 2.6


def test_en_la_mesa_sigue_sin_anclar_con_la_espera_corta():
    gate = ArmGate(lab_run.ARM_DELAY_S)
    assert _first_open(gate, sway_deg=0.04, seconds=30.0) is None
    assert "apoyadas" in gate.reason


def test_la_app_recibe_suavizado_de_giro_y_prediccion_del_render(tmp_path):
    args = argparse.Namespace(native="app", eye_height=1.62, cache_dir="", mock=False, tap="tap", config="cfg.yaml",
                              render_predict_ms=30.0, smooth_rot_ms=50.0)
    cmd = native_command(args, tmp_path)
    assert cmd[cmd.index("--render-predict-ms") + 1] == "30"
    assert cmd[cmd.index("--lite-arg") + 1] == "smooth_rot_ms=50"
    args.render_predict_ms, args.smooth_rot_ms = -1.0, 0.0  # como el 14-dic
    cmd = native_command(args, tmp_path)
    assert "--lite-arg" not in cmd and cmd[cmd.index("--render-predict-ms") + 1] == "-1"


class _SlowFile(io.StringIO):
    def write(self, text):
        time.sleep(0.3)  # la eMMC del UNO Q llegó a bloquear 0,2-0,6 s
        return super().write(text)

    def close(self):
        self.closed_value = self.getvalue()
        super().close()


def test_un_disco_lento_no_frena_el_bucle_y_no_se_pierde_nada():
    io_ = BackgroundWriter()
    slow = _SlowFile()
    fp = _AsyncFile(slow, io_)
    t0 = time.monotonic()
    for i in range(5):
        fp.write(f"{i}\n")
        fp.flush()
    assert time.monotonic() - t0 < 0.1
    fp.close()  # espera a que se escriba todo
    io_.close()
    assert slow.closed_value == "0\n1\n2\n3\n4\n"


def test_la_grabacion_del_nucleo_va_por_el_hilo_de_es(rt):
    rt.set_recording(False)
    rt._start_recording(rt.run_dir / "core_x")
    rec = rt._recorder
    assert all(isinstance(getattr(rec, n), _AsyncFile) for n in ("_poses_fp", "_events_fp", "_states_fp", "_frames_fp"))
    rec.write_event(1, "PRUEBA", {})
    rt._stop_recording()
    assert "PRUEBA" in (rt.run_dir / "core_x" / "events.jsonl").read_text()


def test_prediccion_se_reenvia_a_la_app(rt):
    sent = []
    rt._send_native_cmd = sent.append
    rt.handle_control_dict({"cmd": "predict", "ms": 40})
    assert sent == [{"cmd": "predict", "ms": 40.0}]

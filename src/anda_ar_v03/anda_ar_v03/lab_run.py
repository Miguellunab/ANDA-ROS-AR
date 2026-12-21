"""ANDA LAB: marcha con líneas sobre ANDA VIO Lite, con grabación y métricas. Un proceso supervisor en el UNO Q.

Arranca el núcleo de líneas (``DirectSpatialRuntime``, sin ROS 2), la app nativa (dueña de las gafas) y, mientras se
graba, ``lab_record``. Todo queda en una carpeta por sesión. La lógica de líneas, suelo y recuperación es la de v0.3.6;
aquí solo se añade:
  * armado: no hay líneas hasta que la persona está quieta y de pie; entonces se ancla suelo y rumbo;
  * grabación que se puede pausar y reanudar;
  * ``lines.jsonl`` (líneas y suelo), ``system.jsonl`` (CPU, temperatura, latencia, disco) y ``status.json``.
Órdenes en caliente por UDP 127.0.0.1:50054: ``{"cmd": "lab_rec", "on": bool}``, ``recenter``, ``mark_incident``.
"""

from __future__ import annotations

import argparse
import collections
import dataclasses
import json
import math
import os
from pathlib import Path
import queue
import signal
import subprocess
import sys
import threading
import time
from typing import Any, Deque, Dict, List, Optional, Sequence, Tuple

from anda_ar_v03.direct_runtime import DirectSpatialRuntime
from anda_ar_v03.lab_record import free_bytes

ARM_STILL_S = 2.0
ARM_MOVE_M = 0.05
ARM_TURN_DEG = 8.0
# Gafas puestas: una cabeza "quieta" nunca deja de girar un poco; unas gafas apoyadas sí. En cada bloque de
# ALIVE_BLOCK_S de los últimos ALIVE_BLOCKS la orientación debe variar al menos ALIVE_DEG. Medido el 14-dic con
# bloques de 1 s: en la mesa, máximo 0,09° (giróscopo sin su sesgo medio, 45 s); en la cabeza y quieto, mínimo 0,22°,
# p5 0,32° y mediana 1,05° (pose del VIO, 55 bloques de 5 sesiones). Umbral: media geométrica de ambos extremos.
ALIVE_DEG = 0.14
ALIVE_BLOCK_S = 1.0
ALIVE_BLOCKS = 2
# Espera desde la primera pose válida. Con 12 s (hasta el 14-dic) las líneas salían a los 14,6 s en las 5 sesiones;
# en esos 12 s ni la inclinación (R·a frente a la vertical) ni la altura cambiaron más de lo que ya marcaban en el
# primer segundo (altura ≤2 cm). La espera solo cubre ya las ventanas de quietud y de gafas puestas (2 s).
ARM_DELAY_S = 2.0
MIN_FREE_MB = 180
# Vibración: el motor corrige la orientación de golpe en cada actualización visual (10 Hz). Repartida en 50 ms, en
# reproducción de las 5 sesiones del 14-dic el salto bajó de 1,4-2,0' a 0,2-0,4' de mediana (p95 de 4-11' a 0,5-1,2';
# 1 píxel ~1,4'), con 0,5-0,8' de desviación mediana frente a la pose sin repartir. Con 100 ms la desviación se duplica.
SMOOTH_ROT_MS = 50.0
# Anclaje al girar: del instante de dibujar a la luz en el centro de la pantalla van ~17 ms hasta el vsync más ~8 ms
# de barrido, más el retardo propio de las gafas (sin medir). Antes la pose llegaba al render con 0-17 ms de edad
# (hilo de 60,7 Hz frente a pantalla de 59,7 Hz) y solo se predecían ~16 ms. Se ajusta en las gafas (anda-lab prediccion).
RENDER_PREDICT_MS = 30.0

# Separación entre líneas (m). Con 0,42 m y el suelo dibujado demasiado hondo, el 14-dic se veían a 35-39 cm; con el suelo
# corregido, 0,42 se vería a 39-42 cm. 0,33 se ve a 31-33 cm: un paso corto, algo más juntas que ese día.
LINE_SPACING_M = 0.33
ORIGINAL_SPACING_M = 0.42
# Mejoras de geometría del 15-dic, cada una con su interruptor. Sin ninguna y a 0,42 m las líneas son las de d2ee535.
MEJORAS: Dict[str, Dict[str, Tuple[Any, Any]]] = {  # campo de spatial_dev: (apagada, encendida)
    "postura": {"posture_comp_enabled": (False, True)},
    "rejilla": {"gaze_rephase_enabled": (False, True), "display_height_px": (1200, 1080)},
    "rumbo": {"heading_head_support": (False, True)},
    "mirada": {"gaze_small_turn_deg": (0.0, 50.0)},
    "quieto": {"gaze_body_turn_deg": (0.0, 75.0)},
    "firme": {"heading_confirm_s": (0.25, 0.6)},
    "giro": {"turn_fast_enabled": (False, True), "turn_lead_s": (0.0, 0.5), "turn_settle_omega_rads": (0.35, 0.6), "turn_settle_hold_s": (0.25, 0.15), "turn_wait_max_s": (0.0, 0.6)},   # 18-dic, experimental: la pista sigue antes los giros del cuerpo
    "centrado": {"lane_recenter_enabled": (False, True)},   # 18-dic, experimental: las líneas se recentran de lado con la persona
    "recuperacion": {"health_recover_after_s": (1.2, 0.9), "health_recover_same_frame_s": (1.2, 0.6)},   # 18-dic, experimental: menos espera con líneas ocultas tras recuperar el seguimiento
    "escala": {"floor_vio_scale": (1.0, 0.967)},
    "vibracion": {"vibration_filter_enabled": (False, True)},   # 16-dic: el metrónomo no cuenta como tocar las gafas
}
MEJORAS_POR_DEFECTO = ("postura", "rejilla", "rumbo", "mirada", "vibracion")


def parse_mejoras(text: str) -> List[str]:
    names = [] if text.strip() in ("", "ninguna") else [n.strip() for n in text.split(",") if n.strip()]
    bad = [n for n in names if n not in MEJORAS]
    if bad:
        raise argparse.ArgumentTypeError(f"mejora desconocida: {', '.join(bad)} (hay: {', '.join(MEJORAS)}, ninguna)")
    return names


def _quat(ypr_deg: Tuple[float, float, float]) -> Tuple[float, float, float, float]:
    cy, cp, cr = (math.cos(math.radians(a) / 2.0) for a in ypr_deg)
    sy, sp, sr = (math.sin(math.radians(a) / 2.0) for a in ypr_deg)
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)


def _angle_deg(a: Tuple[float, ...], b: Tuple[float, ...]) -> float:
    return math.degrees(2.0 * math.acos(min(1.0, abs(sum(x * y for x, y in zip(a, b))))))


class ArmGate:
    """Decide cuándo anclar: pasada la espera, las gafas están puestas (micro-movimiento) y llevan ARM_STILL_S quietas.

    ``reason`` dice qué falta y ``alive_deg`` el giro del bloque más quieto, para el diagnóstico.
    """

    def __init__(self, delay_s: float) -> None:
        self.delay_s = float(delay_s)
        self.first_valid: Optional[float] = None
        self.window: Deque[Tuple[float, Tuple[float, float, float], float, Tuple[float, ...]]] = collections.deque()
        self.reason = "sin pose válida del motor"
        self.alive_deg: Optional[float] = None

    def _alive(self, now: float) -> Optional[float]:
        if now - self.window[0][0] < ALIVE_BLOCKS * ALIVE_BLOCK_S - 0.1:
            return None
        blocks: List[List[Tuple[float, ...]]] = [[] for _ in range(ALIVE_BLOCKS)]
        for t, _, _, q in self.window:
            i = int((now - t) / ALIVE_BLOCK_S)
            if i < ALIVE_BLOCKS:
                blocks[i].append(q)
        return min(max(_angle_deg(q, b[0]) for q in b) if b else 0.0 for b in blocks)

    def update(self, now: float, valid: bool, pos: Tuple[float, float, float],
               ypr_deg: Tuple[float, float, float], force: bool = False) -> bool:
        """``force``: orden ``recentrar`` de quien acompaña; solo exige pose válida y quietud."""
        if not valid:
            self.window.clear()
            self.reason, self.alive_deg = "sin pose válida del motor", None
            return False
        if self.first_valid is None:
            self.first_valid = now
        yaw = ypr_deg[0]
        self.window.append((now, pos, yaw, _quat(ypr_deg)))
        while len(self.window) > 1 and now - self.window[1][0] >= max(ALIVE_BLOCKS * ALIVE_BLOCK_S, ARM_STILL_S):
            self.window.popleft()
        self.alive_deg = self._alive(now)
        recent = [s for s in self.window if now - s[0] <= ARM_STILL_S]
        _, p0, y0, _ = recent[0]
        moved_m = max(math.dist(s[1], p0) for s in recent)
        turned = max(abs((s[2] - y0 + 180.0) % 360.0 - 180.0) for s in recent)
        if moved_m > ARM_MOVE_M or turned > ARM_TURN_DEG:
            self.reason = f"en movimiento ({100 * moved_m:.0f} cm, {turned:.0f}° en 2 s): quédate quieto"
        elif now - recent[0][0] < ARM_STILL_S - 0.2:
            self.reason = "comprobando quietud"
        elif force:
            self.reason = "anclando"
            return True
        elif now - self.first_valid < self.delay_s:
            self.reason = f"espera inicial ({self.delay_s - (now - self.first_valid):.0f} s)"
        elif self.alive_deg is None:
            self.reason = "comprobando que las gafas estén puestas"
        elif self.alive_deg < ALIVE_DEG:
            self.reason = f"las gafas parecen apoyadas (giro {self.alive_deg:.2f}° < {ALIVE_DEG}°)"
        else:
            self.reason = "anclando"
            return True
        return False


class BackgroundWriter:
    """Escrituras a disco en un hilo aparte, en orden. El 14-dic la eMMC del UNO Q bloqueó escrituras 0,2-0,6 s (a la
    vez en la app y en este núcleo): con las escrituras en el bucle, las líneas dejaban de calcularse mientras tanto."""

    def __init__(self) -> None:
        self._q: "queue.SimpleQueue[Any]" = queue.SimpleQueue()
        self._thread = threading.Thread(target=self._run, name="anda-lab-io", daemon=True)
        self._thread.start()

    def _run(self) -> None:
        while True:
            job = self._q.get()
            if job is None:
                return
            try:
                job()
            except (OSError, ValueError):
                pass

    def post(self, job: Any) -> None:
        if self._thread.is_alive():
            self._q.put(job)
        else:
            job()

    def drain(self) -> None:
        """Espera a que se escriba todo lo encolado."""
        done = threading.Event()
        self.post(done.set)
        done.wait(timeout=10.0)

    def close(self) -> None:
        if self._thread.is_alive():
            self._q.put(None)
            self._thread.join(timeout=10.0)


class _AsyncFile:
    """Envuelve un archivo de texto: write/flush van al hilo de E/S; close espera a que se haya escrito todo."""

    def __init__(self, fp: Any, io: BackgroundWriter) -> None:
        self._fp, self._io = fp, io

    def write(self, text: str) -> int:
        self._io.post(lambda: self._fp.write(text))
        return len(text)

    def flush(self) -> None:
        self._io.post(self._fp.flush)

    def close(self) -> None:
        self._io.post(self._fp.close)
        self._io.drain()


class LabRuntime(DirectSpatialRuntime):
    def __init__(self, run_dir: Path, arm_delay_s: float = ARM_DELAY_S, mejoras: Sequence[str] = (),
                 eye_mm: Optional[Sequence[float]] = None, **kwargs: Any) -> None:
        kwargs.setdefault("performance", "optimized")  # sin vídeo del visor ni proyección con líneas ocultas
        kwargs.setdefault("web_port", 0)
        super().__init__(**kwargs)
        if eye_mm:
            # La caída de la postura se midió en el punto que sigue el motor (centro de las cámaras). Con la pose ya en
            # los ojos, lo que aporta el brazo cámara-ojos al inclinar la cabeza deja de ser caída.
            cfg = self.spatial_core.cfg
            cfg.posture_f_m -= eye_mm[2] * 1e-3
            cfg.posture_u_m += eye_mm[1] * 1e-3
        self.mejoras = {name: False for name in MEJORAS}
        for name in mejoras:
            self.set_mejora(name, True)
        self.run_dir = Path(run_dir)
        self.run_dir.mkdir(parents=True, exist_ok=True)
        self.tap_path = str(self.run_dir / "tap.fifo")
        self.armed = False
        self.losses = 0
        self._gate = ArmGate(arm_delay_s)
        self._arm_gen: Optional[int] = None
        self._arm_sent_s = 0.0
        self._was_lost = False
        self._force_arm = False
        self.lines_reason = "sin anclar"
        self.pitch_down_deg: Optional[float] = None
        self._logged: Tuple[str, float] = ("", -1e9)
        self._last_lines: Any = None
        self._io = BackgroundWriter()
        self._metrics_posted_s = -1e9
        self._lines_fp = _AsyncFile((self.run_dir / "lines.jsonl").open("w", encoding="utf-8"), self._io)
        self._recorder_proc: Optional[subprocess.Popen] = None
        self._segment = 0
        self._core_step = self.spatial_core.step
        self.spatial_core.step = self._lab_step  # type: ignore[method-assign]

    # ---- líneas
    def _lab_step(self, now_s: float, pose_stale_timeout_s: float = 0.45):
        st = self._core_step(now_s, pose_stale_timeout_s=pose_stale_timeout_s)
        lost = st.state_code == "TRACKING_LOST"
        self.pitch_down_deg = None if lost else round(float(st.ypr_deg[1]), 1)
        if not self.armed:
            if self._arm_gen is None:
                if self._gate.update(now_s, not lost and st.pose_status == 0, st.pos_ros, st.ypr_deg, self._force_arm):
                    self._arm_gen, self._arm_sent_s = st.recenter_gen, now_s
                    self._send_native_cmd({"cmd": "recenter"})
                    self._record_event("LAB_ARM_REQUEST")
            elif st.recenter_gen != self._arm_gen and not lost:
                self.armed = True
                self._record_event("LAB_ARMED", {"z_floor_m": st.z_floor_m, "eye_height_m": st.eye_height_m})
                self._io.post(lambda: print("ANDA LAB: suelo y rumbo anclados", flush=True))
            elif now_s - self._arm_sent_s > 2.0:
                self._arm_gen = None
        if self.armed:
            if lost and not self._was_lost:
                self.losses += 1
            self._was_lost = lost
        else:
            st = dataclasses.replace(st, quads_gl=[], grid_lines_gl=[], lines_snapshot=[], glasses_visible_lines=0)
        self.lines_reason = self._why_lines(st)
        self._report(now_s)
        self._log_lines(st, now_s)
        return st

    def _why_lines(self, st: Any) -> str:
        """Por qué hay o no líneas en las gafas, en una frase."""
        if not self.armed:
            return f"sin anclar: {self._gate.reason}"
        if st.state_code == "TRACKING_LOST":
            return f"sin seguimiento: {st.visibility_reason}"
        if st.quads_gl:
            return "líneas en pantalla"
        cfg = self.spatial_core.cfg
        if cfg.down_gaze_enabled and st.ypr_deg[1] < cfg.down_gaze_enter_deg:
            return f"mirada {st.ypr_deg[1]:.0f}° abajo (se ven desde {cfg.down_gaze_enter_deg:.0f}°)"
        return f"ninguna línea en el campo de las gafas: {st.visibility_reason}"

    def _report(self, now_s: float) -> None:
        """A lab.log: cada cambio de tipo de motivo, como mucho uno por segundo."""
        kind = self.lines_reason.split("(")[0].rstrip("0123456789° ")
        if kind != self._logged[0] and now_s - self._logged[1] >= 1.0:
            self._logged = (kind, now_s)
            msg = f"ANDA LAB: {self.lines_reason}"
            self._io.post(lambda: print(msg, flush=True))  # lab.log es un archivo: fuera del bucle

    def _log_lines(self, st: Any, now_s: float) -> None:
        quads = [[round(float(v), 3) for v in q] for q in st.quads_gl]
        z = None if st.z_floor_m is None else round(float(st.z_floor_m), 3)
        key = (st.state_code, st.recenter_gen, z, quads, self.lines_reason.split("(")[0])
        if key == self._last_lines:
            return
        self._last_lines = key
        rec = {"mono_ns": int(now_s * 1e9), "state": st.state_code, "gen": st.recenter_gen, "z_floor_m": z,
               "h_above_floor_m": st.current_height_above_floor_m, "why": st.visibility_reason,
               "health": st.tracker_health, "lab": self.lines_reason, "pitch_down_deg": self.pitch_down_deg,
               "alive_deg": self._gate.alive_deg, "quads": quads}
        self._lines_fp.write(json.dumps(rec, separators=(",", ":")) + "\n")

    # ---- E/S fuera del bucle
    def _start_recording(self, target_dir: Optional[Path] = None) -> Path:
        out = super()._start_recording(target_dir)
        with self._recorder_lock:
            rec = self._recorder
            if rec is not None and not isinstance(rec._poses_fp, _AsyncFile):
                if rec._states_fp is None:
                    rec._states_fp = (rec.root / "states.jsonl").open("w", encoding="utf-8")
                for name in ("_poses_fp", "_frames_fp", "_events_fp", "_states_fp"):
                    setattr(rec, name, _AsyncFile(getattr(rec, name), self._io))
        return out

    def _maybe_write_core_metrics(self, now_s: float, st: Any) -> None:
        """core_metrics.json (renombrado atómico) desde el hilo de E/S, como mucho una vez por segundo."""
        if not self._core_metrics_path or now_s - self._metrics_posted_s < 1.0:
            return
        self._metrics_posted_s = now_s
        base = super()._maybe_write_core_metrics
        self._io.post(lambda: base(now_s, st))

    # ---- grabación
    @property
    def recording(self) -> bool:
        return self._recorder_proc is not None

    def set_recording(self, on: bool) -> None:
        if on == self.recording:
            return
        if on:
            if free_bytes(str(self.run_dir)) < MIN_FREE_MB << 20:
                print(f"ANDA LAB: menos de {MIN_FREE_MB} MB libres; no se graba. Descarga y borra sesiones.", flush=True)
                return
            self._segment += 1
            if not os.path.exists(self.tap_path):
                os.mkfifo(self.tap_path, 0o600)
            self._start_recording(self.run_dir / f"core_{self._segment}")
            self._recorder_proc = subprocess.Popen(
                ["nice", "-n", "10", sys.executable, "-m", "anda_ar_v03.lab_record", self.tap_path,
                 str(self.run_dir / f"sensores_{self._segment}.bin")],
                stdout=(self.run_dir / "grabador.log").open("a"), stderr=subprocess.STDOUT)
        else:
            proc, self._recorder_proc = self._recorder_proc, None
            proc.terminate()
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
            self._stop_recording()

    def handle_control_dict(self, data: Dict[str, Any]) -> None:
        cmd = str(data.get("cmd", "")).lower()
        if cmd == "lab_rec":
            self.set_recording(bool(data.get("on")))
            return
        if cmd == "recenter" and not self.armed:
            self._force_arm = True
            self._record_event("LAB_ARM_FORCED")
            return
        if cmd == "mark_incident" and not self.recording:
            self._record_event("USER_INCIDENT_MARK")
            return
        if cmd == "predict":  # horizonte de predicción del render de la app (ms), para ajustarlo caminando
            ms = float(data.get("ms", RENDER_PREDICT_MS))
            self._send_native_cmd({"cmd": "predict", "ms": ms})
            self._record_event("LAB_PREDICT_MS", {"ms": ms})
            print(f"ANDA LAB: predicción del render {ms:.0f} ms", flush=True)
            return
        if cmd == "lab_mejora":
            name, on = str(data.get("name", "")), bool(data.get("on"))
            if name in MEJORAS:
                self.set_mejora(name, on)
                self._record_params_snapshot("lab_mejora")
                self._record_event("LAB_MEJORA", {"name": name, "on": on})
                print(f"ANDA LAB: {name} {'activada' if on else 'desactivada'}", flush=True)
            return
        if cmd == "lab_spacing":
            with self._lock:
                m = self.spatial_core.set_line_spacing(float(data.get("m", LINE_SPACING_M)), time.monotonic())
            self._record_params_snapshot("lab_spacing")
            self._record_event("LAB_SPACING", {"m": m})
            print(f"ANDA LAB: separación {100 * m:.0f} cm", flush=True)
            return
        super().handle_control_dict(data)

    def set_mejora(self, name: str, on: bool) -> None:
        with self._lock:
            core = self.spatial_core
            before = core.upright_offset_m()
            for field, values in MEJORAS[name].items():
                setattr(core.cfg, field, values[int(on)])
            core.rebase_floor(before)
            self.mejoras[name] = on

    def close(self) -> None:
        self.set_recording(False)
        super().close()
        self._lines_fp.close()
        self._io.close()
        if os.path.exists(self.tap_path):
            os.unlink(self.tap_path)


class Metrics(threading.Thread):
    """Una muestra por segundo: CPU por proceso (100 = un núcleo), temperatura, frecuencia, memoria, disco y latencias."""

    # El motor corre con su propio cargador: el nombre del proceso es el del cargador.
    NAMES = {"anda_ar_linux": "app", "anda_engine": "motor", "ld-linux-aarch6": "motor", "anda_tap": "tap"}

    def __init__(self, rt: LabRuntime, native: subprocess.Popen) -> None:
        super().__init__(name="anda-lab-metrics", daemon=True)
        self.rt, self.native = rt, native
        self.stop_evt = threading.Event()
        self.prev: Dict[int, int] = {}
        self.tick = os.sysconf("SC_CLK_TCK") if hasattr(os, "sysconf") else 100

    def _processes(self) -> List[Tuple[int, str, int]]:
        out = []
        recorder = self.rt._recorder_proc.pid if self.rt._recorder_proc else None
        for d in Path("/proc").glob("[0-9]*"):
            try:
                pid = int(d.name)
                raw = (d / "stat").read_text()
                comm = raw[raw.index("(") + 1:raw.rindex(")")]
                f = raw[raw.rindex(")") + 2:].split()
                name = "nucleo" if pid == os.getpid() else "grabador" if pid == recorder else self.NAMES.get(comm)
                if name:
                    out.append((pid, name, int(f[11]) + int(f[12])))
            except (OSError, ValueError):
                continue
        return out

    def sample(self, dt: float) -> Dict[str, Any]:
        cpu: Dict[str, float] = {}
        seen = {}
        for pid, name, ticks in self._processes():
            seen[pid] = ticks
            if pid in self.prev:
                cpu[name] = round(cpu.get(name, 0.0) + 100.0 * (ticks - self.prev[pid]) / self.tick / dt, 1)
        self.prev = seen
        temps = []
        for z in Path("/sys/class/thermal").glob("thermal_zone*/temp"):
            try:
                temps.append(int(z.read_text()) / 1000.0)
            except (OSError, ValueError):
                pass
        rec: Dict[str, Any] = {"mono_ns": time.monotonic_ns(), "cpu": cpu, "temp_c": max(temps, default=None),
                               "free_mb": free_bytes(str(self.rt.run_dir)) >> 20}
        try:
            rec["mhz"] = int(Path("/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq").read_text()) // 1000
            mem = Path("/proc/meminfo").read_text().split("MemAvailable:")[1].split()[0]
            rec["mem_free_mb"] = int(mem) // 1024
        except (OSError, IndexError, ValueError):
            pass
        for key, name in (("native", "native_stats.json"), ("core", "core_metrics.json")):
            try:
                rec[key] = json.loads((self.rt.run_dir / name).read_text())
            except (OSError, ValueError):
                pass
        return rec

    def run(self) -> None:
        last = time.monotonic()
        with (self.rt.run_dir / "system.jsonl").open("w", encoding="utf-8") as fp:
            while not self.stop_evt.wait(1.0):
                now = time.monotonic()
                rec = self.sample(max(1e-3, now - last))
                last = now
                fp.write(json.dumps(rec, separators=(",", ":")) + "\n")
                fp.flush()
                st = self.rt._last_status
                status = {"ts": time.time(), "armed": self.rt.armed,
                          "mejoras": [n for n, on in self.rt.mejoras.items() if on],
                          "separacion_m": self.rt.spatial_core.cfg.step_spacing_m, "recording": self.rt.recording,
                          "state": st.state_code if st else None, "why": st.visibility_reason if st else None,
                          "lines": self.rt.lines_reason, "pitch_down_deg": self.rt.pitch_down_deg,
                          "losses": self.rt.losses, "temp_c": rec["temp_c"], "free_mb": rec["free_mb"], "cpu": rec["cpu"]}
                tmp = self.rt.run_dir / "status.json.tmp"
                tmp.write_text(json.dumps(status) + "\n", encoding="utf-8")
                tmp.replace(self.rt.run_dir / "status.json")
                if self.native.poll() is not None:
                    print(f"ANDA LAB: la app de las gafas terminó (rc={self.native.returncode})", flush=True)
                    self.rt._stop_evt.set()
                    break


def native_command(args: argparse.Namespace, run_dir: Path) -> List[str]:
    cmd = [args.native, "--eye-height", str(args.eye_height), "--cache-dir", args.cache_dir or str(run_dir / "cache"),
           "--log-file", str(run_dir / "app.log"), "--stats-file", str(run_dir / "native_stats.json")]
    if args.mock:
        return cmd + ["--mock", "--headless"]
    cmd += ["--pose-source", "lite", "--lite-engine", args.tap, "--lite-config", args.config,
            "--lite-tuned", "--lite-batch5", "--lite-log", str(run_dir / "motor.jsonl"),
            "--render-predict-ms", f"{args.render_predict_ms:g}"]
    if getattr(args, "eye_mm", None):
        cmd += ["--lite-eye-mm", *(f"{v:g}" for v in args.eye_mm)]
    if args.smooth_rot_ms > 0:
        cmd += ["--lite-arg", f"smooth_rot_ms={args.smooth_rot_ms:g}"]
    return cmd


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="ANDA LAB")
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--native", required=True)
    ap.add_argument("--tap", default="")
    ap.add_argument("--engine", default="")
    ap.add_argument("--config", default="", help="estimator_config.yaml de la unidad")
    ap.add_argument("--cache-dir", default="")
    ap.add_argument("--eye-height", type=float, required=True, help="Altura real de los ojos de pie (m)")
    ap.add_argument("--always-lines", action="store_true", help="Líneas sin necesidad de mirar abajo")
    ap.add_argument("--no-record", action="store_true")
    ap.add_argument("--arm-delay", type=float, default=ARM_DELAY_S, help="Espera mínima desde la primera pose válida (s)")
    ap.add_argument("--mejoras", type=parse_mejoras, default=list(MEJORAS_POR_DEFECTO),
                    help=f"Lista separada por comas ({', '.join(MEJORAS)}) o 'ninguna'")
    ap.add_argument("--spacing", type=float, default=LINE_SPACING_M, help="Separación entre líneas (m)")
    ap.add_argument("--eye-mm", type=float, nargs=3, default=None, metavar=("DER", "ARRIBA", "ATRAS"),
                    help="Posición de los ojos respecto al punto que sigue el motor (mm, ejes de la cabeza)")
    ap.add_argument("--mock", action="store_true", help="Sin gafas ni motor")
    ap.add_argument("--smooth-rot-ms", type=float, default=SMOOTH_ROT_MS,
                    help="Reparto de la corrección visual de giro del motor (ms); 0 = como antes del 14-dic")
    ap.add_argument("--render-predict-ms", type=float, default=RENDER_PREDICT_MS,
                    help="Pose tomada al dibujar y predicha estos ms; <0 = pose del hilo de 60 Hz, como antes")
    args = ap.parse_args(argv)
    if not 0.8 <= args.eye_height <= 2.2:
        ap.error("--eye-height debe estar entre 0.8 y 2.2 m")
    if not 0.2 <= args.spacing <= 0.8:
        ap.error("--spacing debe estar entre 0.2 y 0.8 m")
    if args.eye_mm and max(abs(v) for v in args.eye_mm) > 100:
        ap.error("--eye-mm: cada valor debe estar entre -100 y 100 mm")

    run_dir = Path(args.run_dir).resolve()
    rt = LabRuntime(run_dir, arm_delay_s=args.arm_delay, eye_height_m=args.eye_height,
                    mejoras=args.mejoras, eye_mm=args.eye_mm, step_spacing_m=args.spacing,
                    down_gaze_enabled=False if args.always_lines else None,
                    core_metrics_path=str(run_dir / "core_metrics.json"))
    env = dict(os.environ, ANDA_LAB_ENGINE=args.engine, ANDA_LAB_TAP=rt.tap_path)
    (run_dir / "meta.json").write_text(json.dumps(
        {"args": vars(args), "started_wall": time.time(), "mono_ns": time.monotonic_ns()}, indent=2) + "\n",
        encoding="utf-8")

    def _sig(*_a: Any) -> None:
        rt._stop_evt.set()

    signal.signal(signal.SIGINT, _sig)
    signal.signal(signal.SIGTERM, _sig)
    native = metrics = None
    try:
        if not args.no_record:
            rt.set_recording(True)  # antes de lanzar la app: se graba desde la primera muestra
        native = subprocess.Popen(native_command(args, run_dir), env=env, start_new_session=True,
                                  stdout=(run_dir / "app.out").open("w"), stderr=subprocess.STDOUT)
        metrics = Metrics(rt, native)
        metrics.start()
        rt.run()
    finally:
        if native is not None and native.poll() is None:
            native.send_signal(signal.SIGINT)
            try:
                native.wait(timeout=12)
            except subprocess.TimeoutExpired:
                native.kill()
        if metrics is not None:
            metrics.stop_evt.set()
            metrics.join(timeout=3)
        rt.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

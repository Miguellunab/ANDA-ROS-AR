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
import signal
import subprocess
import sys
import threading
import time
from typing import Any, Deque, Dict, List, Optional, Tuple

from anda_ar_v03.direct_runtime import DirectSpatialRuntime
from anda_ar_v03.lab_record import free_bytes

ARM_STILL_S = 2.0
ARM_MOVE_M = 0.05
ARM_TURN_DEG = 8.0
# Gafas puestas: una cabeza "quieta" nunca deja de girar un poco; unas gafas apoyadas sí. En cada bloque de 2 s de los
# últimos ALIVE_BLOCKS la orientación debe variar al menos ALIVE_DEG. Medido el 14-dic (giro en 2 s): en la mesa,
# mediana 0,09° y máximo 0,16° (giróscopo); en la cabeza y quieto, mínimo 0,20° y mediana 0,85° (pose del VIO).
ALIVE_DEG = 0.18
ALIVE_BLOCKS = 3
MIN_FREE_MB = 180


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
        if now - self.window[0][0] < ALIVE_BLOCKS * ARM_STILL_S - 0.1:
            return None
        blocks: List[List[Tuple[float, ...]]] = [[] for _ in range(ALIVE_BLOCKS)]
        for t, _, _, q in self.window:
            i = int((now - t) / ARM_STILL_S)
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
        while len(self.window) > 1 and now - self.window[1][0] >= ALIVE_BLOCKS * ARM_STILL_S:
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


class LabRuntime(DirectSpatialRuntime):
    def __init__(self, run_dir: Path, arm_delay_s: float = 12.0, **kwargs: Any) -> None:
        kwargs.setdefault("performance", "optimized")  # sin vídeo del visor ni proyección con líneas ocultas
        kwargs.setdefault("web_port", 0)
        super().__init__(**kwargs)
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
        self._lines_fp = (self.run_dir / "lines.jsonl").open("w", encoding="utf-8")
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
                print("ANDA LAB: suelo y rumbo anclados", flush=True)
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
            print(f"ANDA LAB: {self.lines_reason}", flush=True)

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
        super().handle_control_dict(data)

    def close(self) -> None:
        self.set_recording(False)
        super().close()
        self._lines_fp.close()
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
                status = {"ts": time.time(), "armed": self.rt.armed, "recording": self.rt.recording,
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
    return cmd + ["--pose-source", "lite", "--lite-engine", args.tap, "--lite-config", args.config,
                  "--lite-tuned", "--lite-batch5", "--lite-log", str(run_dir / "motor.jsonl")]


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
    ap.add_argument("--arm-delay", type=float, default=12.0)
    ap.add_argument("--mock", action="store_true", help="Sin gafas ni motor")
    args = ap.parse_args(argv)
    if not 0.8 <= args.eye_height <= 2.2:
        ap.error("--eye-height debe estar entre 0.8 y 2.2 m")

    run_dir = Path(args.run_dir).resolve()
    rt = LabRuntime(run_dir, arm_delay_s=args.arm_delay, eye_height_m=args.eye_height,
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

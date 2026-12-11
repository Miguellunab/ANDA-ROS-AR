"""Receptor, grabador y estado en vivo del diagnostico remoto (corre en el Mac).

Dos conexiones TCP hacia la placa: telemetria+control (P) e imagenes (P+1).  Todo lo que llega se guarda tal cual
(wire_tel.bin / wire_img.bin, reproducible) y ademas se decodifica a ficheros legibles por agentes (pose.csv,
events.jsonl, perf.jsonl, imu.csv, scene.jsonl, frame_stats.csv, indices de imagenes).  La placa no procesa nada:
las estadisticas de imagen, la decodificacion y la composicion se hacen aqui.
"""
from __future__ import annotations

import collections
import csv
import json
import math
import os
import queue
import socket
import subprocess
import threading
import time
from pathlib import Path
from typing import Callable, Dict, List, Optional

import wire

try:  # solo para estadisticas de imagen y miniaturas; el grabador no las necesita para funcionar
    import cv2
    import numpy as np
except Exception:  # pragma: no cover
    cv2 = None
    np = None

DEFAULT_BASE = Path(os.environ.get("ANDA_DIAG_DIR", "/Volumes/HumanDev/ANDA/ANDA-UNOQ-Diag"))
SESSION_VERSION = 1


def mac_ns() -> int:
    return time.monotonic_ns()


# --------------------------------------------------------------------------------------------- reloj
class ClockSync:
    """offset = reloj_placa - reloj_mac, con la muestra de menor RTT de una ventana (estilo NTP)."""

    def __init__(self):
        self.samples = collections.deque(maxlen=40)
        self.best: Optional[dict] = None

    def add(self, t1: int, t4: int, b_rx: int, b_tx: int) -> dict:
        rtt = (t4 - t1) - (b_tx - b_rx)
        off = ((b_rx + b_tx) // 2) - ((t1 + t4) // 2)
        s = {"t_mac_send": t1, "t_mac_recv": t4, "board_rx": b_rx, "board_tx": b_tx, "rtt_ns": rtt, "offset_ns": off}
        self.samples.append(s)
        self.best = min(self.samples, key=lambda x: x["rtt_ns"])
        return s

    @property
    def offset_ns(self) -> Optional[int]:
        return None if self.best is None else self.best["offset_ns"]

    def board_to_mac(self, b: int) -> Optional[int]:
        return None if self.best is None else b - self.best["offset_ns"]

    def mac_to_board(self, m: int) -> Optional[int]:
        return None if self.best is None else m + self.best["offset_ns"]


# --------------------------------------------------------------------------------------------- grabador
POSE_CSV_COLS = ["mac_rx_ns"] + wire.POSE_FIELDS


class Recorder:
    def __init__(self, base: Path, name: str = "", meta: Optional[dict] = None):
        ts = time.strftime("%Y%m%d_%H%M%S")
        self.dir = Path(base) / f"session_{ts}{('_' + name) if name else ''}"
        self.dir.mkdir(parents=True, exist_ok=False)
        self.t0_mac = mac_ns()
        self.wall0 = time.time()
        self.f_tel = open(self.dir / "wire_tel.bin", "wb", buffering=1 << 20)
        self.f_img = open(self.dir / "wire_img.bin", "wb", buffering=1 << 22)
        self.pose = self._csv("pose.csv", POSE_CSV_COLS)
        self.imu = self._csv("imu.csv", ["mono_ns", "sdk_ts", "ax", "ay", "az", "gx", "gy", "gz"])
        self.idx_rgb = self._csv("rgb_index.csv", ["mono_ns", "mac_rx_ns", "offset", "length", "w", "h", "seq", "cb_index", "flags"])
        self.idx_st = self._csv("stereo_index.csv", ["mono_ns", "mac_rx_ns", "offset", "length", "w", "h", "mask", "cb_index", "flags"])
        self.stats = self._csv("frame_stats.csv", ["kind", "mono_ns", "cb_index", "mean", "p1", "p99", "dark_frac", "sat_frac", "lapvar", "tenengrad"])
        self.clock = self._csv("clock.csv", ["t_mac_send", "t_mac_recv", "board_rx", "board_tx", "rtt_ns", "offset_ns"])
        self.f_events = open(self.dir / "events.jsonl", "w", buffering=1)
        self.f_perf = open(self.dir / "perf.jsonl", "w", buffering=1)
        self.f_scene = open(self.dir / "scene.jsonl", "w", buffering=1)
        self.meta = {"version": SESSION_VERSION, "wall_start": self.wall0, "wall_start_iso": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
                     "mac_t0_ns": self.t0_mac, "sources_log": [], **(meta or {})}
        self.counts = collections.Counter()
        self.bytes = 0
        self.last_flush = time.time()
        self.closed = False
        self.lock = threading.Lock()
        self._write_manifest()

    def _csv(self, name: str, cols: List[str]):
        f = open(self.dir / name, "w", newline="", buffering=1 << 16)
        w = csv.writer(f)
        w.writerow(cols)
        return (f, w)

    def _write_manifest(self, final: bool = False):
        m = dict(self.meta)
        m["counts"] = dict(self.counts)
        m["bytes"] = self.bytes
        m["closed"] = final
        if final:
            m["wall_end"] = time.time()
            m["duration_s"] = time.time() - self.wall0
        tmp = self.dir / "manifest.json.tmp"
        tmp.write_text(json.dumps(m, indent=1, default=str))
        tmp.replace(self.dir / "manifest.json")

    def raw(self, channel: str, header_and_payload: bytes) -> int:
        """Escribe el mensaje tal cual y devuelve el offset de la cabecera dentro de ese fichero."""
        with self.lock:
            f = self.f_tel if channel == "tel" else self.f_img
            off = f.tell()
            f.write(header_and_payload)
            self.bytes += len(header_and_payload)
            return off

    def periodic(self):
        if time.time() - self.last_flush < 2.0 or self.closed:
            return
        self.last_flush = time.time()
        with self.lock:
            for f in (self.f_tel, self.f_img):
                f.flush()
            for f, _w in (self.pose, self.imu, self.idx_rgb, self.idx_st, self.stats, self.clock):
                f.flush()
        self._write_manifest()

    def log_source_change(self, entry: dict):
        self.meta["sources_log"].append({"mac_ns": mac_ns() - self.t0_mac, **entry})

    def close(self):
        if self.closed:
            return
        self.closed = True
        with self.lock:
            for f in (self.f_tel, self.f_img, self.f_events, self.f_perf, self.f_scene):
                f.close()
            for f, _w in (self.pose, self.imu, self.idx_rgb, self.idx_st, self.stats, self.clock):
                f.close()
        self._write_manifest(final=True)


# --------------------------------------------------------------------------------------------- estado
class RateMeter:
    def __init__(self, win: float = 2.0):
        self.win = win
        self.t = collections.deque()
        self.b = collections.deque()

    def add(self, nbytes: int = 0, now: Optional[float] = None):
        now = time.time() if now is None else now
        self.t.append(now)
        self.b.append(nbytes)
        self._trim(now)

    def _trim(self, now):
        while self.t and now - self.t[0] > self.win:
            self.t.popleft()
            self.b.popleft()

    def hz(self) -> float:
        self._trim(time.time())
        return len(self.t) / self.win

    def kbps(self) -> float:
        self._trim(time.time())
        return sum(self.b) / self.win / 1024.0


def quat_angle_deg(a, b) -> float:
    d = abs(sum(x * y for x, y in zip(a, b)))
    return math.degrees(2 * math.acos(min(1.0, d)))


class State:
    """Todo lo que el panel necesita; protegido por `lock`.  Series de 60 s a ritmo de pose."""

    SERIES_S = 60.0

    def __init__(self):
        self.lock = threading.Lock()
        self.hello: Optional[dict] = None
        self.clock = ClockSync()
        self.tel_connected = False
        self.img_connected = False
        self.board_addr = ""
        self.pose_series: collections.deque = collections.deque(maxlen=4000)   # dicts ligeros
        self.perf_series: collections.deque = collections.deque(maxlen=200)
        self.events: collections.deque = collections.deque(maxlen=400)
        self.last_pose: Optional[dict] = None
        self.last_perf: Optional[dict] = None
        self.scene: Optional[dict] = None
        self.rgb: Optional[dict] = None
        self.rgb_seq = 0
        self.stereo: Optional[dict] = None
        self.stereo_seq = 0
        self.rates = {k: RateMeter() for k in ("pose", "imu", "stereo", "rgb", "perf", "events", "scene", "tel_bytes", "img_bytes")}
        self.stats_latest: Dict[str, dict] = {}
        self.stats_series: collections.deque = collections.deque(maxlen=600)
        self.episodes: List[dict] = []
        self.open_episode: Optional[dict] = None
        self.prev_pose: Optional[dict] = None
        self.gaps = collections.Counter()
        self.board_enabled = 0
        self.board_cfg: dict = {}
        self.rec: Optional[Recorder] = None
        self.parse_errors = 0
        self.last_msg_wall = 0.0
        self.imu_last_gyro = 0.0
        self.counters = collections.Counter()
        self.image_gaps = {"stereo": collections.Counter(), "rgb": collections.Counter()}
        self.last_cb = {"stereo": None, "rgb": None}


# --------------------------------------------------------------------------------------------- estadisticas de imagen
def image_stats(gray) -> dict:
    """Brillo, contraste, saturacion, nitidez y textura de un plano GRAY8 (np.uint8 2D).  Solo en el Mac."""
    g = gray
    h, w = g.shape
    sub = g[::2, ::2]
    mean = float(sub.mean())
    p1, p99 = np.percentile(sub, [1, 99])
    dark = float((sub < 20).mean())
    sat = float((sub > 235).mean())
    lap = float(cv2.Laplacian(sub, cv2.CV_32F).var())
    gx = cv2.Sobel(sub, cv2.CV_32F, 1, 0, ksize=3)
    gy = cv2.Sobel(sub, cv2.CV_32F, 0, 1, ksize=3)
    ten = float((gx * gx + gy * gy).mean())
    return {"mean": mean, "p1": float(p1), "p99": float(p99), "dark_frac": dark, "sat_frac": sat, "lapvar": lap, "tenengrad": ten}


# --------------------------------------------------------------------------------------------- hub
class Hub:
    """Conecta, decodifica y reparte.  `source` es 'board' (TCP) o 'replay' (ficheros)."""

    def __init__(self, host: str, port: int = 50060, base: Path = DEFAULT_BASE, name: str = "", autorec: bool = True,
                 profile: Optional[dict] = None, log: Callable[[str], None] = print):
        self.host, self.port = host, port
        self.base = Path(base)
        self.name = name
        self.autorec = autorec
        self.profile = profile or {}
        self.log = log
        self.state = State()
        self.running = threading.Event()
        self.running.set()
        self.sock_tel: Optional[socket.socket] = None
        self.sock_img: Optional[socket.socket] = None
        self.send_lock = threading.Lock()
        self.threads: List[threading.Thread] = []
        self.stat_q: "queue.Queue" = queue.Queue(maxsize=48)
        self.subscribers: List["queue.Queue"] = []          # flujo MJPEG pasante (RGB)
        self.pending_ping: Dict[int, int] = {}

    # ---- ciclo de vida
    def start(self):
        for fn, nm in ((self._tel_loop, "tel"), (self._img_loop, "img"), (self._ping_loop, "ping"),
                       (self._stats_loop, "stats"), (self._housekeeping, "house")):
            t = threading.Thread(target=fn, name=f"diag-{nm}", daemon=True)
            t.start()
            self.threads.append(t)

    def stop(self):
        self.running.clear()
        for s in (self.sock_tel, self.sock_img):
            try:
                if s:
                    s.close()
            except OSError:
                pass
        self.stop_recording()

    # ---- grabacion
    def start_recording(self, name: str = "") -> Optional[Path]:
        st = self.state
        with st.lock:
            if st.rec:
                return st.rec.dir
            meta = {"board": f"{self.host}:{self.port}", "hello": st.hello, "profile": self.profile,
                    "tool": "anda-diag", "note": name}
            st.rec = Recorder(self.base, name or self.name, meta)
            rec = st.rec
        # el HELLO y el estado de fuentes ya recibidos quedan en el manifiesto
        rec.log_source_change({"enabled": st.board_enabled, "cfg": st.board_cfg})
        self.log(f"grabando en {rec.dir}")
        self.event_local("REC_START", str(rec.dir))
        return rec.dir

    def stop_recording(self):
        st = self.state
        with st.lock:
            rec, st.rec = st.rec, None
        if rec:
            self.event_local("REC_STOP", str(rec.dir))
            rec.close()
            self.log(f"sesion cerrada: {rec.dir}")

    # ---- control hacia la placa
    def send_ctrl(self, obj: dict) -> bool:
        data = wire.pack_ctrl(obj)
        with self.send_lock:
            s = self.sock_tel
            if not s:
                return False
            try:
                s.sendall(data)
            except OSError:
                return False
        rec = self.state.rec
        if rec:
            rec.log_source_change({"ctrl": obj})
        return True

    def apply_profile(self):
        p = self.profile
        if not p:
            return
        obj = {}
        if "sources" in p:
            obj["sources"] = p["sources"] if isinstance(p["sources"], int) else sum(wire.SRC_NAMES[n] for n in p["sources"])
        for k in ("stereo_div", "rgb_div", "stereo_mask", "burst_s"):
            if k in p:
                obj[k] = p[k]
        if obj:
            self.send_ctrl(obj)

    def mark(self, text: str = ""):
        ok = self.send_ctrl({"cmd": "mark", "text": text or "marca del operador"})
        if not ok:
            self.event_local("MARK", text or "marca (sin placa)")

    def event_local(self, kind: str, detail: str):
        ev = {"kind": kind, "detail": detail, "mono_ns": None, "mac_ns": mac_ns(), "src": "mac", "wall": time.time()}
        self._store_event(ev)

    def _store_event(self, ev: dict):
        st = self.state
        with st.lock:
            st.events.append(ev)
            rec = st.rec
        if rec:
            rec.f_events.write(json.dumps(ev) + "\n")
            rec.counts["events"] += 1

    # ---- conexion
    def _connect(self, port: int) -> Optional[socket.socket]:
        try:
            s = socket.create_connection((self.host, port), timeout=3)
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)
            s.settimeout(1.0)
            return s
        except OSError:
            return None

    def _read_loop(self, channel: str):
        st = self.state
        port = self.port if channel == "tel" else self.port + 1
        while self.running.is_set():
            if channel == "img" and not st.tel_connected:
                time.sleep(0.3)
                continue
            s = self._connect(port)
            if not s:
                time.sleep(1.0)
                continue
            if channel == "tel":
                self.sock_tel = s
                with st.lock:
                    st.tel_connected = True
                    st.board_addr = f"{self.host}:{port}"
                if self.autorec and not st.rec:
                    self.start_recording()
                self.event_local("BOARD_CONNECT", st.board_addr)
            else:
                self.sock_img = s
                with st.lock:
                    st.img_connected = True
            parser = wire.Parser()
            try:
                while self.running.is_set():
                    try:
                        data = s.recv(1 << 20)
                    except socket.timeout:
                        continue
                    if not data:
                        break
                    rx = mac_ns()
                    for m in parser.feed(data):
                        self.handle(channel, m, rx)
                    st.parse_errors = parser.errors
            except OSError:
                pass
            finally:
                try:
                    s.close()
                except OSError:
                    pass
                with st.lock:
                    if channel == "tel":
                        st.tel_connected = False
                        self.sock_tel = None
                    else:
                        st.img_connected = False
                        self.sock_img = None
                self.event_local("BOARD_DISCONNECT" if channel == "tel" else "IMG_DISCONNECT", channel)
                if channel == "tel" and st.rec and self.autorec:
                    self.stop_recording()   # una sesion por conexion: nunca se mezclan ejecuciones
            time.sleep(0.5)

    def _tel_loop(self):
        self._read_loop("tel")

    def _img_loop(self):
        self._read_loop("img")

    def _ping_loop(self):
        n = 0
        while self.running.is_set():
            if self.state.tel_connected:
                t1 = mac_ns()
                self.pending_ping[t1] = t1
                with self.send_lock:
                    try:
                        if self.sock_tel:
                            self.sock_tel.sendall(wire.pack(wire.T_PING, t1.to_bytes(8, "little")))
                    except OSError:
                        pass
                n += 1
            time.sleep(0.5 if n < 20 else 2.0)

    def _housekeeping(self):
        while self.running.is_set():
            time.sleep(0.5)
            rec = self.state.rec
            if rec:
                rec.periodic()

    # ---- decodificacion
    def handle(self, channel: str, m: wire.Msg, rx_ns: int, record: bool = True):
        st = self.state
        rec = st.rec if record else None
        raw = wire.HDR.pack(wire.MAGIC, m.type, m.flags, 0, len(m.payload), m.mono_ns) + m.payload
        off = rec.raw(channel, raw) if rec else 0
        st.last_msg_wall = time.time()
        st.rates["tel_bytes" if channel == "tel" else "img_bytes"].add(len(raw))
        t = m.type
        try:
            if t == wire.T_POSE:
                self._on_pose(m, rx_ns, rec)
            elif t == wire.T_IMU:
                self._on_imu(m, rec)
            elif t == wire.T_EVENT:
                ev = wire.decode_json(m.payload) or {}
                ev.update({"mono_ns": m.mono_ns, "mac_ns": rx_ns, "src": "board", "wall": time.time()})
                self._store_event(ev)
                st.rates["events"].add()
            elif t == wire.T_PERF:
                d = wire.decode_json(m.payload) or {}
                d["mac_ns"] = rx_ns
                with st.lock:
                    st.last_perf = d
                    st.perf_series.append(d)
                    dg = d.get("diag")
                    if dg:   # la placa es la fuente de verdad del estado de las fuentes
                        st.board_enabled = dg.get("enabled", st.board_enabled)
                        st.board_cfg["stereo_div"] = dg.get("stereo_div", st.board_cfg.get("stereo_div"))
                        st.board_cfg["rgb_div"] = dg.get("rgb_div", st.board_cfg.get("rgb_div"))
                st.rates["perf"].add()
                if rec:
                    rec.f_perf.write(json.dumps(d) + "\n")
                    rec.counts["perf"] += 1
            elif t == wire.T_SCENE:
                d = wire.decode_json(m.payload) or {}
                d["mono_ns"] = m.mono_ns
                with st.lock:
                    st.scene = d
                st.rates["scene"].add()
                if rec:
                    rec.f_scene.write(json.dumps(d) + "\n")
                    rec.counts["scene"] += 1
            elif t == wire.T_HELLO:
                d = wire.decode_json(m.payload) or {}
                with st.lock:
                    st.hello = d
                    st.board_enabled = d.get("enabled", 0)
                    st.board_cfg = {k: d.get(k) for k in ("stereo_div", "rgb_div", "stereo_mask", "preroll_mb", "burst_s", "allowed")}
                if rec:
                    rec.meta["hello"] = d
                self.event_local("HELLO", json.dumps({k: d.get(k) for k in ("label", "host", "pid", "enabled")}))
                self.apply_profile()
            elif t == wire.T_PONG:
                if len(m.payload) >= 24:
                    t1 = int.from_bytes(m.payload[0:8], "little")
                    b_rx = int.from_bytes(m.payload[8:16], "little")
                    b_tx = int.from_bytes(m.payload[16:24], "little")
                    if t1 in self.pending_ping:
                        del self.pending_ping[t1]
                        smp = st.clock.add(t1, rx_ns, b_rx, b_tx)
                        if rec:
                            rec.clock[1].writerow([smp[k] for k in ("t_mac_send", "t_mac_recv", "board_rx", "board_tx", "rtt_ns", "offset_ns")])
            elif t == wire.T_RGB:
                self._on_rgb(m, rx_ns, rec, off, len(raw))
            elif t == wire.T_STEREO:
                self._on_stereo(m, rx_ns, rec, off, len(raw))
            elif t == wire.T_POSECB:
                if rec:
                    rec.counts["posecb"] += 1
        except Exception as e:  # un mensaje malo no tumba la sesion; queda contado y visible
            st.counters["handler_errors"] += 1
            self.event_local("HANDLER_ERROR", f"{m.name}: {e!r}")

    def _on_pose(self, m: wire.Msg, rx_ns: int, rec: Optional[Recorder]):
        st = self.state
        p = wire.decode_pose(m.payload)
        p["mono_ns"] = m.mono_ns
        st.rates["pose"].add()
        # derivadas en el Mac: salto entre consultas de la pose cruda y la fusionada
        prev = st.prev_pose
        step_raw = step_fus = rot_raw = rot_fus = 0.0
        ok = p["rc"] == 0 and p["status"] == 0
        if prev is not None and ok and prev["_ok"] and p["gen"] == prev["gen"]:
            dt = max(1e-3, (m.mono_ns - prev["mono_ns"]) * 1e-9)
            step_raw = 1000 * math.dist(p_pos(p, "raw"), p_pos(prev, "raw"))
            rot_raw = quat_angle_deg(p_q(p, "raw"), p_q(prev, "raw"))
            if p["fus_valid"] and prev["fus_valid"]:
                step_fus = 1000 * math.dist(p_pos(p, "fused"), p_pos(prev, "fused"))
                rot_fus = quat_angle_deg(p_q(p, "fused"), p_q(prev, "fused"))
            p["dt_ms"] = dt * 1000
            if dt > 0.05:
                st.gaps["pose_gap_50ms"] += 1
        p["_ok"] = ok
        slim = {"t": m.mono_ns, "ok": ok, "rc": p["rc"], "status": p["status"], "dev_mm": p["dev_mm"], "dev_deg": p["dev_deg"],
                "innov_mm": p["innov_mm"], "innov_deg": p["innov_deg"], "speed": p["speed_mps"], "step_raw": step_raw, "step_fus": step_fus,
                "rot_raw": rot_raw, "rot_fus": rot_fus, "fus_valid": p["fus_valid"], "fus_flags": p["fus_flags"], "fus_mode": p["fus_mode"],
                "lines": p["lines_visible"], "rel": [p["rel0"], p["rel1"], p["rel2"], p["rel3"], p["rel4"], p["rel5"], p["rel6"]],
                "render": [p[f"render{i}"] for i in range(7)], "raw": [p[f"raw{i}"] for i in range(7)],
                "fused": [p[f"fused{i}"] for i in range(7)], "drift": p["drift_suspect"], "rec": p["recovery_flags"],
                "lat_ms": (p["t_done_ns"] - p["t_req_ns"]) * 1e-6}
        with st.lock:
            st.prev_pose = p
            st.last_pose = slim
            st.pose_series.append(slim)
            self._episodes_locked(slim)
        if rec:
            rec.pose[1].writerow([rx_ns] + [("%.7g" % p[k]) if isinstance(p[k], float) else p[k] for k in wire.POSE_FIELDS])
            rec.counts["pose"] += 1

    def _episodes_locked(self, s: dict):
        st = self.state
        if not s["ok"]:
            if st.open_episode is None:
                st.open_episode = {"t0": s["t"], "t1": None, "rc": s["rc"], "status": s["status"], "n": 0}
                st.episodes.append(st.open_episode)
            st.open_episode["n"] += 1
        elif st.open_episode is not None:
            st.open_episode["t1"] = s["t"]
            st.open_episode = None

    def _on_imu(self, m: wire.Msg, rec: Optional[Recorder]):
        recs = wire.decode_imu(m.payload)
        st = self.state
        for _ in recs:
            st.rates["imu"].add()
        if recs:
            v = recs[-1]
            st.imu_last_gyro = math.sqrt(v[5] ** 2 + v[6] ** 2 + v[7] ** 2)
        if rec:
            w = rec.imu[1]
            for r in recs:
                w.writerow([r[0], "%.6f" % r[1]] + ["%.6g" % x for x in r[2:]])
            rec.counts["imu"] += len(recs)

    def _gap(self, kind: str, idx: int, flags: int = 0):
        """Cuenta callbacks que faltan MAS ALLA del diezmado pedido (stereo_div/rgb_div): perdidas reales de cola/red."""
        st = self.state
        last = st.last_cb[kind]
        div = max(1, int(st.board_cfg.get("stereo_div" if kind == "stereo" else "rgb_div") or 1))
        if flags & wire.F_BURST:
            div = 1
        if last is not None and idx > last + div:
            st.image_gaps[kind]["missing_cb"] += idx - last - div
        st.last_cb[kind] = idx

    def _on_rgb(self, m: wire.Msg, rx_ns: int, rec: Optional[Recorder], off: int, rawlen: int):
        st = self.state
        d = wire.decode_rgb(m.payload)
        st.rates["rgb"].add()
        if not (m.flags & wire.F_PREROLL):
            self._gap("rgb", d["cb_index"], m.flags)
        with st.lock:
            if not (m.flags & wire.F_PREROLL):
                st.rgb = {"jpeg": d["jpeg"], "w": d["w"], "h": d["h"], "seq": d["seq"], "mono_ns": m.mono_ns, "rx": time.time(),
                          "cb_index": d["cb_index"], "flags": m.flags}
                st.rgb_seq += 1
        for q in list(self.subscribers):
            try:
                q.put_nowait(d["jpeg"])
            except queue.Full:
                pass
        if rec:
            rec.idx_rgb[1].writerow([m.mono_ns, rx_ns, off, rawlen, d["w"], d["h"], d["seq"], d["cb_index"], m.flags])
            rec.counts["rgb"] += 1
        self._queue_stats("rgb", m.mono_ns, d["cb_index"], d["jpeg"], d["w"], d["h"])

    def _on_stereo(self, m: wire.Msg, rx_ns: int, rec: Optional[Recorder], off: int, rawlen: int):
        st = self.state
        d = wire.decode_stereo(m.payload)
        st.rates["stereo"].add()
        if not (m.flags & wire.F_PREROLL):
            self._gap("stereo", d["cb_index"], m.flags)
        with st.lock:
            if not (m.flags & wire.F_PREROLL):
                st.stereo = {"planes": d["planes"], "w": d["w"], "h": d["h"], "mono_ns": m.mono_ns, "rx": time.time(),
                             "cb_index": d["cb_index"], "flags": m.flags}
                st.stereo_seq += 1
        if rec:
            rec.idx_st[1].writerow([m.mono_ns, rx_ns, off, rawlen, d["w"], d["h"], d["mask"], d["cb_index"], m.flags])
            rec.counts["stereo"] += 1
        for name, plane in d["planes"].items():
            self._queue_stats("stereo_" + name, m.mono_ns, d["cb_index"], plane, d["w"], d["h"])

    # ---- estadisticas de imagen (hilo aparte; si no da abasto descarta y lo cuenta)
    def _queue_stats(self, kind, mono_ns, idx, data, w, h):
        if cv2 is None:
            return
        try:
            self.stat_q.put_nowait((kind, mono_ns, idx, data, w, h))
        except queue.Full:
            self.state.counters["stats_skipped"] += 1

    def _stats_loop(self):
        while self.running.is_set():
            try:
                kind, mono_ns, idx, data, w, h = self.stat_q.get(timeout=0.5)
            except queue.Empty:
                continue
            try:
                if kind == "rgb":
                    img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_GRAYSCALE)
                    if img is None:
                        continue
                else:
                    img = np.frombuffer(data, np.uint8).reshape(h, w)
                s = image_stats(img)
            except Exception:
                self.state.counters["stats_errors"] += 1
                continue
            s["mono_ns"] = mono_ns
            s["cb_index"] = idx
            with self.state.lock:
                self.state.stats_latest[kind] = s
                self.state.stats_series.append({"kind": kind, **s})
                rec = self.state.rec
            if rec:
                rec.stats[1].writerow([kind, mono_ns, idx] + ["%.5g" % s[k] for k in ("mean", "p1", "p99", "dark_frac", "sat_frac", "lapvar", "tenengrad")])


def p_pos(p, k):
    return (p[f"{k}0"], p[f"{k}1"], p[f"{k}2"])


def p_q(p, k):
    return (p[f"{k}3"], p[f"{k}4"], p[f"{k}5"], p[f"{k}6"])


# --------------------------------------------------------------------------------------------- reproduccion
class Replay:
    """Alimenta un Hub con una sesion grabada (misma interfaz de panel).  Mezcla ambos canales por mono_ns."""

    def __init__(self, hub: Hub, session: Path, speed: float = 1.0):
        self.hub = hub
        self.session = Path(session)
        self.speed = speed
        self.done = threading.Event()

    def start(self):
        threading.Thread(target=self._run, daemon=True, name="diag-replay").start()

    def _run(self):
        h = self.hub
        msgs = []
        for ch, fn in (("tel", "wire_tel.bin"), ("img", "wire_img.bin")):
            p = self.session / fn
            if p.exists():
                for m in wire.read_file(str(p)):
                    if m.type in (wire.T_PING, wire.T_CTRL):
                        continue
                    msgs.append((m.mono_ns, ch, m))
        msgs.sort(key=lambda x: x[0])
        h.state.tel_connected = True
        h.state.img_connected = True
        h.state.board_addr = f"replay:{self.session.name}"
        if not msgs:
            self.done.set()
            return
        t0b = msgs[0][0]
        w0 = time.time()
        for ns, ch, m in msgs:
            if not h.running.is_set():
                break
            if self.speed > 0:
                target = w0 + (ns - t0b) * 1e-9 / self.speed
                d = target - time.time()
                if d > 0:
                    time.sleep(min(d, 0.5))
            h.handle(ch, m, ns, record=False)
        self.done.set()

"""Panel web local del diagnostico remoto (solo biblioteca estandar + cv2 para miniaturas del estereo).

RGB: se reenvia el JPEG original sin recodificar (multipart).  Estereo: se codifica en JPEG aqui, solo cuando un
navegador lo pide.  Estado y series: JSON a ~5 Hz.  Control: POST /api/ctl.
"""
from __future__ import annotations

import json
import queue
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Optional

import hub as hubmod
import wire

try:
    import cv2
    import numpy as np
except Exception:  # pragma: no cover
    cv2 = None
    np = None

HTML = Path(__file__).with_name("dashboard.html")


def _snapshot(h: "hubmod.Hub", window_s: float = 30.0) -> dict:
    st = h.state
    now_b = None
    with st.lock:
        series = list(st.pose_series)
        perf = list(st.perf_series)
        events = list(st.events)[-80:]
        last_pose = st.last_pose
        last_perf = st.last_perf
        scene = st.scene
        episodes = [dict(e) for e in st.episodes[-30:]]
        hello = st.hello
        enabled = st.board_enabled
        cfg = dict(st.board_cfg)
        rec = st.rec
        stats = dict(st.stats_latest)
        clock = st.clock.best
        tel, img, addr = st.tel_connected, st.img_connected, st.board_addr
    t_end = series[-1]["t"] if series else 0
    t_ref = t_end
    pts = [s for s in series if (t_end - s["t"]) * 1e-9 <= window_s]
    step = max(1, len(pts) // 360)
    pts = pts[::step]

    def col(k):
        return [round(s[k], 3) if isinstance(s[k], float) else s[k] for s in pts]
    ser = {"t": [round((s["t"] - t_ref) * 1e-9, 3) for s in pts], "ok": [1 if s["ok"] else 0 for s in pts],
           "dev_mm": col("dev_mm"), "dev_deg": col("dev_deg"), "innov_mm": col("innov_mm"), "innov_deg": col("innov_deg"),
           "speed": col("speed"), "step_raw": col("step_raw"), "step_fus": col("step_fus"), "rot_raw": col("rot_raw"),
           "rot_fus": col("rot_fus"), "lines": col("lines"), "lat_ms": col("lat_ms"),
           "rel": [[round(v, 3) for v in s["rel"][:3]] for s in pts[-240:]],
           "render": [[round(v, 3) for v in s["render"][:3]] for s in pts[-240:]]}
    perf_pts = [p for p in perf if p.get("mono_ns") and (t_ref - p["mono_ns"]) * 1e-9 <= window_s]
    pser = {"t": [round((p["mono_ns"] - t_ref) * 1e-9, 2) for p in perf_pts],
            "cpu": [p.get("cpu", []) for p in perf_pts], "temp": [p.get("temp_c") for p in perf_pts],
            "proc": [p.get("proc_cpu") for p in perf_pts], "img_q": [p.get("diag", {}).get("img_q", 0) for p in perf_pts],
            "img_drops": [p.get("diag", {}).get("img_drops", 0) for p in perf_pts],
            "load": [p.get("load1") for p in perf_pts], "mem": [p.get("mem_avail_mb") for p in perf_pts]}
    eps = []
    for e in episodes:
        eps.append({"t0": round((e["t0"] - t_ref) * 1e-9, 2), "t1": None if e["t1"] is None else round((e["t1"] - t_ref) * 1e-9, 2),
                    "status": e["status"], "rc": e["rc"]})
    evs = []
    for e in events:
        tt = e.get("mono_ns")
        evs.append({"kind": e.get("kind"), "detail": e.get("detail"), "src": e.get("src"),
                    "dt": None if tt is None or not t_ref else round((tt - t_ref) * 1e-9, 2)})
    rec_info = None
    if rec:
        rec_info = {"dir": str(rec.dir), "elapsed": round(time.time() - rec.wall0, 1), "mb": round(rec.bytes / 1e6, 1),
                    "counts": dict(rec.counts)}
    return {
        "now": time.time(), "tel": tel, "img": img, "addr": addr, "hello": hello, "enabled": enabled, "cfg": cfg,
        "rates": {k: {"hz": round(v.hz(), 1), "kbps": round(v.kbps(), 0)} for k, v in st.rates.items()},
        "pose": last_pose and {k: v for k, v in last_pose.items() if k not in ("raw", "fused")},
        "series": ser, "perf_series": pser, "perf": last_perf, "scene": scene, "episodes": eps, "events": evs,
        "stats": stats, "rec": rec_info, "parse_errors": st.parse_errors, "counters": dict(st.counters),
        "gaps": {"stereo": dict(st.image_gaps["stereo"]), "rgb": dict(st.image_gaps["rgb"]), **dict(st.gaps)},
        "clock": clock and {"rtt_ms": round(clock["rtt_ns"] * 1e-6, 2), "offset_ns": clock["offset_ns"]},
        "frames": {"rgb": st.rgb_seq, "stereo": st.stereo_seq,
                   "rgb_age": None if not st.rgb else round(time.time() - st.rgb["rx"], 2),
                   "stereo_age": None if not st.stereo else round(time.time() - st.stereo["rx"], 2),
                   "rgb_idx": st.rgb and st.rgb["cb_index"], "stereo_idx": st.stereo and st.stereo["cb_index"]},
        "replay": addr.startswith("replay:"),
    }


def make_handler(h: "hubmod.Hub"):
    class H(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *a):  # silencio
            pass

        def _send(self, code: int, body: bytes, ctype: str, extra: Optional[dict] = None):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = self.path.split("?")[0]
            try:
                if path in ("/", "/index.html"):
                    self._send(200, HTML.read_bytes(), "text/html; charset=utf-8")
                elif path == "/api/state":
                    self._send(200, json.dumps(_snapshot(h)).encode(), "application/json")
                elif path == "/rgb.jpg":
                    r = h.state.rgb
                    if not r:
                        self._send(204, b"", "image/jpeg")
                    else:
                        self._send(200, r["jpeg"], "image/jpeg")
                elif path == "/rgb.mjpg":
                    self._mjpeg()
                elif path in ("/stereo/L.jpg", "/stereo/R.jpg"):
                    self._stereo(path[-5])
                else:
                    self._send(404, b"no", "text/plain")
            except (BrokenPipeError, ConnectionResetError):
                pass

        def _stereo(self, eye: str):
            s = h.state.stereo
            if not s or eye not in s["planes"] or cv2 is None:
                self._send(204, b"", "image/jpeg")
                return
            key = (eye, s["cb_index"])
            cache = getattr(h, "_st_cache", {})
            jpg = cache.get(key)
            if jpg is None:
                img = np.frombuffer(s["planes"][eye], np.uint8).reshape(s["h"], s["w"])
                ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 75])
                jpg = buf.tobytes() if ok else b""
                cache = {k: v for k, v in cache.items() if k[1] >= s["cb_index"] - 2}
                cache[key] = jpg
                h._st_cache = cache
            self._send(200, jpg, "image/jpeg", {"X-Frame-Index": str(s["cb_index"])})

        def _mjpeg(self):
            q: "queue.Queue" = queue.Queue(maxsize=3)
            h.subscribers.append(q)
            try:
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                while h.running.is_set():
                    try:
                        jpg = q.get(timeout=2.0)
                    except queue.Empty:
                        continue
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpg))
                    self.wfile.write(jpg)
                    self.wfile.write(b"\r\n")
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            finally:
                if q in h.subscribers:
                    h.subscribers.remove(q)

        def do_POST(self):
            if self.path != "/api/ctl":
                self._send(404, b"no", "text/plain")
                return
            n = int(self.headers.get("Content-Length", 0))
            try:
                req = json.loads(self.rfile.read(n) or b"{}")
            except ValueError:
                self._send(400, b"json", "text/plain")
                return
            res = {"ok": True}
            ctrl = {}
            if "sources" in req:
                m = 0
                for name in req["sources"]:
                    m |= wire.SRC_NAMES.get(name, 0)
                ctrl["sources"] = m
            for k in ("stereo_div", "rgb_div", "stereo_mask", "burst_s"):
                if k in req:
                    ctrl[k] = req[k]
            if req.get("burst_now"):
                ctrl["burst_now"] = 1
            if "spatial_fusion" in req:
                ctrl.update({"cmd": "spatial_fusion", "value": 1 if req["spatial_fusion"] else 0})
            if ctrl:
                res["ok"] = h.send_ctrl(ctrl)
                if "sources" in ctrl:
                    h.state.board_enabled = ctrl["sources"]
                for k in ("stereo_div", "rgb_div", "stereo_mask", "burst_s"):
                    if k in ctrl:
                        h.state.board_cfg[k] = ctrl[k]
            if "mark" in req:
                h.mark(str(req["mark"]))
            if "record" in req:
                if req["record"]:
                    d = h.start_recording(str(req.get("name", "")))
                    res["dir"] = str(d)
                else:
                    h.stop_recording()
            self._send(200, json.dumps(res).encode(), "application/json")

    return H


class Server:
    def __init__(self, h: "hubmod.Hub", host: str = "127.0.0.1", port: int = 8765):
        self.httpd = ThreadingHTTPServer((host, port), make_handler(h))
        self.httpd.daemon_threads = True
        self.url = f"http://{host}:{port}/"

    def start(self):
        threading.Thread(target=self.httpd.serve_forever, daemon=True, name="diag-http").start()

    def stop(self):
        self.httpd.shutdown()

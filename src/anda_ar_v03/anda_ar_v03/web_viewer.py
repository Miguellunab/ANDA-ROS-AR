"""Visor web ligero (HTTP + MJPEG + control UDP) para ANDA V0.3.3 en UNO Q."""

from __future__ import annotations

import argparse
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import socket
import threading
import time
from typing import Any, Callable, Dict, Optional

V033_WEB_PARAMS = [
    ("spacing", "Separacion (m)", 0.02, "m"),
    ("width", "Ancho linea (m)", 0.05, "m"),
    ("thickness", "Grosor (cm)", 0.25, "cm"),
    ("max_lines", "Max lineas", 1.0, ""),
    ("min_dist", "Dist min (m)", 0.02, "m"),
    ("gaze_enter", "Mirada ON (deg)", 1.0, "deg"),
    ("gaze_exit", "Mirada OFF (deg)", 1.0, "deg"),
    ("eye_height", "Altura P (m)", 0.02, "m"),
    ("pitch_offset", "Pitch Opt (deg)", 0.5, "deg"),
    ("hfov", "HFOV Opt (deg)", 0.5, "deg"),
]

_INDEX_HTML = """<!DOCTYPE html>
<html lang="es">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>ANDA V0.3.3 — Visor UNO Q</title>
<style>
  :root { --bg:#0d1117; --card:#161b22; --bd:#30363d; --fg:#e6edf3; --mut:#8b949e; --acc:#2f81f7; --ok:#3fb950; --warn:#d29922; --err:#f85149; }
  body { margin:0; font-family: ui-sans-serif, system-ui, -apple-system, sans-serif; background:var(--bg); color:var(--fg); }
  header { display:flex; flex-wrap:wrap; justify-content:space-between; align-items:center; padding:10px 16px; background:var(--card); border-bottom:1px solid var(--bd); gap:8px; }
  header h1 { font-size:15px; margin:0; color:#79c0ff; }
  .pill { padding:4px 10px; border-radius:999px; font-size:12px; font-weight:600; border:1px solid var(--bd); background:#0d1117; }
  .wrap { display:grid; grid-template-columns: minmax(320px, 1fr) 390px; gap:12px; padding:12px; }
  @media (max-width: 980px) { .wrap { grid-template-columns: 1fr; } }
  .panel { background:var(--card); border:1px solid var(--bd); border-radius:8px; padding:10px; }
  .stream-box { position:relative; background:#050709; border-radius:6px; overflow:hidden; min-height:240px; display:flex; align-items:center; justify-content:center; }
  .stream-box img { width:100%; height:auto; display:block; }
  .no-stream { color:var(--mut); font-size:13px; text-align:center; padding:24px; }
  .grid-btn { display:grid; grid-template-columns: repeat(3, 1fr); gap:6px; margin-bottom:10px; }
  button { background:#21262d; color:var(--fg); border:1px solid var(--bd); border-radius:6px; padding:7px 8px; font-size:12px; cursor:pointer; }
  button:hover { border-color:var(--acc); }
  button.active { background:#132a45; border-color:#58a6ff; color:#79c0ff; font-weight:600; }
  button.ok { background:#122d1b; border-color:var(--ok); color:#7ee787; }
  button.danger { background:#351618; border-color:var(--err); color:#ffa198; }
  .params { display:grid; grid-template-columns: 1fr 1fr; gap:6px; }
  .pcard { background:#0d1117; border:1px solid var(--bd); border-radius:6px; padding:6px 8px; }
  .prow { display:flex; justify-content:space-between; align-items:center; font-size:12px; margin-bottom:4px; }
  .pval { font-family:monospace; color:#7ee787; }
  .pbtns { display:flex; gap:6px; }
  .pbtns button { flex:1; padding:4px; font-weight:700; }
  .kv { font-family:monospace; font-size:12px; line-height:1.55; color:#c9d1d9; white-space:pre-wrap; }
  h2 { font-size:12px; text-transform:uppercase; letter-spacing:.05em; color:var(--mut); margin:4px 0 8px; }
</style>
</head>
<body>
<header>
  <h1>ANDA V0.3.3 Preview — Arduino UNO Q Dev Viewer</h1>
  <div style="display:flex;gap:8px;align-items:center;">
    <span id="badge-mode" class="pill">Modo: --</span>
    <span id="badge-state" class="pill">Estado: --</span>
    <span id="badge-perf" class="pill">FPS: --</span>
  </div>
</header>
<div class="wrap">
  <div class="panel">
    <h2>Vista en vivo / Dashboard</h2>
    <div class="stream-box">
      <img id="stream" src="/stream.mjpg" alt="Stream ANDA" onerror="this.style.display='none';document.getElementById('nostream').style.display='block';" onload="this.style.display='block';document.getElementById('nostream').style.display='none';">
      <div id="nostream" class="no-stream" style="display:none;">Sin flujo de imagen (modo ECO o sin camara RGB). Los controles y metricas siguen activos.</div>
    </div>
    <h2 style="margin-top:10px;">Telemetria y Rendimiento</h2>
    <div id="kv" class="kv">Cargando estado...</div>
  </div>
  <div class="panel">
    <h2>Modos de Rumbo y Opciones</h2>
    <div class="grid-btn">
      <button id="btn-hybrid" onclick="sendCmd({cmd:'set_heading_mode',mode:'hybrid_preview'})">Hibrido</button>
      <button id="btn-stable" onclick="sendCmd({cmd:'set_heading_mode',mode:'move_aligned'})">Estable</button>
      <button id="btn-locked" onclick="sendCmd({cmd:'set_heading_mode',mode:'locked'})">Bloqueado</button>
      <button id="btn-prox" onclick="sendCmd({cmd:'toggle_near_proximity'})">Proximidad</button>
      <button id="btn-gaze" onclick="sendCmd({cmd:'toggle_down_gaze'})">Mirada Abajo</button>
      <button id="btn-filt" onclick="sendCmd({cmd:'toggle_motion_filter_mode'})">Filtro</button>
      <button onclick="sendCmd({cmd:'calibrate_floor'})">Calib. Suelo</button>
      <button onclick="sendCmd({cmd:'recenter'})">Recentrar</button>
      <button onclick="sendCmd({cmd:'toggle_grid'})">Rejilla</button>
      <button id="btn-rec" onclick="sendCmd({cmd:'toggle_record'})">Grabar</button>
      <button onclick="sendCmd({cmd:'mark_incident'})">Incidencia</button>
      <button class="ok" onclick="sendCmd({cmd:'save_calibration'})">Guardar YAML</button>
    </div>
    <h2>Parametros V0.3.3</h2>
    <div id="params" class="params"></div>
    <div style="display:flex;gap:8px;margin-top:10px;">
      <button style="flex:1;" onclick="sendCmd({cmd:'save_config_copy'})">Guardar Copia</button>
      <button style="flex:1;" onclick="sendCmd({cmd:'reset_vio'})">Reset VIO</button>
      <button class="danger" style="flex:1;" onclick="sendCmd({cmd:'quit'})">Detener ANDA</button>
    </div>
  </div>
</div>
<script>
const PARAMS = __PARAMS_JSON__;
const pDiv = document.getElementById('params');
PARAMS.forEach(([key, label, step, unit]) => {
  const c = document.createElement('div');
  c.className = 'pcard';
  c.innerHTML = `<div class="prow"><span>${label}</span><span class="pval" id="val-${key}">--</span></div>` +
    `<div class="pbtns">` +
    `<button onclick="sendCmd({cmd:'adjust_param',param:'${key}',delta:${-step}})">-</button>` +
    `<button onclick="sendCmd({cmd:'adjust_param',param:'${key}',delta:${step}})">+</button>` +
    `</div>`;
  pDiv.appendChild(c);
});

async function sendCmd(payload) {
  try {
    await fetch('/cmd', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify(payload)
    });
    setTimeout(pollStatus, 80);
  } catch (e) {}
}

async function pollStatus() {
  try {
    const r = await fetch('/status.json', {cache: 'no-store'});
    if (!r.ok) return;
    const d = await r.json();
    const st = d.status || {};
    const nat = d.native || {};
    const core = d.core || {};
    const prm = d.params || {};

    const hmode = st.heading_mode || core.heading_mode || '--';
    document.getElementById('badge-mode').textContent = 'Modo: ' + hmode;
    document.getElementById('badge-state').textContent = 'Estado: ' + (st.state_code || st.state || core.state_code || '--');
    const fps = nat.render_fps !== undefined ? nat.render_fps.toFixed(1) : '--';
    const planHz = core.plan_hz !== undefined ? core.plan_hz.toFixed(1) : '--';
    document.getElementById('badge-perf').textContent = `Render ${fps} FPS | Core ${planHz} Hz`;

    document.getElementById('btn-hybrid').className = hmode === 'hybrid_preview' ? 'active' : '';
    document.getElementById('btn-stable').className = hmode === 'move_aligned' ? 'active' : '';
    document.getElementById('btn-locked').className = hmode === 'locked' ? 'active' : '';

    const prox = st.near_proximity_enabled ?? core.near_proximity;
    document.getElementById('btn-prox').className = prox ? 'active' : '';
    document.getElementById('btn-prox').textContent = 'Prox: ' + (prox === undefined ? '--' : (prox ? 'ON' : 'OFF'));

    const gaze = st.gaze_gate_enabled ?? core.down_gaze_enabled;
    document.getElementById('btn-gaze').className = gaze ? 'active' : '';
    document.getElementById('btn-gaze').textContent = 'Mirada: ' + (gaze === undefined ? '--' : (gaze ? 'ON' : 'OFF'));

    const filt = st.motion_filter_rate_mode || core.motion_filter_mode || '--';
    document.getElementById('btn-filt').textContent = 'Filtro: ' + filt;

    Object.entries(prm).forEach(([k, v]) => {
      const el = document.getElementById('val-' + k);
      if (el && v !== null && v !== undefined) el.textContent = v;
    });

    const vspd = nat.pose_speed_mps !== undefined ? Number(nat.pose_speed_mps).toFixed(2) + 'm/s' : '--';
    const vdrift = nat.vio_drift_suspect ? 'ALERTA DRIFT' : ('ok (' + (nat.vio_drift_events ?? 0) + ')');
    const lines = [
      `Runtime     : ${core.runtime || '--'} | Motor: ${st.motion_state || core.motion_state || '--'} | 6DoF=${st.pose_status === 0 ? 'OK' : (st.pose_status !== undefined ? 'LOST' : '--')}`,
      `Visibles    : ${st.glasses_visible_lines ?? core.visible_lines ?? '--'} / ${st.world_lines ?? core.world_lines ?? '--'} | Dist=${st.total_distance_m !== undefined ? Number(st.total_distance_m).toFixed(2)+'m' : '--'}`,
      `Filtro/Hz   : eff=${core.effective_motion_hz ?? st.effective_motion_hz ?? '--'} Hz | plan_ms=${core.plan_ms_med ?? '--'} (p95=${core.plan_ms_p95 ?? '--'})`,
      `Nativo GL   : ${nat.gl_renderer || '--'} (${nat.video_driver || '--'} ${nat.width || '?'}x${nat.height || '?'})`,
      `Pose/IMU/RGB: pose=${nat.pose_hz ?? '--'}Hz | imu=${nat.imu_hz ?? '--'}Hz | rgb=${nat.rgb_hz ?? '--'}Hz | drop=${nat.dropped_frames ?? '--'}`,
      `VIO Spd/Drf : ${vspd} | drift=${vdrift}`,
      `Latencias   : frame=${nat.frame_ms_avg ?? '--'}ms (p95=${nat.frame_ms_p95 ?? '--'}ms) | pose->render=${nat.pose_to_render_ms ?? '--'}ms`
    ];
    document.getElementById('kv').textContent = lines.join('\\n');
  } catch (e) {}
}
setInterval(pollStatus, 800);
pollStatus();
</script>
</body>
</html>
""".replace("__PARAMS_JSON__", json.dumps(V033_WEB_PARAMS))


def _read_json_if_exists(path_str: str) -> Dict[str, Any]:
    if not path_str:
        return {}
    p = Path(path_str)
    if not p.is_file():
        return {}
    try:
        data = json.loads(p.read_text(encoding="utf-8"))
        return data if isinstance(data, dict) else {}
    except Exception:
        return {}


class _QuietThreadingHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


class WebViewerServer:
    """Servidor HTTP + MJPEG ligero accesible localmente o desde otro PC en la red."""

    def __init__(
        self,
        host: str = "0.0.0.0",
        port: int = 8080,
        ctrl_udp_port: int = 50054,
        status_provider: Optional[Callable[[], Dict[str, Any]]] = None,
        on_cmd: Optional[Callable[[Dict[str, Any]], None]] = None,
        native_metrics_path: str = "",
        core_metrics_path: str = "",
    ) -> None:
        self.host = str(host)
        self.port = int(port)
        self.ctrl_udp_port = int(ctrl_udp_port)
        self.status_provider = status_provider
        self.on_cmd = on_cmd
        self.native_metrics_path = str(native_metrics_path)
        self.core_metrics_path = str(core_metrics_path)

        self._lock = threading.Lock()
        self._frame_cond = threading.Condition(self._lock)
        self._latest_jpeg: Optional[bytes] = None
        self._frame_seq: int = 0
        self._clients: int = 0
        self._stop_evt = threading.Event()
        self._udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._srv: Optional[_QuietThreadingHTTPServer] = None
        self._thread: Optional[threading.Thread] = None
        self.bound_port: int = self.port

    def has_stream_clients(self) -> bool:
        with self._lock:
            return self._clients > 0

    def update_frame_jpeg(self, jpeg_bytes: bytes) -> None:
        if not jpeg_bytes:
            return
        with self._frame_cond:
            self._latest_jpeg = bytes(jpeg_bytes)
            self._frame_seq += 1
            self._frame_cond.notify_all()

    def _dispatch_cmd(self, payload: Dict[str, Any]) -> None:
        if self.on_cmd is not None:
            self.on_cmd(payload)
            return
        raw = json.dumps(payload, separators=(",", ":")).encode("utf-8")
        self._udp_sock.sendto(raw, ("127.0.0.1", self.ctrl_udp_port))

    def _build_status_payload(self) -> Dict[str, Any]:
        base: Dict[str, Any] = {}
        if self.status_provider is not None:
            try:
                base = self.status_provider() or {}
            except Exception:
                base = {}
        nat = _read_json_if_exists(self.native_metrics_path)
        core = _read_json_if_exists(self.core_metrics_path)
        return {
            "status": base.get("status", base),
            "params": base.get("params", {}),
            "native": nat,
            "core": core,
        }

    def start(self) -> int:
        parent = self

        class Handler(BaseHTTPRequestHandler):
            protocol_version = "HTTP/1.1"

            def log_message(self, format: str, *args: Any) -> None:
                del format, args

            def _send_bytes(self, code: int, ctype: str, data: bytes) -> None:
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(data)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(data)

            def do_GET(self) -> None:
                path = self.path.split("?", 1)[0]
                if path in ("/", "/index.html"):
                    self._send_bytes(HTTPStatus.OK, "text/html; charset=utf-8", _INDEX_HTML.encode("utf-8"))
                    return
                if path == "/status.json":
                    body = json.dumps(parent._build_status_payload(), separators=(",", ":")).encode("utf-8")
                    self._send_bytes(HTTPStatus.OK, "application/json; charset=utf-8", body)
                    return
                if path == "/stream.mjpg":
                    with parent._lock:
                        if parent._latest_jpeg is None:
                            # Sin imagen disponible aun: esperar brevemente o responder 204/404 si se cierra
                            pass
                    self.send_response(HTTPStatus.OK)
                    self.send_header("Age", "0")
                    self.send_header("Cache-Control", "no-cache, private")
                    self.send_header("Pragma", "no-cache")
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                    self.end_headers()

                    with parent._lock:
                        parent._clients += 1
                    last_seq = -1
                    try:
                        while not parent._stop_evt.is_set():
                            with parent._frame_cond:
                                if parent._frame_seq == last_seq:
                                    parent._frame_cond.wait(timeout=0.5)
                                if parent._stop_evt.is_set():
                                    break
                                if parent._latest_jpeg is None or parent._frame_seq == last_seq:
                                    continue
                                jpg = parent._latest_jpeg
                                last_seq = parent._frame_seq
                            hdr = (
                                b"--frame\r\n"
                                b"Content-Type: image/jpeg\r\n"
                                + f"Content-Length: {len(jpg)}\r\n\r\n".encode("ascii")
                            )
                            self.wfile.write(hdr)
                            self.wfile.write(jpg)
                            self.wfile.write(b"\r\n")
                            self.wfile.flush()
                            time.sleep(0.05)
                    except (BrokenPipeError, ConnectionResetError, OSError):
                        pass
                    finally:
                        with parent._lock:
                            parent._clients = max(0, parent._clients - 1)
                    return
                self._send_bytes(HTTPStatus.NOT_FOUND, "text/plain", b"Not Found")

            def do_POST(self) -> None:
                path = self.path.split("?", 1)[0]
                if path != "/cmd":
                    self._send_bytes(HTTPStatus.NOT_FOUND, "text/plain", b"Not Found")
                    return
                length = int(self.headers.get("Content-Length", "0") or "0")
                if length <= 0 or length > 8192:
                    self._send_bytes(HTTPStatus.BAD_REQUEST, "application/json", b'{"ok":false}')
                    return
                raw = self.rfile.read(length)
                try:
                    data = json.loads(raw.decode("utf-8"))
                    if not isinstance(data, dict):
                        raise ValueError("expected json object")
                    parent._dispatch_cmd(data)
                except Exception:
                    self._send_bytes(HTTPStatus.BAD_REQUEST, "application/json", b'{"ok":false}')
                    return
                self._send_bytes(HTTPStatus.OK, "application/json", b'{"ok":true}')

        self._srv = _QuietThreadingHTTPServer((self.host, self.port), Handler)
        self.bound_port = int(self._srv.server_address[1])
        self._thread = threading.Thread(target=self._srv.serve_forever, name="anda-web-viewer", daemon=True)
        self._thread.start()
        return self.bound_port

    def stop(self) -> None:
        self._stop_evt.set()
        with self._frame_cond:
            self._frame_cond.notify_all()
        if self._srv is not None:
            self._srv.shutdown()
            self._srv.server_close()
            self._srv = None
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=1.5)
        self._udp_sock.close()


def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Visor Web ANDA V0.3.3 (HTTP/MJPEG + control UDP)")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--ctrl-udp-port", type=int, default=50054)
    parser.add_argument("--topic", default="/anda/v03/debug_image/compressed")
    parser.add_argument("--status-topic", default="/anda/v03/status")
    parser.add_argument("--no-ros2", action="store_true")
    parser.add_argument("--debug-jpg", default="")
    parser.add_argument("--native-metrics", default=os.environ.get("ANDA_NATIVE_METRICS_PATH", ""))
    parser.add_argument("--core-metrics", default=os.environ.get("ANDA_CORE_METRICS_PATH", ""))
    args = parser.parse_args(argv)

    ros_status_lock = threading.Lock()
    ros_status: Dict[str, Any] = {}

    server = WebViewerServer(
        host=args.host,
        port=args.port,
        ctrl_udp_port=args.ctrl_udp_port,
        status_provider=lambda: {"status": ros_status},
        native_metrics_path=args.native_metrics,
        core_metrics_path=args.core_metrics,
    )
    bound = server.start()
    print(f"ANDA Web Viewer escuchando en http://{args.host}:{bound}/ (UDP ctrl :{args.ctrl_udp_port})", flush=True)

    use_ros = not args.no_ros2
    rclpy_mod = None
    if use_ros:
        try:
            import rclpy
            from rclpy.node import Node
            from sensor_msgs.msg import CompressedImage
            from std_msgs.msg import String
            rclpy_mod = rclpy
        except ImportError:
            use_ros = False

    if use_ros and rclpy_mod is not None:
        rclpy_mod.init()

        class _BridgeNode(Node):  # type: ignore[misc]
            def __init__(self) -> None:
                super().__init__("anda_web_viewer_bridge")
                self.create_subscription(CompressedImage, args.topic, self._on_img, 2)
                self.create_subscription(String, args.status_topic, self._on_st, 2)

            def _on_img(self, msg: Any) -> None:
                server.update_frame_jpeg(bytes(msg.data))

            def _on_st(self, msg: Any) -> None:
                try:
                    d = json.loads(msg.data)
                    if isinstance(d, dict):
                        with ros_status_lock:
                            ros_status.clear()
                            ros_status.update(d)
                except Exception:
                    pass

        node = _BridgeNode()
        try:
            while rclpy_mod.ok():
                rclpy_mod.spin_once(node, timeout_sec=0.1)
        except KeyboardInterrupt:
            pass
        finally:
            node.destroy_node()
            if rclpy_mod.ok():
                rclpy_mod.shutdown()
            server.stop()
        return 0

    last_mtime = 0.0
    dbg_path = Path(args.debug_jpg) if args.debug_jpg else None
    try:
        while True:
            if dbg_path is not None and dbg_path.is_file():
                try:
                    st = dbg_path.stat()
                    if st.st_mtime > last_mtime:
                        server.update_frame_jpeg(dbg_path.read_bytes())
                        last_mtime = st.st_mtime
                except OSError:
                    pass
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        server.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

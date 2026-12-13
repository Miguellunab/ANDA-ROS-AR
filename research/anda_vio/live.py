#!/usr/bin/env python3
"""ANDA VIO en tiempo real: simulador de dispositivo -> motor, con visor web o banco de pruebas.

  live.py serve DATASET [--port 8765]                     visor en http://127.0.0.1:8765
  live.py bench DATASET SALIDA [fault=dark@40:5 ...]      mide latencia, CPU, precisión, líneas y recuperación

DATASET: secuencia EuRoC/TUM-VI (formato ASL) o export del grabador ANDA (sin calibración: sin pose).
Se ejecuta en el anfitrión (Podman + NumPy, p. ej. Cache/vio/metrics-env/bin/python)."""
import argparse
import base64
import bisect
import json
import os
import signal
import subprocess
import sys
import tempfile
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np

from evaluate import angle, evaluate, gt_rotations, rotations
from run import ECO, IMAGE, UNOQ, prepare_config
from metrics import rigid_align, series  # evaluate.py deja vio_lab en sys.path

HERE = Path(__file__).resolve().parent
SIM_ARGS = {"speed", "cam_delay_ms", "preview_hz", "duration", "fault"}  # el resto va al motor; yaml.CLAVE=V a OpenVINS
# v1 = motor de referencia (imagen :exp). v2 = mapa local de keyframes con relocalización (imagen :v2). v3 = imagen :v3.
PROFILES_LIVE = {"v1": ("localhost/anda-vio:exp", []), "v2": ("localhost/anda-vio:v2", ["reloc=1", "reloc_rinf=100"]),
                 # v3 = dos capas: odometría inmediata + mapa con consenso, enmascaramiento perceptivo y mapa persistente.
                 "v3": ("localhost/anda-vio:v3", ["reloc=1", "reloc_v3=1", "keep_map=1", "mask=1", "reloc_rinf=30"]),
                 # lite = el mismo motor y la misma capa de mapa v3 sobre el estimador ligero de lite_vio.h (sin OpenVINS en la odometría).
                 "lite": ("localhost/anda-vio:lite", ["backend=1", "reloc=1", "reloc_v3=1", "keep_map=1", "mask=1", "reloc_rinf=30"]),
                 # unoq = v3 (OpenVINS) con las optimizaciones de unoq/; misma imagen que lite.
                 "unoq": ("localhost/anda-vio:lite", ["reloc=1", "reloc_v3=1", "keep_map=1", "mask=1", "reloc_rinf=30"]),
                 # litedev = lite sobre la imagen de desarrollo :litedev (barridos sin tocar :lite).
                 "litedev": ("localhost/anda-vio:litedev", ["backend=1", "reloc=1", "reloc_v3=1", "keep_map=1", "mask=1", "reloc_rinf=30"])}


def quat_matrix(q):
    return rotations(np.asarray(q, float)[None])[0]


def detect_rig(dataset):
    d = Path(dataset)
    if (d / "events.jsonl").is_file():
        return None
    if (d / "mav0" / "mocap0").is_dir():
        return "tumvi"
    if (d / "mav0" / "state_groundtruth_estimate0").is_dir():
        return "euroc"
    raise SystemExit("Dataset no reconocido (se espera EuRoC, TUM-VI o export ANDA)")


class Reference:
    """Pose de referencia a partir del reloj del sensor. mocap en ASL; pose del SDK Carina en exports ANDA."""

    def __init__(self, dataset, rig):
        d = Path(dataset)
        self.kind = None
        if rig:
            name = "mocap0" if rig == "tumvi" else "state_groundtruth_estimate0"
            self.t, data = series(d / "mav0" / name / "data.csv", 7)
            self.p, self.q, self.kind = data[:, :3], data[:, 3:7], "referencia del dataset"
        else:
            rows = [json.loads(line) for line in (d / "events.jsonl").open() if '"pose_vio"' in line]
            rows = [r for r in rows if r.get("stream") == "pose_vio"]
            if rows:
                v = np.array([r["values"] for r in rows])  # GL: px,py,pz,qw,qx,qy,qz -> z arriba
                self.t = (np.array([r["sdk_time"] for r in rows]) * 1e9).astype(np.int64)
                self.p = np.stack([-v[:, 2], -v[:, 0], v[:, 1]], 1)
                self.q = np.stack([v[:, 3], -v[:, 6], -v[:, 4], v[:, 5]], 1)
                self.kind = "pose del SDK VITURE (no es verdad de terreno)"
        if self.kind:
            self.q = self.q.copy()
            flips = np.cumprod(np.r_[1, np.where(np.sum(self.q[1:] * self.q[:-1], 1) < 0, -1, 1)])
            self.q *= flips[:, None]

    def at(self, t):
        if not self.kind or t < self.t[0] or t > self.t[-1]:
            return None
        i = min(max(bisect.bisect_left(self.t, t), 1), len(self.t) - 1)
        if self.t[i] - self.t[i - 1] > 100_000_000:
            return None
        u = (t - self.t[i - 1]) / (self.t[i] - self.t[i - 1])
        q = self.q[i - 1] * (1 - u) + self.q[i] * u
        return self.p[i - 1] * (1 - u) + self.p[i] * u, q / np.linalg.norm(q)


class Floor:
    """Líneas en el suelo ancladas en el mundo estimado. El suelo se supone plano a `height` m bajo la cámara
    en el momento de anclar: no hay detección de suelo. Se re-ancla en cada época o tras 2 s sin seguimiento.
    v3: las líneas de un mundo se guardan; si ese mundo vuelve y el motor confirma el enganche al mapa (`lk`),
    reaparecen donde estaban en vez de re-anclarse (se espera hasta 3 s esa confirmación)."""

    def __init__(self, calib, reference, height=1.4):
        self.height, self.ref = height, reference
        self.R = np.array(calib["R"]).reshape(3, 3)  # IMU -> cámara
        self.pic = np.array(calib["p"])
        self.anchor, self.invalid_since, self.count = None, None, 0

    def update(self, pose):
        t = pose["t"] * 1e-9
        saved = self.__dict__.setdefault("saved", {})
        if not pose["valid"]:
            self.invalid_since = t if self.invalid_since is None else self.invalid_since
            if t - self.invalid_since > 2 and self.anchor:
                saved[self.anchor["e"]], self.anchor = self.anchor, None
                self.back_since = None
            return
        self.invalid_since = None
        if self.anchor and self.anchor["e"] == pose["e"]:
            return
        if self.anchor:
            saved[self.anchor["e"]], self.anchor = self.anchor, None
            self.back_since = None
        if pose["e"] in saved and "lk" in pose:
            if pose["lk"]:
                self.anchor = saved.pop(pose["e"])
                return
            self.back_since = self.__dict__.get("back_since") or t
            if t - self.back_since < 3:
                return
            del saved[pose["e"]]
        R, p = quat_matrix(pose["q"]), np.array(pose["p"])
        eye = p + R @ (-self.R.T @ self.pic)
        forward = R @ self.R.T[:, 2]
        forward[2] = 0
        if np.linalg.norm(forward) < 0.2:  # mirando al suelo o al techo: se toma el "arriba" de la imagen
            forward = -(R @ self.R.T[:, 1])
            forward[2] = 0
        forward /= np.linalg.norm(forward)
        left = np.cross([0, 0, 1], forward)
        base = eye - [0, 0, self.height]
        point = lambda x, y: (base + forward * x + left * y).round(4).tolist()
        lines = [[point(x / 4, side) for x in range(2, 25)] for side in (-0.4, 0.4)]
        lines += [[point(x, y / 10) for y in range(-4, 5)] for x in np.arange(1.0, 6.01, 0.5)]
        target = R.T @ (base + forward * 2 - p)  # punto a 2 m, en coordenadas IMU del instante de anclaje
        self.count += 1
        self.anchor = {"e": pose["e"], "n": self.count, "lines": lines, "target": target, "R": R, "p": p,
                       "gt": self.ref.at(pose["t"]) if self.ref else None}

    def compare(self, pose):
        """(pose fantasma según la referencia, error angular del punto anclado en grados)."""
        a = self.anchor
        now = self.ref.at(pose["t"]) if self.ref else None
        if not a or a["gt"] is None or now is None:
            return None, None
        (p0, q0), (p1, q1) = a["gt"], now
        R0, R1 = quat_matrix(q0), quat_matrix(q1)
        rel_R, rel_p = R0.T @ R1, R0.T @ (p1 - p0)
        ghost_R, ghost_p = a["R"] @ rel_R, a["p"] + a["R"] @ rel_p
        x_true = ghost_R.T @ (a["R"] @ a["target"] + a["p"] - ghost_p)
        x_est = quat_matrix(pose["q"]).T @ (a["R"] @ a["target"] + a["p"] - np.array(pose["p"]))
        cosine = x_true @ x_est / np.linalg.norm(x_true) / np.linalg.norm(x_est)
        return {"R": ghost_R.tolist(), "p": ghost_p.tolist()}, float(np.degrees(np.arccos(np.clip(cosine, -1, 1))))


class Session:
    """Contenedor con `anda_sim | anda_engine` y lectura de sus salidas."""

    def __init__(self, dataset, config, rig, sim_args, engine_args=(), core=None, preview=0):
        engine = "GLOG_minloglevel=3 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 " + (f"taskset -c {int(core)} " if core is not None else "")
        engine += "/opt/build/anda_engine " + ("/cfg/estimator_config.yaml" if rig else "-") + ' "$@"'
        script = f'n=$1; shift; sim=""; i=0; while [ $i -lt $n ]; do sim="$sim $1"; shift; i=$((i+1)); done; ' \
                 f"/opt/build/anda_sim /dataset preview_hz={float(preview)} $sim | {engine}"
        mounts = ["-v", f"{Path(dataset).resolve()}:/dataset:ro"] + (["-v", f"{config}:/cfg:ro"] if rig else [])
        self.name = f"anda-live-{os.getpid()}-{time.monotonic_ns()}"
        self.proc = subprocess.Popen(
            ["podman", "run", "--rm", "-i", "--name", self.name, "--log-driver", "none", "--network", "none", "--cap-drop", "ALL", "--security-opt",
             "label=disable", "--userns", "keep-id", *mounts, IMAGE, "sh", "-c", script, "sh",
             str(len(sim_args)), *sim_args, *engine_args],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, bufsize=1)
        self.errors = deque(maxlen=20)

    def close(self):
        """Pide al simulador que termine; si no responde, detiene su contenedor."""
        self.command("quit")
        try:
            self.proc.wait(5)
        except subprocess.TimeoutExpired:
            subprocess.run(["podman", "kill", self.name], capture_output=True)

    def command(self, text):
        try:
            self.proc.stdin.write(text.strip() + "\n")
            self.proc.stdin.flush()
        except (BrokenPipeError, ValueError):
            pass


class Live:
    def __init__(self, args, config, rig):
        self.args, self.config, self.rig = args, config, rig
        self.ref = Reference(args.dataset, rig)
        self.lock = threading.Lock()
        self.start()

    def start(self):
        self.pose, self.calib, self.floor, self.stats, self.end = None, None, None, {}, False
        self.history, self.path, self.refpath, self.image = deque(maxlen=600), [], [], None
        self.session = Session(self.args.dataset, self.config, self.rig, self.args.extra, self.args.engine,
                               core=self.args.core, preview=10)
        for target in (self.read_engine, self.read_sim):
            threading.Thread(target=target, args=(self.session,), daemon=True).start()

    def read_engine(self, session):
        last_path = 0
        for line in session.proc.stdout:
            try:
                m = json.loads(line)
            except ValueError:
                continue
            with self.lock:
                if session is not self.session:
                    return
                if m["k"] == "calib":
                    self.calib, self.floor = m, Floor(m, self.ref, self.args.height)
                elif m["k"] == "p":
                    self.pose = m
                    self.history.append(m)
                    if self.floor:
                        self.floor.update(m)
                    t = m["t"] * 1e-9
                    if t - last_path >= 0.1:
                        last_path = t
                        ref = self.ref.at(m["t"])
                        if m["valid"] or not self.rig:
                            if m["valid"]:
                                self.path.append((m["e"], m["p"]))
                            if ref:
                                self.refpath.append((m["e"], ref[0].tolist()))
                elif m["k"] == "s":
                    self.stats = m
                elif m["k"] == "end":
                    self.end = True

    def read_sim(self, session):
        for line in session.proc.stderr:
            if not line.startswith("PREVIEW "):
                session.errors.append(line.strip())
                continue
            parts = line.split()
            if len(parts) != 3 or len(parts[2]) % 4:  # línea mezclada con otro mensaje
                continue
            _, t, jpeg = parts
            with self.lock:
                if session is self.session:
                    self.image = (int(t), jpeg)

    def snapshot(self, last_image):
        with self.lock:
            out = {"pose": self.pose, "stats": self.stats, "end": self.end, "calib": self.calib,
                   "reference": self.ref.kind, "alive": self.session.proc.poll() is None,
                   "error": "\n".join(self.session.errors) if self.session.proc.poll() not in (None, 0) else ""}
            epoch = self.pose["e"] if self.pose else 0
            path = [p for e, p in self.path if e == epoch]
            ref = [p for e, p in self.refpath if e == epoch]
            if self.rig and len(path) > 20 and len(path) == len(ref):  # referencia alineada al marco estimado
                ref = rigid_align(np.array(ref), np.array(path)).tolist()
            elif self.rig:
                ref = []
            out["path"], out["refpath"] = path[::max(1, len(path) // 600)], ref[::max(1, len(ref) // 600)]
            if self.floor and self.floor.anchor:
                out["anchor"] = {"n": self.floor.anchor["n"], "lines": self.floor.anchor["lines"]}
            if self.image and self.image[0] != last_image:
                t = self.image[0]
                at = min(self.history, key=lambda p: abs(p["t"] - t), default=None)
                out["image"] = {"t": t, "jpeg": self.image[1], "pose": at}
                if at and self.floor and self.floor.anchor and at["valid"]:
                    out["image"]["ghost"], out["image"]["line_error_deg"] = self.floor.compare(at)
            return out


def serve(args, config, rig):
    live = Live(args, config, rig)

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def reply(self, code, kind, body):
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == "/":
                return self.reply(200, "text/html; charset=utf-8", (HERE / "viewer.html").read_bytes())
            if self.path == "/state":
                return self.reply(200, "application/json", json.dumps(live.snapshot(None)).encode())
            if self.path != "/events":
                return self.reply(404, "text/plain", b"no")
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            last, sent_calib = None, False
            try:
                while True:
                    data = live.snapshot(last)
                    if "image" in data:
                        last = data["image"]["t"]
                    self.wfile.write(f"data: {json.dumps(data)}\n\n".encode())
                    self.wfile.flush()
                    time.sleep(1 / 30)
            except OSError:
                pass

        def do_POST(self):
            # Solo órdenes del propio visor: otra página abierta en el navegador no puede mandarlas.
            if self.headers.get("X-Anda") != "1":
                return self.reply(403, "text/plain", b"no")
            text = self.rfile.read(int(self.headers.get("Content-Length", 0))).decode()
            word = text.split()
            if not word:
                return self.reply(400, "text/plain", b"vacio")
            if word[0] == "restart":
                old = live.session
                with live.lock:
                    live.start()
                old.close()
            elif word[0] == "height":
                live.args.height = float(word[1])
                with live.lock:
                    if live.floor:
                        live.floor.height, live.floor.anchor = live.args.height, None
            elif word[0] in ("dark", "nocam", "noimu", "unplug"):
                live.session.command(f"{word[0]} {float(word[1])}")
            else:
                return self.reply(400, "text/plain", b"orden desconocida")
            self.reply(200, "text/plain", b"ok")

    server = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    for name in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(name, signal.default_int_handler)
    print(f"Visor en http://127.0.0.1:{args.port}  (Ctrl+C para salir)", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        live.session.close()


def bench(args, config, rig):
    out = Path(args.output).resolve()
    out.mkdir(parents=True, exist_ok=True)
    ref = Reference(args.dataset, rig)
    session = Session(args.dataset, config, rig, args.extra, args.engine, core=args.core)
    threading.Thread(target=lambda: session.errors.extend(session.proc.stderr), daemon=True).start()
    poses, status, end, floor, errors = [], [], None, None, []
    with (out / "engine.jsonl").open("w") as raw:
        for line in session.proc.stdout:
            if not line.startswith("{"):
                continue
            raw.write(line)
            m = json.loads(line)
            if m["k"] == "p":
                poses.append(m)
            elif m["k"] == "s":
                status.append(m)
            elif m["k"] == "calib":
                floor = Floor(m, ref)
            elif m["k"] == "end":
                end = m
    session.proc.wait()
    if not end or not poses:
        raise SystemExit("La corrida no terminó:\n" + "".join(session.errors))
    anchors = []
    for i, pose in enumerate(poses):
        if floor:
            floor.update(pose)
            if floor.anchor and floor.anchor["n"] > len(anchors):
                anchors.append(pose["t"])
            if floor.anchor and pose["valid"] and i % 10 == 0:
                error = floor.compare(pose)[1]
                if error is not None:
                    errors.append(error)
    with (out / "trajectory.csv").open("w") as f:
        f.write("# t_ns,p_x,p_y,p_z,q_w,q_x,q_y,q_z,valid\n")
        for p in poses:
            f.write(",".join(map(str, [p["t"], *p["p"], *p["q"], p["valid"]])) + "\n")
    lat = np.array([p["lat"] for p in poses])
    age = np.array([p["age"] for p in poses if p["valid"]])
    cpu = np.array([s["cpu"] for s in status])
    t0 = poses[0]["t"]
    result = {"duration_s": end["duration_s"], "wall_s": end["wall_s"], "imu": end["imu"], "poses": end["poses"],
              "pose_hz": end["poses"] / end["duration_s"], "visual_hz": end["updates"] / end["duration_s"],
              "frames": end["frames"], "frames_dropped": end["frames_dropped"],
              "cpu_pct_core": 100 * end["cpu_s"] / end["duration_s"],
              "cpu_pct_core_1s_max": float(cpu.max()) if len(cpu) else None, "rss_mib": end["peak_rss_kib"] / 1024,
              "pose_latency_ms": {k: float(np.percentile(lat, v)) for k, v in (("p50", 50), ("p99", 99), ("max", 100))},
              "correction_age_ms": {k: float(np.percentile(age, v)) for k, v in (("p50", 50), ("p99", 99))} if len(age) else None,
              "update_ms": {"p50": end["update_ms_p50"], "p95": end["update_ms_p95"]},
              "first_valid_s": end["first_valid_s"], "resets": end["resets"], "imu_gaps": end["imu_gaps"],
              "anchors_at_s": [round((a - t0) * 1e-9, 2) for a in anchors]}
    if errors:
        result["floor_line_error_deg"] = {"p50": float(np.median(errors)), "p95": float(np.percentile(errors, 95)),
                                          "max": float(max(errors))}
    # Tramos sin pose válida tras la primera: cuándo cae y cuándo vuelve (s desde el inicio).
    outages, down, started = [], None, False
    for p in poses:
        t = (p["t"] - t0) * 1e-9
        if p["valid"]:
            if down is not None:
                outages.append([round(down, 2), round(t, 2)])
            down, started = None, True
        elif started and down is None:
            down = t
    if down is not None:
        outages.append([round(down, 2), None])
    result["outages_s"] = outages
    after = [p["valid"] for p in poses if p["t"] - t0 >= end["first_valid_s"] * 1e9] if end["first_valid_s"] >= 0 else []
    result["valid_pct_after_first"] = 100 * sum(after) / len(after) if after else 0.0
    if rig and not end["resets"]:  # tras un reinicio cambia el marco: ATE global no tiene sentido
        (out / "stats.txt").write_text("".join(f"{k}={v}\n" for k, v in {
            "duration_s": end["duration_s"], "updates": end["updates"], "cpu_vision_s": end["cpu_vision_s"],
            "cpu_imu_s": end["cpu_s"] - end["cpu_vision_s"], "cpu_decode_s": 0,
            "first_valid_s": end["first_valid_s"], "update_ms_p95": end["update_ms_p95"]}.items()))
        (out / "time.txt").write_text(f"peak_rss_kib={end['peak_rss_kib']}\n")
        full = evaluate(args.dataset, out)
        result["accuracy"] = {k: full[k] for k in ("ate_m", "ori_deg", "tilt_deg", "drift_1s_p95_m", "jump_p99_mm",
                                                   "jump_max_mm", "valid_pct") if k in full}
    if rig and floor:
        from anchor_metrics import analyze
        result["anchor"] = analyze(args.dataset, out / "engine.jsonl")
    (out / "result.json").write_text(json.dumps(result, indent=1))
    print(json.dumps(result, indent=1))


def main():
    cli = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    cli.add_argument("mode", choices=("serve", "bench"))
    cli.add_argument("dataset")
    cli.add_argument("output", nargs="?")
    cli.add_argument("--port", type=int, default=8765)
    cli.add_argument("--core", type=int, help="fija el motor a un núcleo")
    cli.add_argument("--profile", choices=list(PROFILES_LIVE), default="lite", help="lite: estimador ligero con la capa de mapa de v3 (por defecto); v3 y unoq: OpenVINS con la misma capa de mapa (alternativa); v2 y v1: referencias")
    cli.add_argument("--height", type=float, default=1.4, help="altura supuesta de la cámara sobre el suelo (m)")
    args, extra = cli.parse_known_args()
    if args.output and "=" in args.output:
        extra.insert(0, args.output)
        args.output = None
    bad = [x for x in extra if "=" not in x or any(c.lower() not in "abcdefghijklmnopqrstuvwxyz_=@:.0123456789" for c in x)]
    if bad or (args.mode == "bench" and not args.output):
        cli.error(f"argumentos no válidos: {bad}" if bad else "bench necesita SALIDA")
    key = lambda x: x.split("=")[0]
    args.extra = [x for x in extra if key(x) in SIM_ARGS]
    args.yaml = {key(x)[5:]: x.split("=", 1)[1] for x in extra if key(x).startswith("yaml.")}
    image, preset = PROFILES_LIVE[args.profile]
    global IMAGE
    IMAGE = os.environ.get("ANDA_VIO_IMAGE", image)
    args.engine = preset + [x for x in extra if key(x) not in SIM_ARGS and not key(x).startswith("yaml.")]
    rig = detect_rig(args.dataset)
    with tempfile.TemporaryDirectory(prefix="anda-live-") as tmp:
        config = Path(tmp) / "config"
        if rig:
            prepare_config(rig, {**(UNOQ if args.profile == "unoq" else ECO), **args.yaml}, config)
        (serve if args.mode == "serve" else bench)(args, config, rig)


if __name__ == "__main__":
    main()

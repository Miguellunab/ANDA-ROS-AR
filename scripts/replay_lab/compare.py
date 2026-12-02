"""Ejecuta el launch de V0.2 en un dominio ROS dedicado para cada comparación."""

import hashlib
import os
import platform
import signal
import subprocess
import time
from contextlib import contextmanager
from pathlib import Path

import cv2
from ament_index_python.packages import PackageNotFoundError, get_package_prefix
from cv_bridge import CvBridge

from .bag import IMAGE, Playback, replay_node, spin_until
from .metrics import Samples
from .report import export_comparison, export_frames

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_MODEL = ROOT / "models/segformer-b0-ade20k-int8.onnx"
PROFILES = ("pc", "pi4", "quality")


def file_hash(path):
    with path.open("rb") as file:
        return hashlib.file_digest(file, "sha256").hexdigest()


def build_info():
    info = {"platform": platform.platform(), "machine": platform.machine()}
    for name, arguments in (
        ("commit", ["rev-parse", "HEAD"]),
        ("changes", ["status", "--short", "--untracked-files=no"]),
    ):
        env_name = f"ANDA_REPLAY_GIT_{name.upper()}"
        if env_name in os.environ:
            info[name] = os.environ[env_name]
        else:
            try:
                result = subprocess.run(["git", "-C", ROOT, *arguments], capture_output=True, text=True)
            except FileNotFoundError:
                info[name] = None
            else:
                info[name] = result.stdout.strip() if result.returncode == 0 else None
    try:
        info["pipeline_prefix"] = get_package_prefix("anda_ar_v02")
    except PackageNotFoundError as exc:
        raise RuntimeError("Compila anda_ar_v02 y carga el setup del workspace antes de comparar.") from exc
    return info


@contextmanager
def launch_pipeline(command, environment, log_path):
    with log_path.open("w") as log:
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                   env=environment, start_new_session=True)
        try:
            yield process
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()


class AugmentedVideo:
    def __init__(self, path, fps):
        self.path = path
        self.fps = fps
        self.bridge = CvBridge()
        self.writer = None
        self.size = None
        self.frames = 0

    def write(self, message):
        bgr = self.bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
        size = (message.width, message.height)
        if self.writer is None:
            self.size = size
            self.writer = cv2.VideoWriter(str(self.path), cv2.VideoWriter_fourcc(*"MJPG"), self.fps, size)
            if not self.writer.isOpened():
                raise RuntimeError(f"No se pudo abrir {self.path} con OpenCV/MJPG.")
        if size != self.size:
            raise ValueError("El vídeo aumentado requiere una resolución constante.")
        self.writer.write(bgr)
        self.frames += 1

    def close(self):
        if self.writer is not None:
            self.writer.release()


def run_profile(args, topics, profile, model, info, environment, fps):
    output = args.out / profile
    output.mkdir()
    command = [
        "ros2", "launch", "anda_ar_v02", "anda_v02.launch.py", f"profile:={profile}",
        "start_camera:=false", "gui:=false", f"model_path:={model}", *args.launch_arg,
    ]
    if args.reference_geometry:
        command.append("reference_geometry:=true")
    result = {
        "label": profile, "profile": profile, "command": command, "build": info, "summary": {},
    }
    video = AugmentedVideo(output / "augmented.avi", fps) if args.video else None
    try:
        with replay_node(args.domain) as node:
            playback = Playback(node, args.bag, topics)
            reader = playback.open()
            samples = Samples(node, video)
            with launch_pipeline(command, environment, output / "launch.log") as process:
                def check():
                    if (code := process.poll()) is not None:
                        raise RuntimeError(f"El launch terminó (código {code}). Revisa {output / 'launch.log'}.")

                playback.wait_for_camera_consumers(2, args.wait, check)
                deadline = time.monotonic() + args.wait
                while not samples.ready():
                    check()
                    if time.monotonic() >= deadline:
                        raise RuntimeError(f"Faltan salidas ROS de ANDA. Revisa {output / 'launch.log'}.")
                    spin_until(node, time.monotonic() + 0.1)

                playback.run(reader, args.rate, samples.on_input, check)
                spin_until(node, time.monotonic() + args.drain, check)
                check()
                rows, summary = samples.results()
                result["summary"] = summary
                export_frames(output / "frames.csv", rows)
                if not all(summary[key] for key in ("perception_matched_frames", "v02_matched_frames",
                                                    "augmented_latency_samples")):
                    raise RuntimeError(f"Faltan muestras asociadas de ANDA. Revisa {output / 'launch.log'}.")
    except (RuntimeError, ValueError, OSError) as exc:
        result["error"] = str(exc)
    finally:
        if video is not None:
            video.close()
            result["summary"].update(video_frames=video.frames, video_fps=fps)
    return result


def compare(args, topics):
    if len(set(args.profiles)) != len(args.profiles):
        raise ValueError("Indica cada perfil una sola vez.")
    for override in args.launch_arg:
        name, separator, _ = override.partition(":=")
        if not separator or not name or name in {"profile", "gui", "start_camera", "model_path", "reference_geometry"}:
            raise ValueError(f"Argumento de launch no permitido: {override}")
    model = args.model.resolve()
    info = {
        **build_info(), "model_sha256": file_hash(model), "video": args.video, "drain_s": args.drain,
        "reference_geometry": args.reference_geometry,
    }
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    environment = {**os.environ, "ROS_DOMAIN_ID": str(args.domain)}
    with replay_node(args.domain) as node:
        spin_until(node, time.monotonic() + 0.5)
        exclusive = {stream.topic for stream in topics.values()} | {
            "/anda/image_augmented", "/anda/perception_metrics", "/anda/v02_metrics", "/anda/semantic_mask",
        }
        if any(node.count_publishers(topic) or node.count_subscribers(topic) for topic in exclusive):
            raise RuntimeError(f"El dominio {args.domain} contiene actividad de ANDA. Selecciona otro con --domain.")
        reader = Playback(node, args.bag, topics).open()
        try:
            metadata = reader.get_metadata()
        finally:
            reader.close()
    bag_root = args.bag if args.bag.is_dir() else args.bag.parent
    recording = {
        "storage_sha256": [file_hash(bag_root / path) for path in metadata.relative_file_paths],
        "topics": {stream.option: name for name, stream in topics.items()},
        "rate": args.rate,
    }
    image_topic = next(name for name, stream in topics.items() if stream == IMAGE)
    frames = next(topic.message_count for topic in metadata.topics_with_message_count
                  if topic.topic_metadata.name == image_topic)
    seconds = metadata.duration.nanoseconds / 1e9
    fps = args.video_fps or ((frames - 1) / seconds * args.rate if frames > 1 and seconds > 0 else 12.0)
    args.out.mkdir(parents=True)
    runs = []
    for profile in args.profiles:
        print(f"Comparando {profile}…", flush=True)
        run = run_profile(args, topics, profile, model, info, environment, fps)
        runs.append(run)
        export_comparison(args.out, recording, runs)
        if error := run.get("error"):
            print(f"  {error}", flush=True)
    print(f"Informe: {args.out / 'report.md'}")
    return int(any(run.get("error") for run in runs))

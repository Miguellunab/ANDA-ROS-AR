#!/usr/bin/env python3
"""Captura exclusiva de la UVC frontal de VITURE (0c45:636b)."""

import argparse
from collections import deque
from dataclasses import dataclass
import json
from pathlib import Path
import statistics
import subprocess
import time


VID_PID = "0c45:636b"
DEVICE_ROOT = Path("/dev/v4l")


def camera_devices():
    """Prefiere by-id; by-path identifica la unidad por puerto cuando falta serial."""
    devices = {}
    for directory in ("by-id", "by-path"):
        for alias in sorted((DEVICE_ROOT / directory).glob("*")):
            if not alias.is_symlink() or not alias.exists():
                continue
            target = alias.resolve()
            if target.parent != Path("/dev") or not target.name.startswith("video"):
                continue
            if target in devices:
                continue
            query = subprocess.run(
                ["udevadm", "info", "--query=property", "--name", str(target)],
                capture_output=True, text=True, check=False,
            )
            props = dict(line.split("=", 1) for line in query.stdout.splitlines() if "=" in line)
            identity = f"{props.get('ID_VENDOR_ID')}:{props.get('ID_MODEL_ID')}"
            if identity.lower() == VID_PID and "capture" in props.get("ID_V4L_CAPABILITIES", "").split(":"):
                devices[target] = alias
    return tuple(devices.values())


def select_device(requested):
    devices = camera_devices()
    if not devices:
        raise RuntimeError(f"UVC frontal {VID_PID} ausente. Comprueba la conexión de datos USB.")
    if requested:
        path = Path(requested)
        if (path.parent in (DEVICE_ROOT / "by-id", DEVICE_ROOT / "by-path")
                and path.is_symlink() and path.resolve() in {d.resolve() for d in devices}):
            return path
        raise RuntimeError("El alias indicado no corresponde a un nodo de captura UVC frontal.")
    if len(devices) > 1:
        raise RuntimeError("Selecciona un alias con --device: " + ", ".join(map(str, devices)))
    return devices[0]


@dataclass(frozen=True)
class Frame:
    data: bytes
    width: int
    height: int
    stride: int | None
    pts_ns: int | None
    arrival_monotonic_ns: int
    pipeline_age_ns: int | None


class Capture:
    """Buzón de un frame. Un consumidor espera o consulta sin acumular trabajo."""

    def __init__(self, device, size, fps, process_width=None, *, rgb=False):
        self.device = select_device(device)
        import gi
        gi.require_version("Gst", "1.0")
        gi.require_version("GstVideo", "1.0")
        from gi.repository import Gst, GstVideo

        self.gst, self.video = Gst, GstVideo
        Gst.init(None)
        width, height = size
        stages = [
            "v4l2src name=front io-mode=mmap",
            f"image/jpeg,width={width},height={height},framerate={fps}/1",
        ]
        if rgb or process_width is not None:
            process_width = width if process_width is None else process_width
            if not 0 < process_width <= width or width % process_width or height % (width // process_width):
                raise ValueError("El ancho debe dividir el ancho nativo con el mismo factor entero en ambos ejes.")
            process_height = height // (width // process_width)
            stages += [
                "queue max-size-buffers=1 max-size-bytes=0 max-size-time=0 leaky=downstream",
                "jpegdec", "videoscale method=bilinear", "videoconvert",
                f"video/x-raw,format=RGB,width={process_width},height={process_height},pixel-aspect-ratio=1/1",
            ]
        stages.append("appsink name=latest max-buffers=1 sync=false enable-last-sample=false")
        self.pipeline = Gst.parse_launch(" ! ".join(stages))
        self.pipeline.get_by_name("front").set_property("device", str(self.device))
        self.sink = self.pipeline.get_by_name("latest")
        if self.sink.find_property("leaky-type"):
            self.gst.util_set_object_arg(self.sink, "leaky-type", "downstream")
        else:
            self.sink.set_property("drop", True)
        self.bus = self.pipeline.get_bus()

    def __enter__(self):
        if self.pipeline.set_state(self.gst.State.PLAYING) == self.gst.StateChangeReturn.FAILURE:
            try:
                self.check()
                raise RuntimeError("No se pudo iniciar la captura.")
            finally:
                self.close()
        return self

    def __exit__(self, *_):
        self.close()

    def close(self):
        self.pipeline.set_state(self.gst.State.NULL)

    def check(self):
        message = self.bus.pop_filtered(self.gst.MessageType.ERROR | self.gst.MessageType.EOS)
        if message:
            if message.type == self.gst.MessageType.ERROR:
                error, detail = message.parse_error()
                raise RuntimeError(f"{error.message} ({detail})")
            raise RuntimeError("El flujo de vídeo terminó.")

    def read(self, timeout_ns=0):
        deadline = time.monotonic_ns() + timeout_ns
        while True:
            sample = self.sink.emit("try-pull-sample", max(0, deadline - time.monotonic_ns()))
            arrival = time.monotonic_ns()
            self.check()
            if sample is None:
                return None
            buffer = sample.get_buffer()
            if not buffer.has_flags(self.gst.BufferFlags.CORRUPTED):
                break
            if arrival >= deadline:
                return None

        caps = sample.get_caps()
        structure = caps.get_structure(0)
        pts = None if buffer.pts == self.gst.CLOCK_TIME_NONE else buffer.pts
        age = None
        clock = self.pipeline.get_clock()
        if pts is not None and clock:
            running = sample.get_segment().to_running_time(self.gst.Format.TIME, pts)
            if running != self.gst.CLOCK_TIME_NONE:
                age = clock.get_time() - self.pipeline.get_base_time() - running
        width, height = structure.get_value("width"), structure.get_value("height")
        stride, offset, length = None, 0, buffer.get_size()
        if structure.get_name() == "video/x-raw":
            layout = self.video.buffer_get_video_meta(buffer) or self.video.VideoInfo.new_from_caps(caps)
            stride, offset = layout.stride[0], layout.offset[0]
            length = stride * height
        data = buffer.extract_dup(offset, length)
        return Frame(data, width, height,
                     stride, pts, arrival, age)


def measure(capture, seconds):
    first = last = capture.read(5_000_000_000)
    if first is None:
        raise RuntimeError("No llegó ningún fotograma en 5 s.")
    count = 1
    ages = deque(maxlen=4096)
    longest_gap_ns = 0
    pts_discontinuities = 0
    deadline = first.arrival_monotonic_ns + seconds * 1e9
    while last.arrival_monotonic_ns < deadline:
        frame = capture.read(2_000_000_000)
        if frame is None:
            raise RuntimeError("Captura interrumpida durante la medición.")
        if frame.pipeline_age_ns is not None:
            ages.append(frame.pipeline_age_ns / 1e6)
        longest_gap_ns = max(longest_gap_ns, frame.arrival_monotonic_ns - last.arrival_monotonic_ns)
        if frame.pts_ns is not None and last.pts_ns is not None:
            pts_discontinuities += frame.pts_ns <= last.pts_ns
        last = frame
        count += 1
    elapsed = (last.arrival_monotonic_ns - first.arrival_monotonic_ns) / 1e9
    print(f"{last.width}x{last.height} · {count} frames · {elapsed:.2f} s · {(count - 1) / elapsed:.2f} FPS recibidos")
    print(f"Pausa máxima de entrega: {longest_gap_ns / 1e6:.1f} ms · PTS no crecientes: {pts_discontinuities}")
    print(f"PTS primero/último (ns): {first.pts_ns} / {last.pts_ns}")
    print(f"Monotónico primero/último (ns): {first.arrival_monotonic_ns} / {last.arrival_monotonic_ns}")
    if ages:
        p95 = sorted(ages)[int(0.95 * (len(ages) - 1))]
        print(f"Edad estimada del PTS al recibir (últimos {len(ages)}): p50 {statistics.median(ages):.1f} ms, p95 {p95:.1f} ms")


def save_view(capture, device, directory, fps):
    until = time.monotonic_ns() + 5_000_000_000
    frame = capture.read(2_000_000_000)
    if frame is None:
        raise RuntimeError("No llegó una imagen de calibración.")
    while time.monotonic_ns() < until:
        frame = capture.read(2_000_000_000)
        if frame is None:
            raise RuntimeError("Captura interrumpida durante el ajuste inicial.")
    directory.mkdir(parents=True, exist_ok=False)
    filename = "front.jpg"
    (directory / filename).write_bytes(frame.data)
    camera = {"device": str(device), "camera": f"viture-front-{VID_PID}", "size": [frame.width, frame.height],
              "fourcc": "MJPG", "requested_fps": fps, "images": [filename]}
    manifest = {"schema": 1, "cameras": {"usb": camera}, "pts_ns": frame.pts_ns,
                "arrival_monotonic_ns": frame.arrival_monotonic_ns}
    (directory / "capture.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(directory)


def image_size(value):
    try:
        width, height = map(int, value.lower().split("x"))
        if min(width, height) < 1:
            raise ValueError
        return width, height
    except ValueError as error:
        raise argparse.ArgumentTypeError("Usa ANCHOxALTO con dimensiones positivas.") from error


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("operation", choices=("probe", "stats", "preview", "snapshot"))
    parser.add_argument("--device", help="Alias persistente de /dev/v4l/by-id o by-path")
    parser.add_argument("--size", type=image_size, default=(1920, 1080))
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--process-width", type=int, help="Salida RGB reducida; 960 o 640 para 1080p")
    parser.add_argument("--seconds", type=int, default=10)
    parser.add_argument("--out", type=Path, help="Carpeta nueva de una vista para el calibrador ANDA")
    if hasattr(parser, "suggest_on_error"):
        parser.suggest_on_error = True
    args = parser.parse_args()
    if min(args.fps, args.seconds, args.process_width if args.process_width is not None else 1) < 1:
        parser.error("FPS, segundos y ancho de procesamiento deben ser positivos.")
    if args.operation == "snapshot" and (not args.out or args.process_width):
        parser.error("snapshot requiere --out y conserva la imagen nativa.")
    try:
        if args.operation == "probe":
            devices = camera_devices() if args.device is None else ()
            for device in devices or (select_device(args.device),):
                print(f"{device} -> {device.resolve()} ({VID_PID})", flush=True)
                subprocess.run(["v4l2-ctl", "-d", str(device), "--all", "--list-formats-ext",
                                "--list-ctrls-menus"], check=True)
            return

        with Capture(args.device, args.size, args.fps, args.process_width) as capture:
            if args.operation == "stats":
                measure(capture, args.seconds)
            elif args.operation == "snapshot":
                save_view(capture, capture.device, args.out, args.fps)
            else:
                from preview import show
                show(capture)
    except (RuntimeError, ValueError, OSError, subprocess.CalledProcessError) as error:
        parser.exit(1, f"{error}\n")
    except KeyboardInterrupt:
        return


if __name__ == "__main__":
    main()

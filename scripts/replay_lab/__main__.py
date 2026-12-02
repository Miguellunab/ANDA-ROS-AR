"""Graba, genera y reproduce secuencias de cámara para ANDA."""

import argparse
import json
import math
import os
from pathlib import Path
import sys
import time

from rclpy.executors import ExternalShutdownException

from .bag import Playback, add_topics, replay_node, selected_topics, spin_until
from .compare import DEFAULT_MODEL, PROFILES, compare
from .dataset import TUM_INTRINSICS, import_dataset
from .evaluate import evaluate
from .reference import estimate_floor
from .report import combine
from .synthetic import generate


def positive(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("se requiere un número positivo y finito")
    return number


def finite(value):
    number = float(value)
    if not math.isfinite(number):
        raise argparse.ArgumentTypeError("se requiere un número finito")
    return number


def parser():
    cli = argparse.ArgumentParser(description=__doc__)
    commands = cli.add_subparsers(required=True, dest="command")
    record = commands.add_parser("record", help="graba tópicos ROS con rosbag2 hasta Ctrl+C")
    sample = commands.add_parser("synthetic", help="genera un bag sin hardware")
    sample.add_argument("--scene", choices=("static", "motion"), default="static")
    sample.add_argument("--fps", type=positive, default=12.0)
    sample.add_argument("--seconds", type=positive, default=6.0)
    fast = commands.add_parser("fast-pose", help="evalúa el puente de pose con rotación sintética")
    fast.add_argument("--out", type=Path, required=True)
    fast.add_argument("--bag", type=Path, help="también guarda el fixture de cámara, IMU y máscaras")
    ingest = commands.add_parser("import", help="importa vídeo, RGB, RGB-D y referencias a rosbag2")
    ingest.add_argument("input", type=Path)
    ingest.add_argument("bag", type=Path)
    ingest.add_argument("--format", choices=("auto", "video", "indexed", "tum", "eth3d"), default="auto")
    ingest.add_argument("--tum-camera", choices=TUM_INTRINSICS)
    ingest.add_argument("--intrinsics", type=finite, nargs=4, metavar=("FX", "FY", "CX", "CY"))
    ingest.add_argument("--distortion", type=finite, nargs=5, metavar=("K1", "K2", "P1", "P2", "K3"))
    ingest.add_argument("--depth-scale", type=positive)
    ingest.add_argument("--depth-tolerance-ms", type=positive, default=20.)
    ingest.add_argument("--pose-file", type=Path)
    ingest.add_argument("--imu-file", type=Path)
    ingest.add_argument("--imu-format", choices=("gyro-accel", "accel"), default="gyro-accel")
    ingest.add_argument("--world-frame", default="dataset_world")
    ingest.add_argument("--imu-frame", default="dataset_imu")
    ingest.add_argument("--start", type=finite, default=0.)
    ingest.add_argument("--seconds", type=positive)
    ingest.add_argument("--fps", type=positive, help="limita la cadencia conservando los timestamps de origen")
    video_time = ingest.add_mutually_exclusive_group()
    video_time.add_argument("--source-fps", type=positive, help="reconstruye los timestamps de vídeo CFR")
    video_time.add_argument("--video-timestamps", type=Path, help="archivo PTS con un timestamp en segundos por imagen")
    ingest.add_argument("--max-frames", type=int, default=600)
    play = commands.add_parser("play", help="reproduce un bag en los tópicos de ANDA")
    play.add_argument("--rate", type=positive, default=1.0)
    play.add_argument("--wait", type=positive, default=15.0, help="segundos de espera por suscriptores")
    run = commands.add_parser("compare", help="ejecuta perfiles sobre el mismo bag y exporta resultados")
    run.add_argument("--out", type=Path, required=True)
    run.add_argument("--profiles", nargs="+", choices=PROFILES, default=PROFILES)
    run.add_argument("--model", type=Path, default=DEFAULT_MODEL)
    run.add_argument("--launch-arg", action="append", default=[], metavar="NOMBRE:=VALOR")
    run.add_argument("--domain", type=int, choices=range(102), default=83, metavar="0–101")
    run.add_argument("--rate", type=positive, default=1.0)
    run.add_argument("--wait", type=positive, default=20.0)
    run.add_argument("--drain", type=positive, default=1.0)
    run.add_argument("--video", action="store_true")
    run.add_argument("--reference-geometry", action="store_true",
                     help="incluye centros y píxeles realmente aumentados para evaluación externa")
    run.add_argument("--video-fps", type=positive, help="cadencia del AVI; por defecto se estima a partir del bag")
    floor = commands.add_parser("floor-plane", help="ajusta un plano mundial a regiones de suelo RGB-D")
    floor.add_argument("bag", type=Path)
    floor.add_argument("--roi", nargs=5, type=finite, action="append", required=True,
                       metavar=("SEGUNDOS", "X0", "Y0", "X1", "Y1"))
    floor.add_argument("--out", type=Path, required=True)
    assess = commands.add_parser("evaluate", help="mide estabilidad temporal y, opcionalmente, geometría externa")
    assess.add_argument("bag", type=Path)
    assess.add_argument("results", type=Path)
    planes = assess.add_mutually_exclusive_group()
    planes.add_argument("--floor", type=Path, help="JSON producido por floor-plane")
    planes.add_argument("--plane", nargs=4, type=finite, metavar=("NX", "NY", "NZ", "D"))
    report = commands.add_parser("report", help="compara directorios de resultados del mismo bag")
    report.add_argument("results", nargs="+", type=Path)
    report.add_argument("--out", type=Path, required=True)
    for command in (record, play, run):
        add_topics(command)
    for command in (record, sample, play, run):
        command.add_argument("bag", type=Path)
    return cli


def main():
    args = parser().parse_args()
    try:
        if args.command == "synthetic":
            count = generate(args.bag, args.scene, args.fps, args.seconds)
            print(f"{args.bag}: {count} imágenes ({args.scene}).")
            return 0
        if args.command == "fast-pose":
            from .fast_pose import run
            run(args.out, args.bag)
            print(f"Resultados: {args.out}")
            return 0
        if args.command == "report":
            combine(args.results, args.out)
            print(f"Informe: {args.out / 'report.md'}")
            return 0
        if args.command == "import":
            result = import_dataset(args)
            print(f"{args.bag}: {result['counts']}, calibración {result['calibration']}.")
            return 0
        if args.command == "floor-plane":
            result = estimate_floor(args.bag, args.roi, args.out)
            print(f"Plano de suelo: {args.out} ({result['inliers']}/{result['samples']} puntos).")
            return 0
        if args.command == "evaluate":
            plane = json.loads(args.floor.read_text(encoding="utf-8")) if args.floor else None
            if args.plane is not None:
                plane = {"plane": args.plane}
            evaluate(args.bag, args.results, plane)
            print(f"Informe: {args.results / 'dataset_report.md'}")
            return 0
        topics = selected_topics(args)
        if args.command == "compare":
            return compare(args, topics)
        if args.command == "record":
            os.execvp("ros2", ["ros2", "bag", "record", "-o", str(args.bag), "--topics", *topics])
        with replay_node() as node:
            playback = Playback(node, args.bag, topics)
            reader = playback.open()
            playback.wait_for_camera_consumers(1, args.wait)
            count = playback.run(reader, args.rate)
            spin_until(node, time.monotonic() + 0.2)
            print(f"{count} imágenes publicadas.")
    except (KeyboardInterrupt, ExternalShutdownException):
        return 130
    except (OSError, RuntimeError, ValueError) as exc:
        print(f"Replay Lab: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

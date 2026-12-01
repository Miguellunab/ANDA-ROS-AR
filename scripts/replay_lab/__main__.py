"""Graba, genera y reproduce secuencias de cámara para ANDA."""

import argparse
import math
import os
from pathlib import Path
import sys
import time

from rclpy.executors import ExternalShutdownException

from .bag import Playback, add_topics, replay_node, selected_topics, spin_until
from .synthetic import generate


def positive(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("se requiere un número positivo y finito")
    return number


def parser():
    cli = argparse.ArgumentParser(description=__doc__)
    commands = cli.add_subparsers(required=True, dest="command")
    record = commands.add_parser("record", help="graba tópicos ROS con rosbag2 hasta Ctrl+C")
    sample = commands.add_parser("synthetic", help="genera un bag sin hardware")
    sample.add_argument("--scene", choices=("static", "motion"), default="static")
    sample.add_argument("--fps", type=positive, default=12.0)
    sample.add_argument("--seconds", type=positive, default=6.0)
    play = commands.add_parser("play", help="reproduce un bag en los tópicos de ANDA")
    play.add_argument("--rate", type=positive, default=1.0)
    play.add_argument("--wait", type=positive, default=15.0, help="segundos de espera por suscriptores")
    for command in (record, play):
        add_topics(command)
    for command in (record, sample, play):
        command.add_argument("bag", type=Path)
    return cli


def main():
    args = parser().parse_args()
    try:
        if args.command == "synthetic":
            count = generate(args.bag, args.scene, args.fps, args.seconds)
            print(f"{args.bag}: {count} imágenes ({args.scene}).")
            return 0
        topics = selected_topics(args)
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

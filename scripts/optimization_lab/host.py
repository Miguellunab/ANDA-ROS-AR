"""Prepara vídeos y ejecuta el laboratorio en contenedores Jazzy propios."""

import argparse
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory

from optimization_lab.common import CASES, CATALOG, ROOT, RUNS, SPLITS, WORK, identifier, read_json, sha256, write_json
from optimization_lab.load import measured

IMAGE = os.environ.get("ANDA_OPT_IMAGE", "localhost/anda-ros-ar:jazzy-portability")
SETUP = "source /opt/ros/jazzy/setup.bash; "
OVERLAY = "source .optimization-lab/install/setup.bash; "
COLCON = ["colcon", "--log-base", ".optimization-lab/log"]
BUILD_DIRS = ["--build-base", ".optimization-lab/build", "--install-base", ".optimization-lab/install"]
REPLAY = ["python3", "-m", "replay_lab"]
LAB = ["python3", "scripts/optimization_lab/runner.py"]


def execute(command):
    subprocess.run(command, cwd=ROOT, check=True)


def git(*command):
    return subprocess.check_output(["git", "-C", str(ROOT), *command], text=True).strip()


def ros(command, *, overlay=True, cpus=None, mount=None, writable=False):
    options = [
        "podman", "run", "--rm", "--name", f"anda-opt-{os.getpid()}", "--network=none",
        "--security-opt", "label=disable", "--workdir", "/workspace",
        "-v", f"{ROOT}:/workspace", "-e", "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST",
        "-e", "ROS_DOMAIN_ID=91", "-e", "ROS_LOG_DIR=/tmp/anda-opt-logs",
        "-e", "PYTHONPATH=/workspace/scripts", "-e", "OPENBLAS_NUM_THREADS=1",
    ]
    ai_lab_onnx = Path(os.environ.get("ANDA_AI_LAB_ONNX", "/home/miguel/Documentos/anda-ai-lab/research/ai_lab/onnx"))
    if ai_lab_onnx.is_dir():
        options.extend(["-v", f"{ai_lab_onnx}:/ai-lab-onnx:ro", "-e", "ANDA_MODELS_DIR=/ai-lab-onnx:/workspace/models"])
    else:
        options.extend(["-e", "ANDA_MODELS_DIR=/workspace/models"])
    if cpus:
        command = ["taskset", "-c", cpus, *command]
    if mount is not None:
        options.extend(["-v", f"{mount}:/opt/anda-reference" + ("" if writable else ":ro")])
    return [*options, IMAGE, "bash", "-ec", SETUP + (OVERLAY if overlay else "") + 'exec "$@"',
            "optimization-lab", *map(str, command)]


def source(case):
    cache = WORK / "sources"
    cache.mkdir(parents=True, exist_ok=True)
    path = cache / case["file"]
    expected = case["sha256"]
    if path.exists():
        if sha256(path) != expected:
            raise ValueError(f"SHA-256 inesperado: {path}")
        return path
    with TemporaryDirectory(dir=cache, prefix=".download-") as temp:
        pending = Path(temp) / path.name
        execute(["curl", "-fLSs", "--retry", "2", "--max-time", "300",
                 "--max-filesize", str(case["max_bytes"]), "-o", str(pending), case["url"]])
        if sha256(pending) != expected:
            raise ValueError(f"SHA-256 inesperado: {case['url']}")
        pending.rename(path)
    return path


def video_ingest(name, path, meta, *, start=0., seconds=12., fps=10., intrinsics=(), max_edge=640):
    target = CASES / identifier(name)
    if target.exists():
        raise ValueError(f"El caso ya existe: {target}")
    CASES.mkdir(parents=True, exist_ok=True)
    # FFmpeg respeta la orientación MOV y transforma VFR con los PTS de origen.
    # Una calibración conocida corresponde a los píxeles del resultado sin escalar.
    scale = f"scale=w='min(iw,{max_edge})':h='min(ih,{max_edge})':force_original_aspect_ratio=decrease:force_divisible_by=2"
    filters = f"fps={fps},setsar=1" if intrinsics else f"fps={fps},{scale},setsar=1"
    with TemporaryDirectory(dir=CASES, prefix=".import-") as temp:
        stage = Path(temp)
        clip = stage / "input.mp4"
        execute(["ffmpeg", "-nostdin", "-hide_banner", "-loglevel", "error", "-threads", "2",
                 "-filter_threads", "1", "-ss", str(start), "-i", path, "-t", str(seconds), "-an",
                 "-map", "0:v:0", "-vf", filters, "-c:v", "mpeg4", "-pix_fmt", "yuv420p",
                 "-q:v", "3", "-threads", "2", clip])
        # ffmpeg acepta un recorte vacío. El importador valida que se obtuvo al menos un frame.
        bag = stage / "bag"
        command = [*REPLAY, "import", clip.relative_to(ROOT), bag.relative_to(ROOT),
                   "--source-fps", str(fps), "--fps", str(fps), "--max-frames", str(math.ceil(fps * seconds) + 1)]
        if intrinsics:
            command.extend(["--intrinsics", *map(str, intrinsics)])
        execute(ros(command))
        write_json(stage / "case.json", {
            **meta, "id": name, "start_s": start, "seconds": seconds, "fps": fps,
            "source": path.name, "source_sha256": sha256(path), "input_sha256": sha256(clip),
        })
        stage.rename(target)


def prepare(names):
    catalog = read_json(CATALOG / "catalog.json")
    for name in names or catalog:
        case = catalog[name]
        target = CASES / identifier(name)
        if target.exists():
            existing = read_json(target / "case.json")
            if any(existing[k] != case[k] for k in ("split", "group", "start_s", "seconds", "fps")) or (
                existing["source_sha256"] != case["sha256"]
            ):
                raise ValueError(f"El caso preparado difiere del catálogo: {target}")
            continue
        meta = {key: case[key] for key in ("split", "group", "tags", "credit", "page", "license")}
        video_ingest(name, source(case), meta, start=case["start_s"], seconds=case["seconds"], fps=case["fps"])


def attach(args):
    name = identifier(args.name)
    target = CASES / name
    if target.exists():
        raise ValueError(f"El caso ya existe: {target}")
    manifest = read_json(args.bag / "dataset.json")
    CASES.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=CASES, prefix=".attach-") as temp:
        stage = Path(temp)
        execute(["cp", "-a", "--reflink=auto", args.bag.resolve(), stage / "bag"])
        if args.plane:
            write_json(stage / "plane.json", read_json(args.plane))
        write_json(stage / "case.json", {
            "id": name, "split": args.split, "group": args.group, "tags": args.tags,
            "fps": manifest["sampling_fps"], "source": manifest["source"], "credit": args.credit,
        })
        stage.rename(target)


def positive(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError("Se requiere un valor finito y positivo.")
    return number


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="action", required=True)
    commands.add_parser("build")
    commands.add_parser("build-reference", help="compila un git archive intacto del commit 3ef3cb1")
    commands.add_parser("test")
    refresh = commands.add_parser("report", help="recalcula métricas emparejadas de una corrida existente")
    refresh.add_argument("label")
    prep = commands.add_parser("prepare", help="descarga y recorta el catálogo público verificado")
    prep.add_argument("cases", nargs="*")
    imp = commands.add_parser("import", help="ingresa un vídeo MP4/MOV de celular sin audio")
    imp.add_argument("name")
    imp.add_argument("video", type=Path)
    imp.add_argument("--start", type=float, default=0.)
    imp.add_argument("--seconds", type=positive, default=12.)
    imp.add_argument("--fps", type=positive, default=10.)
    imp.add_argument("--intrinsics", nargs=4, type=float, metavar=("FX", "FY", "CX", "CY"))
    att = commands.add_parser("attach", help="copia un bag indexado de Dataset Lab y su plano opcional")
    att.add_argument("name")
    att.add_argument("bag", type=Path)
    att.add_argument("--plane", type=Path)
    for command in (imp, att):
        command.add_argument("--split", choices=SPLITS, required=True)
        command.add_argument("--group", required=True, help="mismo ID para recortes del mismo recorrido")
        command.add_argument("--tags", nargs="*", default=[])
        command.add_argument("--credit", default="Grabación local")
    annotate = commands.add_parser("annotate", help="registra un error en segundos relativos al clip")
    annotate.add_argument("case")
    annotate.add_argument("seconds", type=float)
    annotate.add_argument("kind", choices=("segmentation", "tracking", "geometry", "sync", "planning", "render", "other"))
    annotate.add_argument("note")
    annotate.add_argument("--end", type=float)
    run = commands.add_parser("run", help="ejecuta configuraciones en un split")
    run.add_argument("label")
    run.add_argument("--split", choices=SPLITS, required=True)
    run.add_argument("--cases", nargs="+")
    run.add_argument("--configs", nargs="+", default=["baseline"])
    run.add_argument("--matrix", type=Path, default=CATALOG / "matrix.json")
    run.add_argument("--control", nargs="+", choices=("normal", "mask", "pose", "mask-pose"), default=["normal"])
    run.add_argument("--repeat", type=int, default=1, choices=range(1, 11))
    run.add_argument("--no-media", action="store_true")
    run.add_argument("--cpus", help="afinidad Podman, p. ej. 2,4,6,8")
    run.add_argument("--load", choices=("shared", "isolated"), default="shared")
    run.add_argument("--reference", type=Path, help="overlay compilado del commit original para una corrida baseline")
    run.add_argument("--tuning-run", help="campaña tune previa que congela la configuración candidata")
    args = parser.parse_args()
    if args.action == "build":
        execute(ros([*COLCON, "build", *BUILD_DIRS, "--symlink-install"], overlay=False))
    elif args.action == "build-reference":
        reference = WORK / "reference-3ef3cb1"
        reference.mkdir(parents=True)
        with subprocess.Popen(["git", "archive", "3ef3cb1"], cwd=ROOT, stdout=subprocess.PIPE) as archive:
            subprocess.run(["tar", "-x", "-C", reference], stdin=archive.stdout, check=True)
            if archive.wait():
                raise RuntimeError("No se pudo extraer el commit de referencia.")
        execute(ros(["bash", "-ec", "cd /opt/anda-reference && colcon build --symlink-install"],
                    overlay=False, mount=reference, writable=True))
        (reference / "build_commit").write_text(git("rev-parse", "3ef3cb1") + "\n", encoding="utf-8")
    elif args.action == "test":
        execute(ros(["python3", "-m", "pytest", "-q", "scripts/optimization_lab", "scripts/replay_lab", "src"]))
    elif args.action == "report":
        execute(ros([*LAB, identifier(args.label), "--report-only"]))
    elif args.action == "prepare":
        prepare(args.cases)
    elif args.action == "import":
        if not math.isfinite(args.start) or args.start < 0:
            parser.error("--start debe ser finito y no negativo")
        video_ingest(args.name, args.video.resolve(), {
            "split": args.split, "group": args.group, "tags": args.tags, "credit": args.credit,
        }, start=args.start, seconds=args.seconds, fps=args.fps, intrinsics=args.intrinsics)
    elif args.action == "attach":
        attach(args)
    elif args.action == "annotate":
        from optimization_lab.annotations import add_event
        add_event(CASES / identifier(args.case), args.seconds, args.end, args.kind, args.note)
    else:
        label = identifier(args.label)
        if args.load == "isolated" and (not args.cpus or not args.no_media or args.control != ["normal"]):
            parser.error("isolated requiere --cpus, --no-media y control normal")
        if args.reference and (args.reference / "build_commit").read_text().strip() != git("rev-parse", "3ef3cb1"):
            parser.error("El overlay de referencia debe corresponder a 3ef3cb1.")
        target = RUNS / label
        target.mkdir(parents=True)
        matrix = read_json(args.matrix)
        write_json(target / "matrix.json", matrix)
        build = git("rev-parse", "HEAD")
        write_json(target / "request.json", {
            "commit": build, "base": git("rev-parse", "3ef3cb1"),
            "dirty": bool(git("status", "--porcelain", "--untracked-files=normal")),
            "image_id": subprocess.check_output(["podman", "image", "inspect", IMAGE, "--format", "{{.Id}}"], text=True).strip(),
            "split": args.split, "cases": args.cases, "configs": args.configs, "controls": args.control,
            "repeat": args.repeat, "media": not args.no_media, "cpus": args.cpus, "requested_load": args.load,
            "tuning_run": identifier(args.tuning_run) if args.tuning_run else None,
            "reference": args.reference is not None,
        })
        command = ros([*LAB, label], cpus=args.cpus, mount=args.reference.resolve() if args.reference else None)
        measured(command, target)


if __name__ == "__main__":
    try:
        main()
    except (KeyError, OSError, ValueError, RuntimeError, subprocess.CalledProcessError) as exc:
        sys.exit(f"Optimization Lab: {exc}")

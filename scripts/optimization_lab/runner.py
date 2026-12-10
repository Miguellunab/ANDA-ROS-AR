"""Campañas reproducibles de ANDA con replay ROS, telemetría y controles."""

import argparse
from itertools import product
import os
from pathlib import Path
import shutil
import sys
import time

import cv2
import numpy as np
import yaml
from cv_bridge import CvBridge
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from replay_lab.bag import IMAGE, INFO, Playback, replay_node, spin_until
from replay_lab.compare import launch_pipeline
from replay_lab.metrics import Samples, stamp_ns
from replay_lab.report import export_frames

from optimization_lab.annotations import annotation_path
from optimization_lab.common import CASES, CATALOG, ROOT, RUNS, fingerprint, identifier, read_json, sha256, write_json
from optimization_lab.config import TRACKER, check_groups, resolve
from optimization_lab.evidence import Augmented, Evidence, assess
from optimization_lab.media import compare_video
from optimization_lab.report import report

DOMAIN = 91
TOPICS = {stream.topic: stream for stream in (IMAGE, INFO)}
MASK_TOPIC = "/anda/semantic_mask"


class LabSamples(Samples):
    def __init__(self, node, video, evidence, inject_mask):
        super().__init__(node, video)
        self.node = node
        self.masks = {}
        self.references = evidence.masks
        self.bridge = CvBridge()
        self.oracle_sent = 0
        self.inject_mask = inject_mask
        self.timer = None
        self.publisher = node.create_publisher(Image, MASK_TOPIC, qos_profile_sensor_data) if inject_mask else None
        self.mask_sub = node.create_subscription(Image, MASK_TOPIC, self.on_mask, qos_profile_sensor_data)

    def ready(self):
        if self.inject_mask:
            # Sin percepción, el tópico metrics correspondiente queda intencionadamente sin publicador.
            return all(self.subscriptions[index].get_publisher_count() for index in (0, 2)) and (
                self.publisher.get_subscription_count() >= 2
            )
        return super().ready() and self.mask_sub.get_publisher_count() > 0

    def on_mask(self, message):
        stamp = stamp_ns(message)
        if stamp in self.references:
            array = self.bridge.imgmsg_to_cv2(message, "mono8")
            self.masks[stamp] = array.copy()

    def on_input(self, message, now):
        super().on_input(message, now)
        if not self.inject_mask:
            return
        stamp = stamp_ns(message)
        mask = self.references[stamp]
        if self.timer is not None:
            raise RuntimeError("La cadencia supera el intervalo de inyección de máscara de referencia.")

        def publish():
            self.node.destroy_timer(self.timer)
            self.timer = None
            semantic = self.bridge.cv2_to_imgmsg(np.where(mask == 255, 0, mask).astype(np.uint8), "mono8")
            semantic.header = message.header
            self.publisher.publish(semantic)
            self.oracle_sent += 1

        # El frame llega primero al tracker. La observación semántica conserva su sello de captura.
        self.timer = self.node.create_timer(0.02, publish)


def identify_artifacts(config):
    backend = config["backend"]
    if backend:
        return {path: sha256(ROOT / path) for path in backend["artifacts"]}
    perc = config["perception"]
    if not config.get("has_explicit_model") and (perc.get("model_id") or perc.get("perception_config_file")):
        return {
            "model_id": perc.get("model_id", ""),
            "perception_config_file": perc.get("perception_config_file", ""),
            "input_size": f"{perc.get('input_width', 0)}x{perc.get('input_height', 0)}",
        }
    return {config["model"]: sha256(ROOT / config["model"])}


def launch_command(path, evidence, config, control, request):
    inject_mask = "mask" in control
    inject_pose = "pose" in control
    if request["reference"]:
        return ["bash", "-ec", 'source /opt/anda-reference/install/local_setup.bash; exec "$@"', "v0.2.2",
                "ros2", "launch", "anda_ar_v02", "anda_v02.launch.py", "profile:=pc", "gui:=false",
                "start_camera:=false", "show_hud:=false", f"model_path:={ROOT / config['model']}"]
    params_path = path / "v02.yaml"
    params_path.write_text(yaml.safe_dump({
        "anda_v02": {"ros__parameters": {**config["v02"], "reference_geometry": request["requested_load"] != "isolated", "show_hud": False}},
    }))
    perc_params = dict(config["perception"])
    uses_registry = not config.get("has_explicit_model") and (
        bool(perc_params.get("model_id")) or bool(perc_params.get("perception_config_file"))
    )
    if not uses_registry:
        perc_params["model_path"] = str(ROOT / config["model"])
    perception_params = path / "perception.yaml"
    perception_params.write_text(yaml.safe_dump({"anda_ar_perception": {"ros__parameters": perc_params}}))
    plan_path = path / "plan.json"
    write_json(plan_path, {
        "config": {**config, "perception": perc_params, "model": str(ROOT / config["model"])},
        "custom_tracker": config["tracker"] != TRACKER, "inject_pose": inject_pose, "inject_mask": inject_mask,
        "plan_path": str(plan_path), "params_path": str(params_path), "perception_params": str(perception_params),
        "bag": str(evidence.bag),
        "plane": evidence.plane_payload,
    })
    return ["ros2", "launch", str(ROOT / "scripts/optimization_lab/pipeline.launch.py"), f"plan:={plan_path}"]


def run_variant(folder, evidence, config, control, request):
    folder.mkdir(parents=True)
    command = launch_command(folder, evidence, config, control, request)
    inject_mask = "mask" in control
    video = Augmented(folder / "augmented_frames") if request["media"] else None
    environment = {**os.environ, "ROS_DOMAIN_ID": str(DOMAIN)}
    with replay_node(DOMAIN) as node:
        playback = Playback(node, evidence.bag, TOPICS)
        samples = LabSamples(node, video, evidence, inject_mask)
        reader = playback.open()
        try:
            with launch_pipeline(command, environment, folder / "launch.log") as process:
                def check():
                    if process.poll() is not None:
                        raise RuntimeError(f"El launch terminó (código {process.returncode}). Revisa {folder / 'launch.log'}.")

                playback.wait_for_camera_consumers(1 if inject_mask else 2, 15., check)
                deadline = time.monotonic() + 15.
                while not samples.ready():
                    check()
                    if time.monotonic() >= deadline:
                        raise RuntimeError(f"Faltan publicadores de V0.2 o percepción. Revisa {folder / 'launch.log'}.")
                    spin_until(node, time.monotonic() + 0.1)
                timing_start = time.time()
                playback.run(reader, 1., samples.on_input, check)
                spin_until(node, time.monotonic() + 0.65, check)
                timing_end = time.time()
                rows, metrics = samples.results()
        finally:
            reader.close()
    if inject_mask and samples.oracle_sent != len(evidence.stamps):
        raise RuntimeError("No se inyectaron todas las máscaras previstas.")
    if not (metrics["v02_matched_frames"] and metrics["augmented_latency_samples"]
            and (inject_mask or metrics["perception_matched_frames"])):
        raise RuntimeError(f"No hay un conjunto de salidas ROS asociado. Revisa {folder / 'launch.log'}.")
    replay_csv = folder / "frames.csv"
    export_frames(replay_csv, rows)
    details, quality = assess(evidence, rows, replay_csv, samples.masks, request["split"], folder,
                              geometry_enabled=not request["reference"] and request["requested_load"] != "isolated")
    result = {**metrics, **quality, "oracle_masks_sent": samples.oracle_sent}
    write_json(folder / "metrics.json", result)
    return details, result, [timing_start, timing_end]


def load_cases(request):
    actual = {folder.name: read_json(folder / "case.json")
              for folder in CASES.iterdir() if (folder / "case.json").is_file()}
    public = read_json(CATALOG / "catalog.json")
    check_groups([*actual.values(), *public.values()])
    names = request["cases"] or sorted(name for name, case in actual.items() if case["split"] == request["split"])
    if not names or len(set(names)) != len(names):
        raise ValueError("Indica al menos un caso y evita repetirlo.")
    for name in names:
        if actual[name]["split"] != request["split"]:
            raise ValueError(f"{name} pertenece a {actual[name]['split']}, no a {request['split']}.")
    return [actual[name] for name in names]


def run(label):
    output = RUNS / identifier(label)
    request = read_json(output / "request.json")
    matrix = read_json(output / "matrix.json")
    names = request["configs"]
    if len(set(names)) != len(names) or names[0] != "baseline":
        raise ValueError("Indica baseline primero y cada configuración una sola vez.")
    configs = {name: resolve(matrix, name) for name in names}
    provenance = {name: {"config": fingerprint(config), "artifacts": identify_artifacts(config)}
                  for name, config in configs.items()}
    controls = request["controls"]
    if len(set(controls)) != len(controls):
        raise ValueError("Indica cada control una sola vez.")
    if request["split"] != "diagnostic" and controls != ["normal"]:
        raise ValueError("Las referencias de entrada solo están disponibles en diagnostic.")
    if request["reference"] and (names != ["baseline"] or controls != ["normal"]):
        raise ValueError("El overlay original solo admite baseline normal.")
    if request["split"] == "holdout" and len(names) > 1:
        prior = request["tuning_run"]
        if len(names) != 2 or not prior:
            raise ValueError("Holdout compara baseline con un candidato de --tuning-run.")
        selection = read_json(RUNS / prior / "summary.json")
        if selection["request"]["split"] != "tune" or any(
            selection["request"]["provenance"].get(name) != provenance[name] for name in names
        ):
            raise ValueError("El candidato y la referencia deben coincidir con la campaña tune terminada.")
    request["provenance"] = provenance
    request["domain"] = DOMAIN
    request["scope"] = sorted(os.sched_getaffinity(0))
    runs = []
    for case in load_cases(request):
        name = case["id"]
        print(f"Optimization Lab · {name}", flush=True)
        evidence = Evidence(CASES / name)
        if any("mask" in control for control in controls) and set(evidence.masks) != set(evidence.stamps):
            raise ValueError(f"El control de máscara requiere una referencia explícita para todos los frames: {name}.")
        if any("pose" in control for control in controls) and evidence.plane is None:
            raise ValueError(f"El control de pose requiere pose óptica y plano: {name}.")
        reference_path = annotation_path(CASES / name)
        case_provenance = {
            **case, "bag_manifest": evidence.references.manifest, "plane": evidence.plane_payload,
            "bag_sha256": [sha256(path) for path in evidence.references.storage_files],
            "annotations_sha256": sha256(reference_path) if reference_path else None,
        }
        local_runs = {}
        for repeat, control, config in product(range(1, request["repeat"] + 1), controls, names):
            path = output / name / control / f"r{repeat}" / config
            print(f"  {control} | {config} | repetición {repeat}", flush=True)
            details, metrics, interval = run_variant(path, evidence, configs[config], control, request)
            if request["media"]:
                local_runs.setdefault((repeat, control), []).append({
                    "name": config, "path": path, "details": details,
                })
            runs.append({"case": name, "config": config, "control": control, "repeat": repeat,
                         "path": str(path.relative_to(output)), "quality_basis": case_provenance,
                         "metrics": metrics, "playback_epoch_s": interval})
        if request["media"]:
            for (repeat, control), variants in local_runs.items():
                out = output / name / control / f"r{repeat}" / "visual"
                compare_video(evidence, out, variants)
            if len(controls) > 1:
                for repeat in range(1, request["repeat"] + 1):
                    variants = [{**local_runs[repeat, control][0], "name": control} for control in controls]
                    compare_video(evidence, output / name / f"controls-r{repeat}", variants)
            for variants in local_runs.values():
                for variant in variants:
                    shutil.rmtree(variant["path"] / "augmented_frames")
    report(output, request, runs)
    print(output / "report.md", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("label")
    parser.add_argument("--report-only", action="store_true")
    cv2.setNumThreads(1)
    try:
        args = parser.parse_args()
        if args.report_only:
            output = RUNS / identifier(args.label)
            prior = read_json(output / "summary.json")
            report(output, prior["request"], prior["runs"])
        else:
            run(args.label)
    except (ValueError, RuntimeError, OSError, KeyError) as exc:
        sys.exit(f"Optimization Lab: {exc}")

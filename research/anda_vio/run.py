#!/usr/bin/env python3
"""Ejecuta ANDA VIO en Podman sobre un dataset ASL. Uso: run.py {tumvi|euroc} DATASET SALIDA [--profile P] [k=v ...]"""
import argparse
import os
import re
import subprocess
from pathlib import Path

HERE = Path(__file__).resolve().parent
IMAGE = os.environ.get("ANDA_VIO_IMAGE", "localhost/anda-vio:exp")
RIGS = {"tumvi": "tum_vi", "euroc": "euroc_mav"}
# Claves YAML de OpenVINS que cambia cada perfil. "original" conserva la configuración upstream.
ECO = dict(num_pts=150, max_slam=25, max_slam_in_update=25, max_msckf_in_update=20, max_clones=8,
           init_dyn_use="true")
# Perfil unoq: ECO con menos puntos y sin calibración de cámaras en línea. Validado con la calibración de laboratorio de
# TUM-VI/EuRoC; con una calibración VITURE sin contrastar, dejar la calibración en línea activada.
UNOQ = dict(ECO, num_pts=100, calib_cam_extrinsics="false", calib_cam_intrinsics="false", calib_cam_timeoffset="false")
ECO_RT = dict(stride=2, smooth_ms=100, smooth_rot_ms=0)  # visión a 10 Hz con cámaras de 20 Hz
PROFILES = {
    "original": ({}, dict(stride=1)),
    "eco": (ECO, ECO_RT),
    "min": (ECO, dict(ECO_RT, stride=3)),
}
RUNTIME = {"stride", "latency_ms", "smooth_ms", "smooth_rot_ms", "blackout_s", "blackout_len", "min_support"}


def podman(*args, **kw):
    return subprocess.run(["podman", "run", "--rm", "--network", "none", "--cap-drop", "ALL",
                           "--security-opt", "label=disable", "--userns", "keep-id", *args], **kw)


def prepare_config(rig, yaml, config):
    """Copia la calibración publicada del dataset y aplica las claves del perfil."""
    config.mkdir()
    podman("-v", f"{config}:/cfg:rw", IMAGE, "sh", "-c", f"cp /opt/openvins/config/{RIGS[rig]}/* /cfg/", check=True)
    estimator = config / "estimator_config.yaml"
    text = estimator.read_text()
    for key, value in yaml.items():
        text, count = re.subn(rf"^{key}:[^#\n]*", f"{key}: {value} ", text, flags=re.M)
        if count != 1:
            raise SystemExit(f"Clave de configuración desconocida: {key}")
    estimator.write_text(text)


def run(rig, dataset, output, profile="eco", overrides=None, cpus=1):
    yaml, runtime = (dict(d) for d in PROFILES[profile])
    for key, value in (overrides or {}).items():
        (runtime if key in RUNTIME else yaml)[key] = value
    output = Path(output).resolve()
    output.mkdir(parents=True)
    prepare_config(rig, yaml, output / "config")
    command = ["/opt/build/anda_vio", "/out/config/estimator_config.yaml", "/dataset", "/out",
               *(f"{k}={v}" for k, v in runtime.items())]
    with (output / "log.txt").open("w") as log:
        result = podman("--cpus", str(cpus), "-e", "OPENBLAS_NUM_THREADS=1", "-e", "OMP_NUM_THREADS=1",
                        "-v", f"{Path(dataset).resolve()}:/dataset:ro", "-v", f"{output}:/out:rw", IMAGE,
                        "/usr/bin/time", "-f", "peak_rss_kib=%M", "-o", "/out/time.txt", *command,
                        stdout=log, stderr=log)
    (output / "command.txt").write_text(f"profile={profile}\nyaml={yaml}\nruntime={runtime}\n")
    return result.returncode


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("rig", choices=RIGS)
    cli.add_argument("dataset")
    cli.add_argument("output")
    cli.add_argument("overrides", nargs="*")
    cli.add_argument("--profile", choices=PROFILES, default="eco")
    args = cli.parse_args()
    raise SystemExit(run(args.rig, args.dataset, args.output, args.profile,
                         dict(item.split("=", 1) for item in args.overrides)))

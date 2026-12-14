#!/usr/bin/env python3
"""Banco en el UNO Q (solo biblioteca estándar). Desde la carpeta del paquete:
  ./unoq_bench.py --config CFG/estimator_config.yaml --stream sesion.stream --out resultados [clave=valor ...]
Dos pasadas sobre el mismo flujo grabado:
  coste: sin esperas y sin perder cuadros (sync=1). cpu_pct_core = CPU consumida por segundo de datos.
  vivo:  al ritmo del sensor. Latencia, cuadros perdidos, validez, CPU por hilo, memoria, MHz y temperatura.
La precisión se evalúa después en el PC con el engine.jsonl (anchor_metrics.analyze). Cerrar ANDA/Carina antes."""
import argparse
import json
import os
import subprocess
import threading
import time
from pathlib import Path

from mide_cpu import Sampler

HERE = Path(__file__).resolve().parent
MAP = ["reloc=1", "reloc_v3=1", "keep_map=1", "mask=1", "reloc_rinf=30"]
# lite (por defecto): estimador ligero. openvins: OpenVINS con la misma capa de mapa (alternativa intercambiable).
PROFILES = {"lite": ["backend=1", *MAP], "openvins": MAP}


def pin(cmd, cores):
    return ["taskset", "-c", cores, *cmd] if cores else cmd


def end_line(path):
    for line in Path(path).read_text().splitlines()[::-1]:
        if line.startswith('{"k":"end"'):
            return json.loads(line)
    raise SystemExit(f"El motor no terminó bien: ver {path}")


def main():
    cli = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    cli.add_argument("--config", required=True)
    cli.add_argument("--stream", required=True)
    cli.add_argument("--out", required=True)
    cli.add_argument("--cores", default="2,3", help="núcleos del motor ('' = sin fijar)")
    cli.add_argument("--feeder-cores", default="0,1")
    cli.add_argument("--profile", choices=list(PROFILES), default="lite")
    cli.add_argument("--skip-cost", action="store_true")
    cli.add_argument("engine", nargs="*")
    a = cli.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    engine = [str(HERE / "anda_engine"), a.config, *PROFILES[a.profile], *a.engine]
    result = {"engine_args": engine[2:]}

    if not a.skip_cost:
        with open(a.stream, "rb") as src, (out / "cost.jsonl").open("w") as dst:
            subprocess.run(pin([*engine, "sync=1"], a.cores), stdin=src, stdout=dst, check=True)
        e = end_line(out / "cost.jsonl")
        result["coste"] = {"cpu_pct_core": round(100 * e["cpu_s"] / e["duration_s"], 1),
                           "vision_pct_core": round(100 * e["cpu_vision_s"] / e["duration_s"], 1),
                           "update_ms_p50": e["update_ms_p50"], "update_ms_p95": e["update_ms_p95"],
                           "updates": e["updates"], "peak_rss_mib": round(e["peak_rss_kib"] / 1024)}
        print(json.dumps(result["coste"]), flush=True)

    feeder = subprocess.Popen(pin([str(HERE / "bin/anda_viture"), "--replay", a.stream], a.feeder_cores), stdout=subprocess.PIPE)
    with (out / "engine.jsonl").open("w") as dst:
        proc = subprocess.Popen(pin(engine, a.cores), stdin=feeder.stdout, stdout=dst)
        feeder.stdout.close()
        time.sleep(0.5)
        sampler = Sampler(proc.pid)  # taskset hace exec: es el PID del cargador con el motor
        while proc.poll() is None:
            try:
                sampler.sample()
            except OSError:
                break
            time.sleep(1)
        proc.wait()
        feeder.wait()
    poses = [json.loads(x) for x in (out / "engine.jsonl").read_text().splitlines() if x.startswith('{"k":"p"')]
    e = end_line(out / "engine.jsonl")
    lat = sorted(p["lat"] for p in poses)
    first = next((i for i, p in enumerate(poses) if p["valid"]), None)
    result["vivo"] = {**sampler.result(), "latency_ms_p50": lat[len(lat) // 2], "latency_ms_p99": lat[int(len(lat) * 0.99)],
                      "vision_hz": round(e["updates"] / e["duration_s"], 1), "frames_dropped": e["frames_dropped"],
                      "valid_pct_after_first": None if first is None else round(100 * sum(p["valid"] for p in poses[first:]) / (len(poses) - first), 1),
                      "first_valid_s": e["first_valid_s"], "resets": e["resets"], "update_ms_p95": e["update_ms_p95"]}
    (out / "result.json").write_text(json.dumps(result, indent=1))
    print(json.dumps(result["vivo"], indent=1))


if __name__ == "__main__":
    main()

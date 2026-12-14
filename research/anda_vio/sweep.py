#!/usr/bin/env python3
"""Barrido de variantes del motor en varias secuencias, en paralelo (un núcleo físico por corrida).

  sweep.py NOMBRE -v base: -v zupt:yaml.try_zupt=true,stationary=1 [--data room1,mh01] [--reps 2] [--jobs 6] [--speed 2]

Variantes `nombre:k=v,k=v` (mismas claves que live.py bench). Datos: alias de DATASETS, con `+faults` para inyectar
los cinco fallos del README. Reanuda: no repite corridas con result.json. Escribe summary.md en la carpeta del barrido."""
import argparse
import json
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from queue import Queue

import numpy as np

HERE = Path(__file__).resolve().parent
CACHE = Path.home() / "Documentos/ANDA ROS AR/Cache/vio"
DATASETS = {"room1": "dataset-room1_512_16", "room2": "dataset-room2_512_16", "room3": "dataset-room3_512_16",
            "room5": "dataset-room5_512_16", "mh01": "MH_01_easy"}
FAULTS = ["fault=dark@40:1", "fault=dark@60:5", "fault=nocam@85:2", "fault=unplug@100:3", "fault=noimu@120:1"]
COLUMNS = [("a1", "anchor", "anchor_deg@1s", "p50"), ("a3", "anchor", "anchor_deg@3s", "p50"),
           ("a10", "anchor", "anchor_deg@10s", "p50"), ("a10p95", "anchor", "anchor_deg@10s", "p95"),
           ("a30", "anchor", "anchor_deg@30s", "p50"), ("jit", "anchor", "jitter_arcmin", "p50"),
           ("slip50", "anchor", "slip_deg_s", "p50"), ("slip95", "anchor", "slip_deg_s", "p95"),
           ("ret", "anchor", "return_deg", "p50"), ("ret%", "anchor", "return_pct", None),
           ("still", "anchor", "still_drift_deg_s", "p50"), ("ate", "accuracy", "ate_m", None),
           ("tilt", "accuracy", "tilt_deg", None), ("first", None, "first_valid_s", None),
           ("valid%", None, "valid_pct_after_first", None), ("resets", None, "resets", None),
           ("cpu%", None, "cpu_pct_core", None), ("upd95", "update_ms", "p95", None)]


def pick(result, a, b, c):
    v = result.get(a, {}) if a else result
    v = (v or {}).get(b)
    if c and isinstance(v, dict):
        v = v.get(c)
    return v if isinstance(v, (int, float)) else None


def main():
    cli = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    cli.add_argument("name")
    cli.add_argument("-v", "--variant", action="append", required=True)
    cli.add_argument("--data", default="room1,room2,room3,room5,mh01")
    cli.add_argument("--reps", type=int, default=1)
    cli.add_argument("--jobs", type=int, default=6)
    cli.add_argument("--speed", type=float, default=2)
    cli.add_argument("--profile", default="v1", help="perfil base de live.py; las variantes añaden claves encima")
    cli.add_argument("--rescore", action="store_true", help="recalcula las métricas de anclaje de las corridas existentes")
    cli.add_argument("--cores", default="1-7", help="núcleos para los motores, p. ej. 1-7 o 9-15")
    cli.add_argument("--root", default="runs/v3", help="carpeta de barridos dentro de Cache/vio")
    a = cli.parse_args()
    root = CACHE / a.root / a.name
    variants, profiles = {}, {}
    for spec in a.variant:  # nombre[@perfil]:k=v,...
        name, _, rest = spec.partition(":")
        name, _, prof = name.partition("@")
        variants[name] = [x for x in rest.split(",") if x]
        profiles[name] = prof or a.profile
    tasks = []
    for d in a.data.split(","):
        alias, faults = d.removesuffix("+faults"), d.endswith("+faults")
        for v, extra in variants.items():
            for r in range(a.reps):
                out = root / v / f"{d}-r{r}"
                tasks.append((v, d, out, [str(CACHE / "datasets" / DATASETS[alias]), str(out), f"speed={a.speed}",
                                          *(FAULTS if faults else []), *extra]))
    cores = Queue()
    lo, hi = map(int, a.cores.split("-"))
    for c in range(lo, hi + 1)[: a.jobs]:
        cores.put(c)

    def run(task):
        v, d, out, argv = task
        if (out / "result.json").is_file():
            return
        out.mkdir(parents=True, exist_ok=True)
        core = cores.get()
        try:
            with (out / "log.txt").open("w") as log:
                code = subprocess.run([sys.executable, str(HERE / "live.py"), "bench", *argv[:2], "--core", str(core), "--profile", profiles[v], *argv[2:]],
                                      stdout=log, stderr=subprocess.STDOUT).returncode
            print(f"{'ok ' if code == 0 else 'ERR'} {v} {d} {out.name}", flush=True)
        finally:
            cores.put(core)

    if a.rescore:
        from anchor_metrics import analyze
        for v, d, out, argv in tasks:
            f = out / "result.json"
            if f.is_file():
                r = json.loads(f.read_text())
                r["anchor"] = analyze(argv[0], out / "engine.jsonl")
                f.write_text(json.dumps(r, indent=1))
    else:
        with ThreadPoolExecutor(a.jobs) as pool:
            list(pool.map(run, tasks))
    summarize(root, variants, a.data.split(","))


def summarize(root, variants, data):
    lines = ["| variante | datos | " + " | ".join(c[0] for c in COLUMNS) + " |", "|---|---|" + "---:|" * len(COLUMNS)]
    table = {}
    for v in variants:
        means = {c[0]: [] for c in COLUMNS}
        for d in data:
            vals = {c[0]: [] for c in COLUMNS}
            for f in sorted((root / v).glob(f"{d}-r*/result.json")):
                r = json.loads(f.read_text())
                for c in COLUMNS:
                    x = pick(r, *c[1:])
                    if x is not None:
                        vals[c[0]].append(x)
            row = {k: float(np.mean(x)) if x else None for k, x in vals.items()}
            table[f"{v}/{d}"] = row
            for k, x in row.items():
                if x is not None:
                    means[k].append(x)
            lines.append(f"| {v} | {d} | " + " | ".join("" if row[c[0]] is None else f"{row[c[0]]:.3g}" for c in COLUMNS) + " |")
        table[f"{v}/MEAN"] = {k: float(np.mean(x)) if x else None for k, x in means.items()}
        lines.append(f"| **{v}** | media | " + " | ".join("" if not means[c[0]] else f"**{np.mean(means[c[0]]):.3g}**" for c in COLUMNS) + " |")
    (root / "summary.md").write_text("\n".join(lines) + "\n")
    (root / "summary.json").write_text(json.dumps(table, indent=1))
    print("\n".join(lines))


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Paridad C++ / Python de la fusion espacial y coste por pose.

Exporta la secuencia de eventos de una ejecucion (en orden de llegada, con la guardia de divergencia aplicada),
la pasa por native/spatial_fusion/sf_replay (C++) y por sf_estimators.Fusion (Python) y compara las salidas.
Uso: python3 sf_parity.py RUN [RUN ...] [--bin RUTA_sf_replay] [--profile medio]
"""
from __future__ import annotations

import argparse
import json
import os
import struct
import subprocess
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from sf_data import apply_divergence_guard, load  # noqa: E402
from sf_estimators import Fusion, FusionParams  # noqa: E402
from sf_replay import replay  # noqa: E402

OUT_DT = np.dtype([("valid", "<i4"), ("flags", "<i4"), ("pos", "<f8", 3), ("vel", "<f8", 3), ("quat", "<f8", 4),
                   ("omega", "<f8", 3)])
PROFILES = {"medio": {}, "conservador": {"sigma_pos": 0.010, "sigma_rot_deg": 0.4},
            "firme": {"sigma_pos": 0.025, "sigma_rot_deg": 1.0}, "solo_traslacion": {"rotation": False}}


def export_events(run, path):
    ev_imu = np.argsort(run.imu_arr, kind="stable")
    imu_arr = run.imu_arr[ev_imu]
    k = 0
    with open(path, "wb") as fh:
        for i in range(len(run.pos)):
            while k < len(imu_arr) and imu_arr[k] <= run.pose_req[i]:
                j = ev_imu[k]
                fh.write(b"I" + struct.pack("<d3f3f", run.imu_t[j], *run.acc[j].astype(np.float32),
                                            *run.gyr[j].astype(np.float32)))
                k += 1
            pose = np.concatenate([run.pos[i], run.quat[i]]).astype(np.float32)
            fh.write(b"P" + struct.pack("<d7fiQ", run.pose_t[i], *pose, int(run.status[i]), int(run.gen[i])))


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--bin", default="/Volumes/HumanDev/ANDA/Cache/spatial-fusion/sf_replay")
    ap.add_argument("--profile", default="medio")
    ap.add_argument("--export", default="", help="solo exporta los eventos del primer RUN a este fichero")
    a = ap.parse_args(argv)
    if a.export:
        run = load(a.runs[0])
        apply_divergence_guard(run)
        export_events(run, a.export)
        print(f"eventos: {a.export}")
        return []
    rows = []
    for rn in a.runs:
        run = load(rn)
        apply_divergence_guard(run)
        # Python con exactamente los mismos float32 que vera el C++
        run.acc = run.acc.astype(np.float32).astype(np.float64)
        run.gyr = run.gyr.astype(np.float32).astype(np.float64)
        run.pos = run.pos.astype(np.float32).astype(np.float64)
        run.quat = run.quat.astype(np.float32).astype(np.float64)
        with tempfile.TemporaryDirectory(dir="/Volumes/HumanDev/ANDA/Cache/spatial-fusion") as td:
            ev, out = os.path.join(td, "ev.bin"), os.path.join(td, "out.bin")
            export_events(run, ev)
            r = subprocess.run([a.bin, ev, out, a.profile, "5"], capture_output=True, text=True, check=True)
            cost = json.loads(r.stdout)
            cpp = np.fromfile(out, dtype=OUT_DT)
        py = replay(run, Fusion(FusionParams(**PROFILES[a.profile])))
        v = cpp["valid"].astype(bool) & py["valid"]
        dp = np.linalg.norm(cpp["pos"][v] - py["pos"][v], axis=1)
        dq = np.minimum(np.linalg.norm(cpp["quat"][v] - py["quat"][v], axis=1),
                        np.linalg.norm(cpp["quat"][v] + py["quat"][v], axis=1))
        flags_eq = float(np.mean(cpp["flags"] == py["flags"]))
        valid_eq = bool(np.all(cpp["valid"].astype(bool) == py["valid"]))
        row = {"run": rn, "poses": int(len(cpp)), "max_pos_diff_um": float(dp.max() * 1e6) if dp.size else 0.0,
               "max_quat_diff": float(dq.max()) if dq.size else 0.0, "flags_equal_frac": flags_eq,
               "valid_equal": valid_eq, **cost}
        rows.append(row)
        print(json.dumps(row))
    return rows


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Lector de las trazas binarias del laboratorio Carina (native/carina_lab/lab_trace.hpp). Solo numpy."""
from __future__ import annotations

import json
import os
from pathlib import Path
from typing import Dict, List

import numpy as np

HDR = 16
MAGIC = b"ANDALAB1"

DTYPES = {
    "imu": np.dtype([("mono_ns", "<u8"), ("sdk_ts", "<f8"), ("v", "<f4", (6,))]),
    "stereo": np.dtype([("mono_ns", "<u8"), ("sdk_ts", "<f8"), ("w", "<i4"), ("h", "<i4"), ("mean_l", "<f4"),
                        ("mean_r", "<f4"), ("grad_l", "<f4"), ("grad_r", "<f4")]),
    # v2: matriz 4x4 por columnas (lo que entrega el SDK); v1 (E0 del 11-dic) solo copiaba 7 floats
    "posecb": np.dtype([("mono_ns", "<u8"), ("sdk_ts", "<f8"), ("m", "<f4", (16,))]),
    "vsync": np.dtype([("mono_ns", "<u8"), ("sdk_ts", "<f8")]),
    "poll": np.dtype([("t_req_ns", "<u8"), ("t_done_ns", "<u8"), ("rc", "<i4"), ("status", "<i4"), ("pose", "<f4", (7,)),
                      ("predict_s", "<f4"), ("pred_rc", "<i4"), ("pred_status", "<i4"), ("pred", "<f4", (7,)),
                      ("gen", "<u8")]),
    "render": np.dtype([("f_start_ns", "<u8"), ("swap_done_ns", "<u8"), ("pose_ns", "<u8"), ("gen", "<u8"),
                        ("pose", "<f4", (7,)), ("n_quads", "<i4"), ("n_lines", "<i4"), ("swapped", "<i4"),
                        ("pose_source", "<i4")]),
}


POSECB_V1 = np.dtype([("mono_ns", "<u8"), ("sdk_ts", "<f8"), ("pose", "<f4", (7,))])


def read_stream(path: str, name: str) -> np.ndarray:
    dt = DTYPES[name]
    if not os.path.exists(path):
        return np.zeros(0, dtype=dt)
    with open(path, "rb") as fh:
        raw = fh.read()
    if len(raw) < HDR or raw[:8] != MAGIC:
        return np.zeros(0, dtype=dt)
    rec = int.from_bytes(raw[8:12], "little")
    if name == "posecb" and rec == POSECB_V1.itemsize:
        dt = POSECB_V1
    if rec != dt.itemsize:
        raise ValueError(f"{path}: registro de {rec} B, se esperaban {dt.itemsize} B")
    body = raw[HDR:]
    n = len(body) // rec
    return np.frombuffer(body[: n * rec], dtype=dt)


def read_jsonl(path: str) -> List[Dict]:
    out = []
    if not os.path.exists(path):
        return out
    with open(path) as fh:
        for line in fh:
            line = line.strip()
            if line:
                try:
                    out.append(json.loads(line))
                except json.JSONDecodeError:
                    pass
    return out


def find_trace_dir(run_dir: str) -> str:
    for cand in (os.path.join(run_dir, "trace"), run_dir):
        if os.path.exists(os.path.join(cand, "imu.bin")):
            return cand
    raise FileNotFoundError(f"sin trazas en {run_dir}")


def load_run(run_dir: str) -> Dict:
    td = find_trace_dir(run_dir)
    run = {name: read_stream(os.path.join(td, f"{name}.bin"), name) for name in DTYPES}
    run["events"] = read_jsonl(os.path.join(td, "lab_events.jsonl"))
    owners = sorted(Path(td).glob("owner-*"))
    if owners:
        for name in ("imu", "stereo", "posecb", "vsync"):
            parts = [run[name], *(read_stream(str(d / f"{name}.bin"), name) for d in owners)]
            merged = np.concatenate(parts)
            run[name] = merged[np.argsort(merged["mono_ns"], kind="stable")]
        for owner in owners:
            run["events"].extend(read_jsonl(str(owner / "lab_events.jsonl")))
        run["events"].sort(key=lambda e: e["mono_ns"])
    run["markers"] = read_jsonl(os.path.join(run_dir, "markers.jsonl"))
    run["system"] = read_jsonl(os.path.join(run_dir, "system.jsonl"))
    mp = os.path.join(run_dir, "run.json")
    run["meta"] = json.load(open(mp)) if os.path.exists(mp) else {}
    sp = os.path.join(run_dir, "sdk.json")
    run["sdk"] = json.load(open(sp)) if os.path.exists(sp) else {}
    ident = [e.get("detail", "") for e in run["events"] if e.get("kind") == "SDK_IDENTITY"]
    run["sdk_runtime"] = ident[0] if ident else ""
    run["dir"] = run_dir
    return run

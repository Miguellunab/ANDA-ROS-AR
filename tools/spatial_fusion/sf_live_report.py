#!/usr/bin/env python3
"""Informe de una ejecucion fisica con la fusion espacial (fusion.bin, modo on o shadow).

Compara, con las metricas de sf_replay.py, tres poses sobre las mismas consultas:
  * ``carina``: la pose cruda de get_gl_pose,
  * ``fusion_placa``: la pose fusionada que calculo el binario en la placa (la que se dibujo si live=1),
  * ``fusion_replay``: la referencia Python con los mismos datos (comprueba la paridad en la placa).
Escribe fusion_informe.json y fusion_informe.md en la carpeta de la ejecucion.
Uso: python3 sf_live_report.py RUN_DIR [RUN_DIR ...]
"""
from __future__ import annotations

import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "carina_lab"))
from lab_trace import find_trace_dir, read_stream  # noqa: E402
from sf_data import load  # noqa: E402
from sf_estimators import Fusion, FusionParams  # noqa: E402
from sf_replay import metrics_for, replay  # noqa: E402

PROFILES = {"medio": {}, "conservador": {"sigma_pos": 0.010, "sigma_rot_deg": 0.4},
            "firme": {"sigma_pos": 0.025, "sigma_rot_deg": 1.0}}


def profile_of(run_dir: str) -> str:
    for p in (os.path.join(run_dir, "trace", "lab_events.jsonl"),):
        if os.path.exists(p):
            for line in open(p):
                if "FUSION_MODE" in line and "perfil=" in line:
                    return line.split("perfil=")[1].split('"')[0].strip()
    return "medio"


def report(run_dir: str) -> dict:
    run = load(run_dir)
    fu = read_stream(os.path.join(find_trace_dir(run_dir), "fusion.bin"), "fusion")
    if len(fu) == 0:
        raise SystemExit(f"{run_dir}: sin fusion.bin")
    off = run.meta["_imu_offset"]
    # las poses del informe son exactamente las que vio la fusion (con el status tras las guardias nativas)
    ok = np.isfinite(fu["raw"]).all(1)
    fu = fu[ok]
    keep = np.ones(len(fu), bool)
    keep[1:] = ~np.all(fu["raw"][1:] == fu["raw"][:-1], axis=1)
    fu = fu[keep]
    run.pose_t = fu["t_pose"] + off
    run.pose_req = fu["mono_ns"] * 1e-9
    run.pos = fu["raw"][:, :3].astype(np.float64)
    run.quat = fu["raw"][:, 3:].astype(np.float64)
    run.status = fu["status"].astype(int)
    run.gen = np.ones(len(fu), np.int64)
    prof = profile_of(run_dir)
    results = {
        "carina": {"pos": run.pos.copy(), "quat": run.quat.copy(), "flags": np.zeros(len(fu), int)},
        "fusion_placa": {"pos": fu["fused"][:, :3].astype(np.float64), "quat": fu["fused"][:, 3:].astype(np.float64),
                         "flags": fu["flags"].astype(int)},
    }
    rp = replay(run, Fusion(FusionParams(**PROFILES.get(prof, {}))))
    results["fusion_replay"] = rp
    v = (fu["valid"] == 1) & rp["valid"]
    parity_mm = float(np.max(np.linalg.norm(rp["pos"][v] - results["fusion_placa"]["pos"][v], axis=1)) * 1e3) if v.any() else float("nan")
    m = metrics_for(run, results)
    live = float(np.mean(fu["live"]))
    out = {"run": os.path.basename(os.path.normpath(run_dir)), "perfil": prof, "fraccion_live": live,
           "paridad_placa_replay_mm_max": parity_mm, "metricas": m,
           "saltos_mostrados": int(np.sum((fu["flags"] & (2 | 8)) > 0)),
           "correcciones_repartidas": int(np.sum((fu["flags"] & (4 | 16)) > 0)),
           "sesgo_acc_final": fu["ba"][-1].tolist(), "sesgo_gyr_final": fu["bg"][-1].tolist()}
    lines = [f"# Fusion espacial · {out['run']}", "",
             f"Perfil `{prof}` · dibujada (live) {live * 100:.0f} % del tiempo · paridad placa/replay "
             f"{parity_mm:.3f} mm · saltos de Carina mostrados de golpe {out['saltos_mostrados']} · "
             f"correcciones grandes repartidas {out['correcciones_repartidas']}", "",
             "| pose | fase | s | ancla px RMS | rot px | tras px | paso p95 px | cuadro p99 px | cuadro max px | "
             "tras HF mm | rot HF ° | desv. LF mm p95 | desv. LF ° p95 | retardo T ms | retardo R ms |",
             "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for e in results:
        for ph in ("de_pie", "giros", "marcha", "parada", "todo"):
            d = m.get(e, {}).get(ph)
            if not d:
                continue
            lines.append(f"| {e} | {ph} | {d['dur_s']:.0f} | {d['anchor_px_rms']:.1f} | {d['anchor_px_rot_rms']:.1f} | "
                         f"{d['anchor_px_trans_rms']:.1f} | {d['anchor_step_p2p_px_p95']:.1f} | {d['frame_jump_px_p99']:.1f} | "
                         f"{d['frame_jump_px_max']:.0f} | {d['trans_hf_mm_rms']:.2f} | {d['rot_hf_deg_rms']:.3f} | "
                         f"{d['trans_lf_dev_mm_p95']:.1f} | {d['rot_lf_dev_deg_p95']:.2f} | {d['trans_lag_ms']:.0f} | "
                         f"{d['rot_lag_ms']:.0f} |")
    md = "\n".join(lines) + "\n"
    with open(os.path.join(run_dir, "fusion_informe.json"), "w") as fh:
        json.dump(out, fh, indent=1)
    with open(os.path.join(run_dir, "fusion_informe.md"), "w") as fh:
        fh.write(md)
    print(md)
    return out


if __name__ == "__main__":
    for d in sys.argv[1:]:
        report(d)

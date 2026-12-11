"""Verificacion de equivalencia macOS <-> UNO Q del nucleo espacial v0.3.6 (sin gafas, sin ROS 2).

Reproduce una secuencia sintetica determinista (marcha, perdida de tracking con pose congelada, relock en marco nuevo
y recuperacion) sobre el mismo `SpatialFloorCore` que usan macOS y el runtime directo del UNO Q, y guarda una huella
numerica por paso. Ejecutada en el Mac genera la linea base; ejecutada en el UNO Q se compara contra ella:

    python -m anda_ar_v03.verify_unoq_v036 --out base.json            # (Mac) genera linea base
    python -m anda_ar_v03.verify_unoq_v036 --compare config/uno_q/v036_mac_baseline.json   # (UNO Q) compara
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path
from typing import Any, Dict, List

import numpy as np

from anda_ar_v03.calibration import load_calibration_config
from anda_ar_v03.spatial_core import SpatialFloorCore

REPO = Path(__file__).resolve().parents[3]
PROFILE = REPO / "config" / "v036" / "viture_v036_profile.yaml"
DT = 1.0 / 30.0
TOL_M = 2e-3  # tolerancia entre arquitecturas (numpy aarch64 vs Apple); la logica es identica


def _gl_pose(pos_ros: np.ndarray, yaw_deg: float, pitch_deg: float) -> List[float]:
    cy, sy = math.cos(math.radians(yaw_deg) * 0.5), math.sin(math.radians(yaw_deg) * 0.5)
    cp, sp = math.cos(math.radians(pitch_deg) * 0.5), math.sin(math.radians(pitch_deg) * 0.5)
    w, x, y, z = cp * cy, -sp * sy, sp * cy, cp * sy
    return [float(-pos_ros[1]), float(pos_ros[2]), float(-pos_ros[0]), float(w), float(-y), float(z), float(-x)]


def run_sequence(*, optimize_geometry: bool = False) -> Dict[str, Any]:
    calib = load_calibration_config(str(PROFILE))
    core = SpatialFloorCore(calib, auto_calibrate_on_lock=True, optimize_geometry=optimize_geometry)
    steps: List[Dict[str, Any]] = []
    t = 1.0
    x = 0.0

    def phase(name: str, dur: float, gen: int = 1, yaw: float = 0.0, status: int = 0,
              base: Any = None, speed: float = 0.35) -> None:
        nonlocal t, x
        t_end = t + dur
        while t < t_end:
            if base is None:
                x += speed * DT
                pos = np.array([x, 0.05 * math.sin(math.pi * t), 1.55])
            else:
                pos = np.array(base, dtype=float)
            core.ingest_gl_pose(_gl_pose(pos, yaw, 55.0), int(t * 1e9), gen, status, t, imu_6=[0, 0, 9.81, 0, 0, 0])
            st = core.step(t)
            quads = np.array([np.asarray(q, dtype=float).ravel() for q in st.quads_gl]) if st.quads_gl else np.zeros((0, 1))
            steps.append({
                "ph": name,
                "state": st.state_code,
                "motion": st.motion_state,
                "mode": st.heading_mode,
                "est": st.heading_estimator,
                "health": st.tracker_health,
                "vis": int(st.glasses_visible_lines),
                "world": int(st.world_lines),
                "qsum": round(float(quads.sum()) if quads.size else 0.0, 4),
                "hdg": round(float(st.track_heading_deg), 3),
                "h": round(float(st.current_height_above_floor_m), 4),
            })
            t += DT

    phase("marcha", 12.0)
    frozen = [x, 0.0, 1.55]
    phase("perdida_pose_congelada", 4.0, status=1, base=frozen)
    phase("relock_marco_nuevo", 6.0, gen=2, yaw=40.0, base=[0.0, 0.0, 1.62])
    phase("marcha_tras_recuperar", 6.0, gen=2, yaw=40.0, base=[0.0, 0.0, 1.62])
    ev = [e.kind for e in core.events]
    return {
        "version": "v0.3.6",
        "dt": DT,
        "n_steps": len(steps),
        "events": ev,
        "steps": steps,
    }


def compare(cur: Dict[str, Any], base: Dict[str, Any]) -> List[str]:
    errs: List[str] = []
    if cur["n_steps"] != base["n_steps"]:
        errs.append(f"n_steps {cur['n_steps']} != {base['n_steps']}")
        return errs
    if cur["events"] != base["events"]:
        errs.append(f"eventos distintos: {cur['events']} vs {base['events']}")
    for i, (a, b) in enumerate(zip(cur["steps"], base["steps"])):
        for k in ("ph", "state", "motion", "mode", "est", "health", "vis", "world"):
            if a[k] != b[k]:
                errs.append(f"paso {i} [{a['ph']}] {k}: {a[k]!r} != {b[k]!r}")
        for k, tol in (("qsum", 0.05), ("hdg", 1.0), ("h", TOL_M * 10)):
            if abs(a[k] - b[k]) > tol:
                errs.append(f"paso {i} [{a['ph']}] {k}: {a[k]} vs {b[k]} (tol {tol})")
        if len(errs) > 25:
            errs.append("... (se omiten mas diferencias)")
            break
    return errs


def main(argv: Any = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default="", help="Guarda la huella (linea base)")
    ap.add_argument("--compare", default="", help="Compara contra una huella base")
    ap.add_argument("--performance", choices=("original", "optimized"), default="original")
    args = ap.parse_args(argv)
    t0 = time.perf_counter()
    cur = run_sequence(optimize_geometry=args.performance == "optimized")
    dt = time.perf_counter() - t0
    st = [s["state"] for s in cur["steps"]]
    print(f"Secuencia: {cur['n_steps']} pasos en {dt:.2f}s | estados: "
          f"{ {s: st.count(s) for s in sorted(set(st))} } | eventos: {sorted(set(cur['events']))}")
    if args.out:
        Path(args.out).parent.mkdir(parents=True, exist_ok=True)
        Path(args.out).write_text(json.dumps(cur, separators=(",", ":")) + "\n", encoding="utf-8")
        print(f"Linea base guardada: {args.out}")
    if args.compare:
        base = json.loads(Path(args.compare).read_text(encoding="utf-8"))
        errs = compare(cur, base)
        if errs:
            print("DIFERENCIAS respecto a la linea base:")
            for e in errs:
                print("  -", e)
            return 1
        print("EQUIVALENTE a la linea base macOS v0.3.6 (estados, eventos y geometria dentro de tolerancia).")
    return 0


if __name__ == "__main__":
    sys.exit(main())

"""Barrido de variantes del estimador de rumbo sobre los tramos SANOS de todas las grabaciones fisicas.

    python -m anda_ar_v03.lab_heading_sweep --out docs/results_robust_v2

Con la guarda de salud activa, los tramos en que el tracker no es confiable se excluyen de la evaluacion (la pose es
basura y el "rumbo de referencia" tambien). Metricas por tramo con ``heading_metrics.compute_metrics`` y agregado
ponderado por tiempo de marcha. La referencia no es verdad-terreno: es el rumbo medio no causal de los mismos datos.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

from anda_ar_v03.heading_metrics import compute_metrics
from anda_ar_v03.heading_replay import HeadingTrace, replay_heading, replay_heading_poses_only
from anda_ar_v03.lab_tracker_health import sessions

ROOT = Path("/Volumes/HumanDev/ANDA")
V030 = ROOT / "ANDA-V030-Recordings"

VARIANTS: Dict[str, Dict[str, Any]] = {
    "legacy (ventana 0.45 s)": {"heading_estimator": "legacy"},
    "gait_cycle previo (sin guardas)": {"heading_fast_max_sigma_deg": 999.0, "heading_min_speed_mps": 0.0},
    "gait_cycle + guardas (nuevo)": {},
    "guardas + apoyo de cabeza 18 grados": {"heading_head_assist_dev_deg": 18.0},
    "guardas + umbral fino 20 grados": {"heading_fine_min_dev_deg": 20.0},
    "guardas + confirmacion 0.25 s": {"heading_confirm_s": 0.25},
    "guardas + k_sigma 2.0": {"heading_sigma_k": 2.0, "heading_fast_sigma_k": 2.0},
}


def healthy_segments(tr: HeadingTrace, min_len_s: float = 8.0, margin_s: float = 1.5) -> List[Tuple[float, float]]:
    ok = [(h == "HEALTHY" and p) for h, p in zip(tr.health, tr.pose_ok)] if tr.health else list(tr.pose_ok)
    segs: List[Tuple[float, float]] = []
    start: Optional[float] = None
    for t, o in zip(tr.t, ok):
        if o and start is None:
            start = t
        elif not o and start is not None:
            segs.append((start, t))
            start = None
    if start is not None and tr.t:
        segs.append((start, tr.t[-1]))
    out = []
    for a, b in segs:
        a2, b2 = a + margin_s, b - 0.5
        if b2 - a2 >= min_len_s:
            out.append((a2, b2))
    return out


def _targets() -> List[Tuple[str, str, Path]]:
    out: List[Tuple[str, str, Path]] = []
    for sd in sessions():
        if (sd / "states.jsonl").is_file():
            out.append((f"{sd.parent.name[5:9]}/{sd.name[-13:]}", "states", sd))
    for name in ("B02_Caminata_Recta", "B03_Caminata_Abajo"):
        p = V030 / name
        if p.exists():
            out.append((name, "poses", p))
    return out


def run(out_dir: Path) -> Dict[str, Any]:
    targets = _targets()
    agg: Dict[str, Dict[str, Any]] = {}
    per: Dict[str, List[Dict[str, Any]]] = {}
    for vname, ov in VARIANTS.items():
        tot = {"walk_s": 0.0, "n_realign": 0, "n_unnec": 0, "n_flip": 0, "err2": 0.0, "err_w": 0.0, "turn_resp": [], "n_turns": 0, "path_m": 0.0}
        rows: List[Dict[str, Any]] = []
        for label, kind, path in targets:
            try:
                tr = replay_heading(path, cfg_overrides=ov) if kind == "states" else replay_heading_poses_only(path, cfg_overrides=ov)
            except Exception as exc:  # sesion incompleta
                rows.append({"set": label, "error": str(exc)[:80]})
                continue
            segs = healthy_segments(tr) if kind == "states" else [(1.0, tr.t[-1] - 0.5)]
            for (a, b) in segs:
                m = compute_metrics(tr, a, b)
                if m.walk_s < 6.0:
                    continue
                tot["walk_s"] += m.walk_s
                tot["n_realign"] += m.n_realign
                tot["n_unnec"] += m.n_unnecessary
                tot["n_flip"] += m.n_flipflop
                tot["path_m"] += m.path_m
                if m.err_rms_deg == m.err_rms_deg:
                    tot["err2"] += (m.err_rms_deg ** 2) * m.walk_s
                    tot["err_w"] += m.walk_s
                tot["turn_resp"] += list(m.turn_resp_s)
                tot["n_turns"] += m.n_turns
                rows.append({"set": label, "seg": (round(a, 1), round(b, 1)), **{k: (round(v, 2) if isinstance(v, float) else v) for k, v in m.as_dict().items() if k != "turn_resp_s"}})
        wm = max(tot["walk_s"] / 60.0, 1e-6)
        agg[vname] = {
            "walk_min": round(tot["walk_s"] / 60.0, 2),
            "realigns_per_min": round(tot["n_realign"] / wm, 2),
            "unnecessary_per_min": round(tot["n_unnec"] / wm, 2),
            "flipflops_per_min": round(tot["n_flip"] / wm, 2),
            "err_rms_deg": round(float(np.sqrt(tot["err2"] / max(tot["err_w"], 1e-6))), 1),
            "turns": tot["n_turns"],
            "turn_resp_median_s": None if not tot["turn_resp"] else round(float(np.median(tot["turn_resp"])), 2),
            "turn_resp_p90_s": None if not tot["turn_resp"] else round(float(np.percentile(tot["turn_resp"], 90)), 2),
        }
        per[vname] = rows
        print(vname, agg[vname], flush=True)
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "heading_sweep.json").write_text(json.dumps({"aggregate": agg, "per_segment": per}, indent=2, default=float), encoding="utf-8")
    lines = ["# Barrido del estimador de rumbo (tramos sanos de todas las grabaciones)", "", "| Variante | Marcha min | Realin./min | Innecesarias/min | Vaivenes/min | Error rms ° | Giros | Resp. mediana s | Resp. p90 s |", "|---|---|---|---|---|---|---|---|---|"]
    for k, v in agg.items():
        lines.append(f"| {k} | {v['walk_min']} | {v['realigns_per_min']} | {v['unnecessary_per_min']} | {v['flipflops_per_min']} | {v['err_rms_deg']} | {v['turns']} | {v['turn_resp_median_s']} | {v['turn_resp_p90_s']} |")
    (out_dir / "heading_sweep.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    return agg


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="Barrido de variantes del estimador de rumbo")
    ap.add_argument("--out", default="docs/results_robust_v2")
    a = ap.parse_args(argv)
    run(Path(a.out))
    return 0


if __name__ == "__main__":
    sys.exit(main())

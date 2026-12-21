"""Reproduce una sesión grabada (IMU + estado del motor) por el lazo adaptativo, sin placa ni gafas.
  python replay_sesion.py SESION [--bpm-inicial 50] [--json out.json]
"""
from __future__ import annotations
import argparse, json, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src/anda_ar_v03"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from eval_motor import cargar_imu, cargar_pose  # noqa: E402
from adaptativo import AdaptativoLab  # noqa: E402


def replay(ses: Path, bpm_inicial: float = 50.0, **cfg) -> dict:
    ti, ai = cargar_imu(ses)
    if ti is None:
        raise SystemExit(f"{ses.name}: no tiene sensores_1.bin")
    tm, _, _, okm = cargar_pose(ses)
    lab = AdaptativoLab(bpm_inicial, **cfg)
    t0 = ti[0]; line = []; prev = bpm_inicial; saltos = []; viol = 0; base_cap = None
    j = 0
    for t, a in zip(ti, ai):
        while j + 1 < len(tm) and tm[j + 1] <= t:
            j += 1
        lab.set_tracking(bool(okm[j]) if len(tm) else True)
        lab.push_imu(t, *a)
        s = lab.tick(t)
        if s is None:
            continue
        if s.bpm != prev:
            saltos.append((round(t - t0, 2), prev, s.bpm)); prev = s.bpm
        c = lab.ctrl
        if c.cap_bpm is not None and s.bpm > c.cap_bpm + 0.05:
            viol += 1
        line.append((round(t - t0, 2), s.bpm, s.estado, s.motivo, s.cadencia, s.confianza))
    c = lab.ctrl
    return {"sesion": ses.name, "dur_s": round(float(ti[-1] - t0), 1), "pasos_imu": lab.imu.step_count,
            "baseline_spm": c.baseline_spm, "tope_bpm": c.cap_bpm, "bpm_final": c.current_bpm,
            "cambios": saltos, "max_salto_bpm": max([abs(b - a) for _, a, b in saltos], default=0.0),
            "violaciones_tope": viol,
            "frac_hold": round(float(np.mean([l[2] in ("HOLD", "CALIBRATING") for l in line])), 3),
            "linea": line}


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("sesion"); ap.add_argument("--bpm-inicial", type=float, default=50.0)
    ap.add_argument("--json"); a = ap.parse_args()
    r = replay(Path(a.sesion), a.bpm_inicial)
    print({k: v for k, v in r.items() if k != "linea"})
    if a.json:
        Path(a.json).write_text(json.dumps(r))

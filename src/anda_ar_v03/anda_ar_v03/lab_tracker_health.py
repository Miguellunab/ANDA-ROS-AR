"""Laboratorio de salud del tracker: informe sobre grabaciones reales e inyeccion de fallos sobre sesiones sanas.

    python -m anda_ar_v03.lab_tracker_health report  --out docs/results_tracker_health
    python -m anda_ar_v03.lab_tracker_health inject  --out docs/results_tracker_health

* ``report``: por cada sesion fisica, los episodios que la guarda declara no confiables, la ocultacion total y si la
  sesion es "limpia" (sin perdida de tracking): en estas ultimas no debe haber falsas alarmas.
* ``inject``: sobre sesiones limpias se inyectan fallos con instante conocido (deriva vertical, salto, rafaga de
  velocidad, perdida con reinicio de marco y giro) y se mide latencia de deteccion, altura tras recuperar y error de
  rumbo tras un reinicio de marco (con y sin puente giroscopico/guarda).
"""

from __future__ import annotations

import argparse
import copy
import json
import math
from pathlib import Path
import sys
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

from anda_ar_v03.calibration import AndaCalibrationConfig, calibration_from_dict
from anda_ar_v03.heading_replay import HeadingTrace, replay_heading, replay_heading_poses_only, _read_jsonl
from anda_ar_v03.pose_buffer import gl_pose_to_ros, ros_point_to_gl

ROOT = Path("/Volumes/HumanDev/ANDA")
RECORDING_DIRS = [
    ROOT / "ANDA-V033-Recordings",
    ROOT / "ANDA-V034-Recordings",
    ROOT / "ANDA-RobustHeading-Recordings",
]
# Sesiones sin perdida de tracking: base de la inyeccion y de la medicion de falsas alarmas.
CLEAN = ["session_20261209_161436", "session_20261210_081807", "session_20261210_090021"]


def sessions() -> List[Path]:
    out: List[Path] = []
    for base in RECORDING_DIRS:
        for sd in sorted(base.glob("session_*")):
            if (sd / "poses.jsonl").is_file() and (sd / "meta.json").is_file():
                out.append(sd)
    return out


# ----------------------------------------------------------------------------- utilidades de paquetes
def _pkt_to_ros(pkt: Dict[str, Any]) -> Tuple[np.ndarray, np.ndarray]:
    return gl_pose_to_ros(pkt["pose"])


def _ros_to_gl(pos: np.ndarray, q_xyzw: np.ndarray) -> List[float]:
    gx, gy, gz = ros_point_to_gl(pos)
    x, y, z, w = [float(v) for v in q_xyzw]
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    # inversa de gl_pose_to_ros: quat_ros = (-qz, -qx, qy, qw)
    return [gx, gy, gz, w, -y, z, -x]


def _quat_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return np.array(
        [
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz,
        ]
    )


def _rz(deg: float) -> np.ndarray:
    h = math.radians(deg) * 0.5
    return np.array([0.0, 0.0, math.sin(h), math.cos(h)])


def _rot_xy(v: np.ndarray, deg: float) -> np.ndarray:
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]])


def _t_of(pkts: List[Dict[str, Any]], i: int) -> float:
    return (int(pkts[i]["mono_ns"]) - int(pkts[0]["mono_ns"])) * 1e-9


def inject_vertical_drift(pkts: List[Dict[str, Any]], t0: float, rate_mps: float, dur_s: float) -> List[Dict[str, Any]]:
    out = copy.deepcopy(pkts)
    for i, p in enumerate(out):
        t = _t_of(out, i)
        if t < t0 or int(p.get("status", 1)) != 0:
            continue
        dz = rate_mps * min(t - t0, dur_s)
        pos, q = _pkt_to_ros(p)
        pos = pos + np.array([0.0, 0.0, dz])
        p["pose"] = _ros_to_gl(pos, q)
    return out


def inject_jump(pkts: List[Dict[str, Any]], t0: float, dxy: Tuple[float, float]) -> List[Dict[str, Any]]:
    out = copy.deepcopy(pkts)
    for i, p in enumerate(out):
        if _t_of(out, i) < t0 or int(p.get("status", 1)) != 0:
            continue
        pos, q = _pkt_to_ros(p)
        p["pose"] = _ros_to_gl(pos + np.array([dxy[0], dxy[1], 0.0]), q)
    return out


def inject_speed_burst(pkts: List[Dict[str, Any]], t0: float, speed_mps: float, dur_s: float) -> List[Dict[str, Any]]:
    out = copy.deepcopy(pkts)
    for i, p in enumerate(out):
        t = _t_of(out, i)
        if t < t0 or int(p.get("status", 1)) != 0:
            continue
        pos, q = _pkt_to_ros(p)
        p["pose"] = _ros_to_gl(pos + np.array([speed_mps * min(t - t0, dur_s), 0.0, 0.0]), q)
    return out


def inject_loss_and_frame_reset(
    pkts: List[Dict[str, Any]], t0: float, gap_s: float, yaw_deg: float, shift: Tuple[float, float] = (0.7, -0.4)
) -> List[Dict[str, Any]]:
    """Pierde el tracking en [t0, t0+gap) y, al volver, expresa la pose en un marco nuevo (gen+1, giro yaw_deg)."""
    out = copy.deepcopy(pkts)
    rq = _rz(yaw_deg)
    anchor: Optional[np.ndarray] = None
    for i, p in enumerate(out):
        t = _t_of(out, i)
        if t < t0:
            continue
        if t < t0 + gap_s:
            p["status"] = 1
            continue
        pos, q = _pkt_to_ros(p)
        if anchor is None:
            anchor = pos.copy()
        newp = _rot_xy(pos - anchor, yaw_deg) + np.array([shift[0], shift[1], 0.0]) + np.array([0.0, 0.0, anchor[2]])
        newq = _quat_mul(rq, q)
        p["pose"] = _ros_to_gl(newp, newq)
        p["gen"] = int(p.get("gen", 1)) + 1
    return out


# ----------------------------------------------------------------------------- replays
def _calib(session: Path) -> AndaCalibrationConfig:
    meta = json.loads((session / "meta.json").read_text(encoding="utf-8"))
    return calibration_from_dict(meta["calibration"])


def run_packets(session: Path, pkts: List[Dict[str, Any]], guard: bool = True, extra: Optional[Dict[str, Any]] = None):
    """Replay en memoria; devuelve (trace, lista de (t, altura_sobre_suelo, track_deg, estado))."""
    calib = _calib(session)
    calib.spatial_dev.tracker_health_enabled = bool(guard)
    for k, v in (extra or {}).items():
        setattr(calib.spatial_dev, k, v)
    series: List[Tuple[float, Optional[float], float, str]] = []

    def on_step(t, st, core):
        series.append((float(t), st.current_height_above_floor_m, float(st.track_heading_deg), str(st.tracker_health)))

    tr = replay_heading_poses_only(session, poses=pkts, calib=calib, on_step=on_step)
    return tr, series


def _first_event(tr: HeadingTrace, kind: str, after: float = 0.0) -> Optional[Tuple[float, str]]:
    for t, k, d in tr.events:
        if k == kind and t >= after:
            return t, d
    return None


def _wrap(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


# ----------------------------------------------------------------------------- informe sobre sesiones reales
def report(out_dir: Path) -> Dict[str, Any]:
    rows: List[Dict[str, Any]] = []
    for sd in sessions():
        try:
            poses = _read_jsonl(sd / "poses.jsonl")
        except Exception:
            continue
        if len(poses) < 300:
            continue
        pkts = poses
        tr, series = run_packets(sd, pkts, guard=True)
        if not tr.t:
            continue
        dur = tr.t[-1]
        t_arr = np.asarray(tr.t)
        dt = np.diff(t_arr, prepend=t_arr[0])
        status_lost = np.array([not ok for ok in tr.pose_ok])
        blocked = np.array([h != "HEALTHY" for h in tr.health])
        loss_first = next((t for t, ok in zip(tr.t, tr.pose_ok) if not ok and t > 2.0), None)
        episodes = [(t, k, d) for t, k, d in tr.events if k in ("TRACKER_DEGRADED", "TRACKER_RECOVERED")]
        rows.append(
            {
                "session": sd.name,
                "set": sd.parent.name.replace("ANDA-", "").replace("-Recordings", ""),
                "duration_s": round(float(dur), 1),
                "first_loss_s": None if loss_first is None else round(float(loss_first), 1),
                "lost_pct": round(100.0 * float(dt[status_lost].sum() / max(dur, 1e-6)), 1),
                "extra_blocked_pct": round(100.0 * float(dt[blocked & ~status_lost].sum() / max(dur, 1e-6)), 1),
                "episodes": [(round(t, 1), k.replace("TRACKER_", ""), d[:110]) for t, k, d in episodes],
                "clean": sd.name in CLEAN,
            }
        )
    res = {"sessions": rows}
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "report.json").write_text(json.dumps(res, indent=2, default=float), encoding="utf-8")
    return res


# ----------------------------------------------------------------------------- inyeccion de fallos
def inject(out_dir: Path) -> Dict[str, Any]:
    results: List[Dict[str, Any]] = []
    for name in CLEAN:
        sd = next((p for p in sessions() if p.name == name), None)
        if sd is None:
            continue
        base = _read_jsonl(sd / "poses.jsonl")
        tr0, ser0 = run_packets(sd, base, guard=True)
        false_alarms = sum(1 for _, k, _ in tr0.events if k == "TRACKER_DEGRADED")
        results.append({"session": name, "scenario": "control (sin fallo)", "false_alarms": false_alarms})
        t_f = 14.0  # instante de inyeccion, durante la marcha

        def height_after(series, t_from):
            vals = [h for (t, h, _, hs) in series if t >= t_from and h is not None]
            return float(np.median(vals[:60])) if vals else None

        scenarios = [
            ("deriva vertical 0.35 m/s x 3 s", inject_vertical_drift(base, t_f, 0.35, 3.0)),
            ("salto de pose 0.6 m", inject_jump(base, t_f, (0.6, 0.2))),
            ("rafaga de velocidad 2.5 m/s x 1.5 s", inject_speed_burst(base, t_f, 2.5, 1.5)),
        ]
        for label, pk in scenarios:
            trg, serg = run_packets(sd, pk, guard=True)
            tru, seru = run_packets(sd, pk, guard=False)
            det = _first_event(trg, "TRACKER_DEGRADED", t_f - 0.5)
            rec = _first_event(trg, "TRACKER_RECOVERED", t_f)
            h_end_g = height_after(serg, (rec[0] if rec else t_f) + 0.5)
            h_end_u = height_after(seru, t_f + 8.0)
            results.append(
                {
                    "session": name,
                    "scenario": label,
                    "detected_after_s": None if det is None else round(det[0] - t_f, 2),
                    "recovered_after_s": None if rec is None else round(rec[0] - t_f, 2),
                    "height_guard_m": None if h_end_g is None else round(h_end_g, 2),
                    "height_noguard_m": None if h_end_u is None else round(h_end_u, 2),
                    "target_height_m": round(float(_calib(sd).gait.eye_height_m), 2),
                }
            )
        # perdida + reinicio de marco con giro: error de rumbo tras recuperar
        for yaw in (70.0, -110.0):
            pk = inject_loss_and_frame_reset(base, 18.0, 2.5, yaw)
            trg, serg = run_packets(sd, pk, guard=True)
            tru, seru = run_packets(sd, pk, guard=False)
            rec = _first_event(trg, "TRACKER_RECOVERED", 18.0)
            err_g = err_u = None
            how = ""
            if rec is not None:
                t_ref = rec[0] + 0.1
                truth = _lookup(ser0, t_ref) + yaw
                err_g = abs(_wrap(_lookup(serg, t_ref) - truth))
                t_u = next((t for (t, h, a, hs) in seru if t >= 18.0 + 2.5 + 0.2), t_ref)
                err_u = abs(_wrap(_lookup(seru, t_u) - (_lookup(ser0, t_u) + yaw)))
                how = rec[1]
            results.append(
                {
                    "session": name,
                    "scenario": f"perdida 2.5 s + marco nuevo girado {yaw:+.0f} deg",
                    "heading_err_guard_deg": None if err_g is None else round(err_g, 1),
                    "heading_err_noguard_deg": None if err_u is None else round(err_u, 1),
                    "how": how,
                }
            )
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "inject.json").write_text(json.dumps(results, indent=2, default=float), encoding="utf-8")
    return {"results": results}


def _lookup(series, t: float) -> float:
    best = series[0][2]
    for (ts, h, ang, hs) in series:
        if ts >= t:
            return ang
        best = ang
    return best


def _md(report_res: Dict[str, Any], inj: Dict[str, Any]) -> str:
    L: List[str] = ["# Salud del tracker: resultados offline", ""]
    L += ["## Sesiones fisicas", "", "| Sesion | Duracion s | Primera perdida s | Perdido % | Oculto extra por guarda % | Episodios |", "|---|---|---|---|---|---|"]
    for r in report_res["sessions"]:
        eps = "; ".join(f"{t}s {k}" for t, k, _ in r["episodes"][:8]) or "-"
        tag = " (limpia)" if r["clean"] else ""
        L.append(f"| {r['set']}/{r['session'][-13:]}{tag} | {r['duration_s']} | {r['first_loss_s']} | {r['lost_pct']} | {r['extra_blocked_pct']} | {eps} |")
    L += ["", "## Inyeccion de fallos sobre sesiones limpias", "", "| Sesion | Escenario | Resultado |", "|---|---|---|"]
    for r in inj["results"]:
        res = {k: v for k, v in r.items() if k not in ("session", "scenario")}
        L.append(f"| {r['session'][-13:]} | {r['scenario']} | {res} |")
    return "\n".join(L) + "\n"


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="Laboratorio de salud del tracker")
    ap.add_argument("cmd", choices=["report", "inject", "all"])
    ap.add_argument("--out", default="docs/results_tracker_health")
    a = ap.parse_args(argv)
    out = Path(a.out)
    rep = report(out) if a.cmd in ("report", "all") else {"sessions": []}
    inj = inject(out) if a.cmd in ("inject", "all") else {"results": []}
    if a.cmd == "all":
        (out / "results.md").write_text(_md(rep, inj), encoding="utf-8")
        print(_md(rep, inj))
    else:
        print(json.dumps(rep if a.cmd == "report" else inj, indent=2, default=float)[:6000])
    return 0


if __name__ == "__main__":
    sys.exit(main())

"""Banco de geometría: reproduce una sesión de ANDA LAB en el núcleo de líneas (mismo código que la placa).

Reinyecta ``core_N/poses.jsonl`` (pose + IMU agregada) y llama a ``step`` en los instantes de ``states.jsonl``, con el
perfil grabado en ``core_N/meta.json``. Con todo desactivado reproduce las líneas originales (``fidelidad``).
"""
import dataclasses, json, os, sys, time
from pathlib import Path
import numpy as np
W = Path(os.environ.get("ANDA_CODIGO") or Path(__file__).resolve().parents[2])   # otro worktree para comparar versiones
for p in ("anda_ar_v03", "anda_ar_v02", "anda_ar_lines", "anda_ar_perception"):
    sys.path.insert(0, str(W / "src" / p))
from anda_ar_v03.calibration import calibration_from_dict  # noqa: E402
from anda_ar_v03.spatial_core import SpatialFloorCore  # noqa: E402

D = Path("/Volumes/HumanDev/ANDA/Results/anda-lab-20261214/sesiones-drive")
OUT = Path("/Volumes/HumanDev/ANDA/Results/anda-lab-geometria-20261215")
# Sesiones de suelo llano y último instante llano (s desde el arranque): 15-23-37 y 15-49-38 acaban bajando una escalera.
FLAT_END = {"15-23-37": 103.0, "15-49-38": 107.0, "09-55-09": 82.0}   # la última: se quitó las gafas


def jl(p):
    out = []
    for line in open(p, errors="replace"):
        if line[:1] == "{":
            try:
                out.append(json.loads(line))
            except ValueError:
                pass
    return out


class Session:
    def __init__(self, d):
        self.d = Path(d); self.name = self.d.name; self.hms = self.name[11:19]
        self.who, self.test = self.name[20:].split("_", 1)
        self.stairs = "escal" in self.test
        meta = json.load(open(self.d / "meta.json")); self.T0 = meta["mono_ns"] * 1e-9
        self.H = float(meta["args"]["eye_height"])
        self.poses = jl(self.d / "core_1/poses.jsonl"); self.states = jl(self.d / "core_1/states.jsonl")
        self.events = jl(self.d / "core_1/events.jsonl"); self.lines = jl(self.d / "lines.jsonl")
        arm = [e for e in self.events if e["type"] == "LAB_ARMED"]
        self.arm = arm[0]["mono_ns"] * 1e-9 if arm else None
        self.calib = json.load(open(self.d / "core_1/meta.json"))["calibration"]
        self.flat_end = self.T0 + FLAT_END.get(self.hms, 1e9)


def sessions(sel=None):
    out = []
    for d in sorted(D.iterdir()):
        if d.is_dir() and (sel is None or any(s in d.name for s in sel)):
            s = Session(d)
            if s.arm is not None:
                out.append(s)
    return out


def replay(s, over=None, on_step=None, height=None, pose_map=None):
    """Devuelve por step: t, estado, z_floor, quads, pose..., y los eventos del núcleo."""
    calib = calibration_from_dict(json.loads(json.dumps(s.calib)))
    health = {k[2:]: v for k, v in (over or {}).items() if k.startswith("H_")}   # H_recover_after_s: ajustes del monitor de salud
    for k, v in (over or {}).items():
        if k.startswith("H_"):
            continue
        if not hasattr(calib.spatial_dev, k):
            raise KeyError(k)
        setattr(calib.spatial_dev, k, v)
    if height:
        calib.gait.eye_height_m = float(height)
    core = SpatialFloorCore(calib, heading_mode=calib.spatial_dev.heading_mode, batch_projection=True,
                            compute_rgb_visibility=False, optimize_geometry=True)
    for k, v in health.items():
        setattr(core.health.cfg, k, v)
    rows, events, j, cpu = [], [], 0, 0.0
    for st in s.states:
        now = st["mono_ns"] * 1e-9
        last = st["pose_mono_ns"]
        while j < len(s.poses) and last is not None and s.poses[j]["mono_ns"] <= last:
            p = s.poses[j]; j += 1
            pose = p["pose"] if pose_map is None else pose_map(p)
            # llegada real desconocida: pose + 2 ms (el núcleo solo la usa para la edad)
            core.ingest_gl_pose(pose, p["mono_ns"], p["gen"], p["status"], p["mono_ns"] * 1e-9 + 0.002, imu_6=p["imu"])
            a = p["imu_agg"]
            core.ingest_imu_agg(a[:3], a[3], a[4], int(a[5]), p["mono_ns"] * 1e-9 + 0.002, **({"jerk_lp": p["jerk_lp"]} if "jerk_lp" in p else {}))
        c0 = time.perf_counter(); r = core.step(now, pose_stale_timeout_s=0.45); cpu += time.perf_counter() - c0
        for e in core.drain_logged_events():
            events.append((e.t_s, e.kind, e.detail))
        rows.append(r)
        if on_step:
            on_step(now, r, core)
    return dict(t=np.array([x["mono_ns"] for x in s.states]) * 1e-9, st=rows, ev=events, ms=1e3 * cpu / max(1, len(rows)), core=core)


def fidelidad(s):
    r = replay(s)
    lt = np.array([x["mono_ns"] for x in s.lines]) * 1e-9
    dz, dq, code, n = [], [], 0, 0
    for t, a, st in zip(r["t"], r["st"], s.states):
        if t < s.arm + 0.2:
            continue
        n += 1; code += a.state_code == st["state_code"]
        # lines.jsonl lleva el now_s del step (anterior al mono_ns del estado)
        k = np.searchsorted(lt, t, side="right") - 1
        L = s.lines[k]
        if a.z_floor_m is not None and L["z_floor_m"] is not None:
            dz.append(abs(a.z_floor_m - L["z_floor_m"]))
        if a.quads_gl and L["quads"] and len(a.quads_gl) == len(L["quads"]):
            dq.append(np.abs(np.array(a.quads_gl)[:, :12] - np.array(L["quads"])[:, :12]).max())
    # ms del step original: no comparable (placa)
    return f"{s.name[11:45]:34s} estado igual {100*code/n:5.1f}%  |dz| med {1e3*np.median(dz):4.1f} p99 {1e3*np.percentile(dz,99):5.1f} mm  quads med {1e3*np.median(dq):5.1f} p90 {1e3*np.percentile(dq,90):6.1f} mm (n={len(dq)}/{n})  {r['ms']:.2f} ms/step"


if __name__ == "__main__":
    for s in sessions(sys.argv[1:] or None):
        print(fidelidad(s), flush=True)

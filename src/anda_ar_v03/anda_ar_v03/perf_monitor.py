"""Monitor ligero de rendimiento real para ANDA V0.3.3 en Linux (Arduino UNO Q)."""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import time
from typing import Any, Dict, List, Optional, Tuple


def parse_proc_stat(text: str) -> Optional[Tuple[int, int]]:
    """Devuelve (idle_ticks, total_ticks) desde la primera línea 'cpu ' de /proc/stat."""
    for line in text.splitlines():
        if line.startswith("cpu "):
            parts = line.split()[1:]
            vals = [int(x) for x in parts]
            if len(vals) < 4:
                return None
            idle = vals[3] + (vals[4] if len(vals) > 4 else 0)
            total = sum(vals)
            return idle, total
    return None


def parse_meminfo(text: str) -> Dict[str, float]:
    """Devuelve ram_total_mb, ram_avail_mb y ram_used_mb desde /proc/meminfo."""
    kb: Dict[str, int] = {}
    for line in text.splitlines():
        if ":" not in line:
            continue
        k, rest = line.split(":", 1)
        toks = rest.strip().split()
        if toks and toks[0].isdigit():
            kb[k.strip()] = int(toks[0])
    total_kb = kb.get("MemTotal", 0)
    avail_kb = kb.get("MemAvailable", kb.get("MemFree", 0))
    used_kb = max(0, total_kb - avail_kb)
    return {
        "ram_total_mb": round(total_kb / 1024.0, 1),
        "ram_avail_mb": round(avail_kb / 1024.0, 1),
        "ram_used_mb": round(used_kb / 1024.0, 1),
    }


def parse_kgsl_gpubusy(text: str) -> Optional[float]:
    """Parsea /sys/class/kgsl/kgsl-3d0/gpubusy ('busy total' en us) a porcentaje [0, 100]."""
    toks = text.strip().split()
    if len(toks) >= 2:
        try:
            busy = float(toks[0])
            total = float(toks[1])
            if total > 0.0:
                return round(max(0.0, min(100.0, 100.0 * busy / total)), 1)
        except ValueError:
            return None
    return None


def read_gpu_stats(sys_root: Path = Path("/sys")) -> Dict[str, Any]:
    """Lee carga y frecuencia real de GPU Adreno (kgsl o devfreq), o None si no existe."""
    kgsl = sys_root / "class" / "kgsl" / "kgsl-3d0"
    gpu_pct: Optional[float] = None
    gpu_mhz: Optional[float] = None
    if kgsl.is_dir():
        gb = kgsl / "gpubusy"
        if gb.is_file():
            try:
                gpu_pct = parse_kgsl_gpubusy(gb.read_text(encoding="utf-8", errors="ignore"))
            except OSError:
                pass
        gc = kgsl / "gpuclk"
        if gc.is_file():
            try:
                hz = float(gc.read_text(encoding="utf-8", errors="ignore").strip())
                gpu_mhz = round(hz / 1e6, 1)
            except (OSError, ValueError):
                pass
    if gpu_pct is None or gpu_mhz is None:
        devfreq_dir = sys_root / "class" / "devfreq"
        if devfreq_dir.is_dir():
            for d in sorted(devfreq_dir.iterdir()):
                name = d.name.lower()
                if "gpu" not in name and "kgsl" not in name and "adreno" not in name:
                    continue
                if gpu_pct is None and (d / "load").is_file():
                    try:
                        txt = (d / "load").read_text(encoding="utf-8", errors="ignore").strip()
                        val = txt.split("@", 1)[0].rstrip("%")
                        gpu_pct = round(float(val), 1)
                    except (OSError, ValueError):
                        pass
                if gpu_mhz is None and (d / "cur_freq").is_file():
                    try:
                        hz = float((d / "cur_freq").read_text(encoding="utf-8", errors="ignore").strip())
                        gpu_mhz = round(hz / 1e6, 1)
                    except (OSError, ValueError):
                        pass
                break
    return {"gpu_pct": gpu_pct, "gpu_mhz": gpu_mhz}


def read_cpu_freq_mhz(sys_root: Path = Path("/sys")) -> Optional[float]:
    """Lee frecuencia actual promedio de CPU (MHz) desde cpufreq/scaling_cur_freq."""
    cpu_dir = sys_root / "devices" / "system" / "cpu"
    if not cpu_dir.is_dir():
        return None
    vals_mhz: List[float] = []
    for entry in sorted(cpu_dir.glob("cpu[0-9]*")):
        f_cur = entry / "cpufreq" / "scaling_cur_freq"
        if not f_cur.is_file():
            continue
        try:
            khz = float(f_cur.read_text(encoding="utf-8", errors="ignore").strip())
            if khz > 0.0:
                vals_mhz.append(khz / 1000.0)
        except (OSError, ValueError):
            continue
    if not vals_mhz:
        return None
    return round(sum(vals_mhz) / len(vals_mhz), 1)


def read_thermal_zones(sys_root: Path = Path("/sys")) -> Dict[str, Any]:
    """Lee zonas térmicas de Linux (/sys/class/thermal/thermal_zone*) en grados C."""
    t_dir = sys_root / "class" / "thermal"
    zones: Dict[str, float] = {}
    if t_dir.is_dir():
        for z in sorted(t_dir.glob("thermal_zone*")):
            tf = z / "temp"
            if not tf.is_file():
                continue
            try:
                raw = float(tf.read_text(encoding="utf-8", errors="ignore").strip())
            except (OSError, ValueError):
                continue
            c = raw / 1000.0 if abs(raw) > 200.0 else raw
            ztype = z.name
            if (z / "type").is_file():
                try:
                    ztype = (z / "type").read_text(encoding="utf-8", errors="ignore").strip() or z.name
                except OSError:
                    pass
            zones[ztype] = round(c, 1)
    max_c = round(max(zones.values()), 1) if zones else None
    return {"temp_max_c": max_c, "thermal_zones": zones}


def read_power_watts(sys_root: Path = Path("/sys")) -> Optional[float]:
    """Lee consumo en vatios desde /sys/class/power_supply si está disponible."""
    ps_dir = sys_root / "class" / "power_supply"
    if not ps_dir.is_dir():
        return None
    for d in sorted(ps_dir.iterdir()):
        p_now = d / "power_now"
        if p_now.is_file():
            try:
                uw = float(p_now.read_text(encoding="utf-8", errors="ignore").strip())
                return round(abs(uw) / 1e6, 2)
            except (OSError, ValueError):
                pass
        v_now = d / "voltage_now"
        i_now = d / "current_now"
        if v_now.is_file() and i_now.is_file():
            try:
                uv = float(v_now.read_text(encoding="utf-8", errors="ignore").strip())
                ua = float(i_now.read_text(encoding="utf-8", errors="ignore").strip())
                return round(abs(uv * ua) / 1e12, 2)
            except (OSError, ValueError):
                pass
    return None


def _descendant_pids(roots: List[int], proc_root: Path) -> List[int]:
    children: Dict[int, List[int]] = {}
    if not proc_root.is_dir():
        return roots
    for entry in proc_root.iterdir():
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        stat_p = entry / "stat"
        if not stat_p.is_file():
            continue
        try:
            txt = stat_p.read_text(encoding="utf-8", errors="ignore")
            rparen = txt.rfind(")")
            if rparen < 0:
                continue
            rest = txt[rparen + 2 :].split()
            if len(rest) >= 2:
                ppid = int(rest[1])
                children.setdefault(ppid, []).append(pid)
        except (OSError, ValueError):
            continue

    seen: set[int] = set()
    queue_p = list(roots)
    while queue_p:
        p = queue_p.pop(0)
        if p in seen or not (proc_root / str(p)).is_dir():
            continue
        seen.add(p)
        queue_p.extend(children.get(p, []))
    return sorted(seen)


def read_anda_tree_proc(
    pid_file: Optional[Path],
    proc_root: Path = Path("/proc"),
) -> Tuple[int, float, int]:
    """Devuelve (num_procs, rss_mb, total_cpu_ticks) para el árbol de PIDs de ANDA."""
    if pid_file is None or not proc_root.is_dir():
        return 0, 0.0, 0
    try:
        pid_lines = pid_file.read_text(encoding="utf-8", errors="ignore").splitlines()
    except OSError:
        return 0, 0.0, 0
    roots: List[int] = []
    for line in pid_lines:
        s = line.strip()
        if s.isdigit():
            roots.append(int(s))
    if not roots:
        return 0, 0.0, 0

    pids = _descendant_pids(roots, proc_root)
    rss_kb = 0
    ticks = 0
    alive = 0
    for pid in pids:
        pdir = proc_root / str(pid)
        stat_p = pdir / "stat"
        status_p = pdir / "status"
        try:
            if stat_p.is_file():
                txt = stat_p.read_text(encoding="utf-8", errors="ignore")
                rp = txt.rfind(")")
                if rp > 0:
                    rest = txt[rp + 2 :].split()
                    if len(rest) >= 13:
                        ticks += int(rest[11]) + int(rest[12])
                        alive += 1
            if status_p.is_file():
                for sl in status_p.read_text(encoding="utf-8", errors="ignore").splitlines():
                    if sl.startswith("VmRSS:"):
                        toks = sl.split()
                        if len(toks) >= 2 and toks[1].isdigit():
                            rss_kb += int(toks[1])
                        break
        except (OSError, ValueError):
            continue
    return alive, round(rss_kb / 1024.0, 1), ticks


def _read_json(path: Optional[Path]) -> Dict[str, Any]:
    if path is None or not path.is_file():
        return {}
    try:
        d = json.loads(path.read_text(encoding="utf-8"))
        return d if isinstance(d, dict) else {}
    except Exception:
        return {}


class PerfSampler:
    """Muestreador stateful para calcular deltas de CPU total y CPU del árbol ANDA."""

    def __init__(
        self,
        pid_file: Optional[Path] = None,
        native_metrics_path: Optional[Path] = None,
        core_metrics_path: Optional[Path] = None,
        proc_root: Path = Path("/proc"),
        sys_root: Path = Path("/sys"),
    ) -> None:
        self.pid_file = pid_file
        self.native_metrics_path = native_metrics_path
        self.core_metrics_path = core_metrics_path
        self.proc_root = proc_root
        self.sys_root = sys_root
        self._prev_cpu: Optional[Tuple[int, int]] = None
        self._prev_anda_ticks: Optional[int] = None
        self._ncpu = max(1, os.cpu_count() or 1)

    def sample(self) -> Dict[str, Any]:
        cpu_pct: Optional[float] = None
        anda_cpu_pct: Optional[float] = None
        stat_file = self.proc_root / "stat"
        cur_cpu = None
        if stat_file.is_file():
            try:
                cur_cpu = parse_proc_stat(stat_file.read_text(encoding="utf-8", errors="ignore"))
            except OSError:
                cur_cpu = None

        anda_procs, anda_rss_mb, anda_ticks = read_anda_tree_proc(self.pid_file, self.proc_root)
        if cur_cpu is not None and self._prev_cpu is not None:
            d_idle = cur_cpu[0] - self._prev_cpu[0]
            d_total = cur_cpu[1] - self._prev_cpu[1]
            if d_total > 0:
                cpu_pct = round(max(0.0, min(100.0, 100.0 * (d_total - d_idle) / d_total)), 1)
                if self._prev_anda_ticks is not None and anda_ticks >= self._prev_anda_ticks:
                    d_anda = anda_ticks - self._prev_anda_ticks
                    anda_cpu_pct = round(max(0.0, 100.0 * self._ncpu * d_anda / d_total), 1)
        if cur_cpu is not None:
            self._prev_cpu = cur_cpu
        self._prev_anda_ticks = anda_ticks

        mem: Dict[str, float] = {}
        mem_file = self.proc_root / "meminfo"
        if mem_file.is_file():
            try:
                mem = parse_meminfo(mem_file.read_text(encoding="utf-8", errors="ignore"))
            except OSError:
                mem = {}

        gpu = read_gpu_stats(self.sys_root)
        cpu_mhz = read_cpu_freq_mhz(self.sys_root)
        therm = read_thermal_zones(self.sys_root)
        pwr = read_power_watts(self.sys_root)
        nat = _read_json(self.native_metrics_path)
        core = _read_json(self.core_metrics_path)

        return {
            "ts_wall": round(time.time(), 3),
            "cpu_total_pct": cpu_pct,
            "cpu_mhz": cpu_mhz,
            "anda_cpu_pct": anda_cpu_pct,
            "anda_procs": anda_procs,
            "anda_rss_mb": anda_rss_mb,
            "ram_used_mb": mem.get("ram_used_mb"),
            "ram_avail_mb": mem.get("ram_avail_mb"),
            "ram_total_mb": mem.get("ram_total_mb"),
            "gpu_pct": gpu.get("gpu_pct"),
            "gpu_mhz": gpu.get("gpu_mhz"),
            "temp_max_c": therm.get("temp_max_c"),
            "thermal_zones": therm.get("thermal_zones", {}),
            "power_w": pwr,
            "native": nat,
            "core": core,
        }


def _fmt_val(val: Any, suffix: str = "") -> str:
    if val is None or val == "":
        return "N/A"
    return f"{val}{suffix}"


def print_sample(s: Dict[str, Any]) -> None:
    nat = s.get("native") or {}
    core = s.get("core") or {}
    print(
        f"CPU={_fmt_val(s.get('cpu_total_pct'), '%')}@{_fmt_val(s.get('cpu_mhz'), 'MHz')} "
        f"(ANDA={_fmt_val(s.get('anda_cpu_pct'), '%')} procs={s.get('anda_procs', 0)} RSS={s.get('anda_rss_mb', 0)}MB) | "
        f"RAM={_fmt_val(s.get('ram_used_mb'), 'MB')}/{_fmt_val(s.get('ram_total_mb'), 'MB')} | "
        f"GPU={_fmt_val(s.get('gpu_pct'), '%')}@{_fmt_val(s.get('gpu_mhz'), 'MHz')} | "
        f"Temp={_fmt_val(s.get('temp_max_c'), 'C')} | Pwr={_fmt_val(s.get('power_w'), 'W')}"
    )
    print(
        f"  Core[{core.get('runtime', 'N/A')}]: plan={_fmt_val(core.get('plan_hz'), 'Hz')} "
        f"({_fmt_val(core.get('plan_ms_med'), 'ms')} p95={_fmt_val(core.get('plan_ms_p95'), 'ms')}) "
        f"rgb_rx={_fmt_val(core.get('rgb_rx_hz'), 'Hz')} "
        f"modo={core.get('heading_mode', 'N/A')} est={core.get('state_code', 'N/A')}/{core.get('motion_state', 'N/A')} "
        f"lin={core.get('visible_lines', 'N/A')}/{core.get('world_lines', 'N/A')}"
    )
    print(
        f"  Nativo[{nat.get('gl_renderer', 'N/A')}]: render={_fmt_val(nat.get('render_fps'), 'FPS')} "
        f"frame={_fmt_val(nat.get('frame_ms_avg'), 'ms')} (p95={_fmt_val(nat.get('frame_ms_p95'), 'ms')}) "
        f"drop={nat.get('dropped_frames', 'N/A')} | pose={_fmt_val(nat.get('pose_hz'), 'Hz')} "
        f"imu={_fmt_val(nat.get('imu_hz'), 'Hz')} rgb={_fmt_val(nat.get('rgb_hz'), 'Hz')} "
        f"vio_spd={_fmt_val(nat.get('pose_speed_mps'), 'm/s')} drift={nat.get('vio_drift_suspect', 'N/A')} "
        f"pose->render={_fmt_val(nat.get('pose_to_render_ms'), 'ms')}"
    )


def _summarize(samples: List[Dict[str, Any]]) -> Dict[str, Any]:
    def _avg(vals: List[float]) -> Optional[float]:
        return round(sum(vals) / len(vals), 2) if vals else None

    def _min(vals: List[float]) -> Optional[float]:
        return round(min(vals), 2) if vals else None

    def _max(vals: List[float]) -> Optional[float]:
        return round(max(vals), 2) if vals else None

    cpu_vals = [float(s["cpu_total_pct"]) for s in samples if s.get("cpu_total_pct") is not None]
    cmhz_vals = [float(s["cpu_mhz"]) for s in samples if s.get("cpu_mhz") is not None]
    acpu_vals = [float(s["anda_cpu_pct"]) for s in samples if s.get("anda_cpu_pct") is not None]
    rss_vals = [float(s["anda_rss_mb"]) for s in samples if s.get("anda_rss_mb") is not None]
    ram_vals = [float(s["ram_used_mb"]) for s in samples if s.get("ram_used_mb") is not None]
    gpu_vals = [float(s["gpu_pct"]) for s in samples if s.get("gpu_pct") is not None]
    tmp_vals = [float(s["temp_max_c"]) for s in samples if s.get("temp_max_c") is not None]
    fps_vals = [float(s["native"]["render_fps"]) for s in samples if s.get("native", {}).get("render_fps") is not None]
    plan_vals = [float(s["core"]["plan_hz"]) for s in samples if s.get("core", {}).get("plan_hz") is not None]
    plan_p95_vals = [float(s["core"]["plan_ms_p95"]) for s in samples
                     if s.get("core", {}).get("plan_ms_p95") is not None]
    rgb_vals = [float(s["core"]["rgb_rx_hz"]) for s in samples if s.get("core", {}).get("rgb_rx_hz") is not None]
    drift_vals = [
        int(s["native"]["vio_drift_events"])
        for s in samples
        if s.get("native", {}).get("vio_drift_events") is not None
    ]
    lat_vals = [
        float(s["native"]["pose_to_render_ms"])
        for s in samples
        if s.get("native", {}).get("pose_to_render_ms") is not None
    ]
    return {
        "samples": len(samples),
        "floor_algorithm": next((s["core"]["floor_algorithm"] for s in reversed(samples)
                                 if s.get("core", {}).get("floor_algorithm")), None),
        "cpu_total_avg_pct": _avg(cpu_vals),
        "cpu_mhz_min": _min(cmhz_vals),
        "anda_cpu_avg_pct": _avg(acpu_vals),
        "anda_rss_max_mb": _max(rss_vals),
        "ram_used_max_mb": _max(ram_vals),
        "gpu_avg_pct": _avg(gpu_vals),
        "temp_max_c": _max(tmp_vals),
        "render_fps_avg": _avg(fps_vals),
        "plan_hz_avg": _avg(plan_vals),
        "plan_ms_p95_max": _max(plan_p95_vals),
        "rgb_rx_hz_avg": _avg(rgb_vals),
        "pose_to_render_avg_ms": _avg(lat_vals),
        "vio_drift_events": max(drift_vals) if drift_vals else None,
    }


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Monitor de rendimiento real ANDA UNO Q")
    parser.add_argument("--pid-file", type=Path, default=None)
    parser.add_argument("--native-metrics", type=Path, default=None)
    parser.add_argument("--core-metrics", type=Path, default=None)
    parser.add_argument("--watch", action="store_true")
    parser.add_argument("--duration", type=float, default=0.0)
    parser.add_argument("--interval", type=float, default=1.0)
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args(argv)

    sampler = PerfSampler(
        pid_file=args.pid_file,
        native_metrics_path=args.native_metrics,
        core_metrics_path=args.core_metrics,
    )
    # Primera lectura de calibración delta CPU
    sampler.sample()
    time.sleep(min(0.4, max(0.05, args.interval * 0.4)))

    if not args.watch and args.duration <= 0.0:
        s = sampler.sample()
        print_sample(s)
        if args.out is not None:
            args.out.parent.mkdir(parents=True, exist_ok=True)
            args.out.write_text(json.dumps(s, indent=2) + "\n", encoding="utf-8")
        return 0

    samples: List[Dict[str, Any]] = []
    t_end = time.monotonic() + args.duration if args.duration > 0.0 else None
    try:
        while True:
            s = sampler.sample()
            samples.append(s)
            print_sample(s)
            if t_end is not None and time.monotonic() >= t_end:
                break
            time.sleep(max(0.2, args.interval))
    except KeyboardInterrupt:
        pass

    summary = _summarize(samples)
    print("\nResumen:", json.dumps(summary, ensure_ascii=False))
    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps({"summary": summary, "samples": samples}, indent=2) + "\n", encoding="utf-8")
        print(f"Metricas guardadas en: {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

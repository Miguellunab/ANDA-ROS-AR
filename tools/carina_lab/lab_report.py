#!/usr/bin/env python3
"""Informe de una o varias ejecuciones del laboratorio Carina (Mac o UNO Q, solo numpy).

Para cada ejecucion (directorio con trace/ y markers.jsonl) y cada fase del protocolo calcula:
  * flujos del SDK: tasa, hueco p99/max, IMU congelada con estereo vivo, desfase reloj SDK-monotono
  * get_gl_pose: duracion de la llamada, % estable, frecuencia real de cambio de la pose
  * saltos de correccion de la traslacion: tamano (mm), frecuencia y retardo respecto al ultimo fotograma estereo
    (una correccion visual que llega tarde se ve como lineas que se desplazan y luego se asientan)
  * pose del callback VIO (25 Hz) frente a la pose consultada en el mismo instante: latencia y diferencia (mm)
  * render: intervalo de cuadro, edad de la pose al presentar, VSync
  * CPU por hilo (MsckfVio, hilos USB, render, Python) desde system.jsonl

Uso: python3 lab_report.py RUN [RUN ...] [--json salida.json] [--md salida.md]
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
from collections import defaultdict
from typing import Dict, List, Optional, Tuple

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lab_trace import load_run  # noqa: E402
import lab_conventions  # noqa: E402

NS = 1e-9


def pct(a, q):
    a = np.asarray(a, dtype=np.float64)
    a = a[np.isfinite(a)]
    return float(np.percentile(a, q)) if a.size else float("nan")


def phases(run: Dict) -> List[Tuple[str, int, int]]:
    """[(nombre, t0_ns, t1_ns)] a partir de markers.jsonl; sin marcas, toda la ejecucion como 'todo'."""
    mk = [m for m in run["markers"] if "phase" in m]
    ts = [int(run[k]["mono_ns"][0]) for k in ("imu", "stereo") if run[k].size]
    te = [int(run[k]["mono_ns"][-1]) for k in ("imu", "stereo") if run[k].size]
    if run["poll"].size:
        ts.append(int(run["poll"]["t_req_ns"][0]))
        te.append(int(run["poll"]["t_req_ns"][-1]))
    t_all0, t_all1 = (min(ts), max(te)) if ts else (0, 0)
    out = [("todo", t_all0, t_all1)]
    for i, m in enumerate(mk):
        if m["phase"] in ("fin", "end"):
            continue
        t1 = mk[i + 1]["mono_ns"] if i + 1 < len(mk) else t_all1
        out.append((m["phase"], int(m["mono_ns"]), int(t1)))
    return out


def sl(arr: np.ndarray, key: str, t0: int, t1: int) -> np.ndarray:
    if arr.size == 0:
        return arr
    t = arr[key]
    return arr[(t >= t0) & (t < t1)]


# ------------------------------------------------------------------------------------------------ metricas por flujo
def stream_stats(x: np.ndarray, key: str = "mono_ns") -> Dict:
    if x.size < 3:
        return {"n": int(x.size)}
    t = x[key].astype(np.float64) * NS
    d = np.diff(t)
    dur = t[-1] - t[0]
    return {"n": int(x.size), "hz": float((x.size - 1) / dur) if dur > 0 else float("nan"),
            "gap_p50_ms": pct(d, 50) * 1e3, "gap_p99_ms": pct(d, 99) * 1e3, "gap_max_ms": float(d.max()) * 1e3}


def clock_offset(x: np.ndarray) -> Dict:
    """Relacion entre la marca del SDK y la llegada al callback: offset (s) y dispersion (ms)."""
    if x.size < 10:
        return {}
    off = x["mono_ns"].astype(np.float64) * NS - x["sdk_ts"].astype(np.float64)
    med = float(np.median(off))
    return {"offset_s": med, "jitter_p95_ms": pct(np.abs(off - med), 95) * 1e3,
            "same_clock": bool(abs(med) < 5.0)}


def imu_freeze(imu: np.ndarray, stereo: np.ndarray, t0: int, t1: int, win_s: float = 0.5) -> float:
    """Segundos en ventanas de win_s sin IMU pero con estereo."""
    if stereo.size == 0:
        return 0.0
    ti = imu["mono_ns"] if imu.size else np.zeros(0, dtype=np.uint64)
    ts = stereo["mono_ns"]
    frozen = 0.0
    w = int(win_s * 1e9)
    t = t0
    while t + w <= t1:
        ni = np.count_nonzero((ti >= t) & (ti < t + w))
        ns = np.count_nonzero((ts >= t) & (ts < t + w))
        if ni == 0 and ns >= 3:
            frozen += win_s
        t += w
    return frozen


# ------------------------------------------------------------------------------------------------ pose consultada
def poll_stats(poll: np.ndarray) -> Dict:
    if poll.size < 10:
        return {"n": int(poll.size)}
    dur_ms = (poll["t_done_ns"].astype(np.float64) - poll["t_req_ns"].astype(np.float64)) * 1e-6
    ok = (poll["rc"] == 0) & (poll["status"] == 0)
    p = poll["pose"][:, :3].astype(np.float64)
    ch = np.any(np.abs(np.diff(poll["pose"], axis=0)) > 0, axis=1)
    t = poll["t_req_ns"].astype(np.float64) * NS
    dur = t[-1] - t[0]
    return {"n": int(poll.size), "rate_hz": float(poll.size / dur) if dur > 0 else float("nan"),
            "stable_frac": float(ok.mean()), "call_p50_ms": pct(dur_ms, 50), "call_p99_ms": pct(dur_ms, 99),
            "call_max_ms": float(dur_ms.max()),
            "pose_change_hz": float(ch[ok[1:] & ok[:-1]].sum() / dur) if dur > 0 else float("nan")}


def pose_sample_times(poll: np.ndarray, imu: np.ndarray):
    """Instante al que se refiere cada pose consultada y su antiguedad.

    get_gl_pose(predict=0) propaga el VIO hasta la ultima muestra IMU recibida, no hasta el instante de la
    consulta. La IMU llega en rafagas (huecos p99 ~4 ms), asi que usar t_req como instante de la pose convierte
    velocidad x retardo en falsos saltos. Se toma la marca SDK (CLOCK_MONOTONIC) de la ultima IMU llegada antes de
    la consulta. Devuelve (t_eff_s, edad_s)."""
    t_req = poll["t_req_ns"].astype(np.float64) * NS
    if imu.size < 10:
        return t_req, np.zeros_like(t_req)
    ia = imu["mono_ns"]
    k = np.searchsorted(ia, poll["t_req_ns"], side="right") - 1
    t_eff = np.where(k >= 0, imu["sdk_ts"][np.clip(k, 0, None)].astype(np.float64), t_req)
    return t_eff, t_req - t_eff


def dedupe_poll(poll: np.ndarray, t_eff: np.ndarray):
    """Quita consultas que devuelven la misma pose que la anterior (sin muestra IMU nueva)."""
    ok = (poll["rc"] == 0) & (poll["status"] == 0)
    same = np.zeros(poll.size, dtype=bool)
    same[1:] = np.all(poll["pose"][1:] == poll["pose"][:-1], axis=1)
    keep = ok & ~same
    return keep


def activity(imu: np.ndarray, t0: int, t1: int) -> Dict:
    """Actividad medida con la IMU (independiente de la fase anunciada): reposo, giros o marcha."""
    x = imu[(imu["mono_ns"] >= t0) & (imu["mono_ns"] < t1)]
    if x.size < 500:
        return {}
    a = np.linalg.norm(x["v"][:, :3].astype(np.float64), axis=1)
    g = np.linalg.norm(x["v"][:, 3:].astype(np.float64), axis=1)
    out = {"acc_std": float(a.std()), "gyr_rms": float(np.sqrt(np.mean(g * g)))}
    # fraccion de ventanas de 2 s con marcha (energia 1.2-2.6 Hz dominante y |a| variable)
    win = int(2.0 / max(1e-4, float(np.median(np.diff(x["sdk_ts"])))))
    n_walk = n_turn = n_still = 0
    for s0 in range(0, a.size - win, win):
        seg = a[s0:s0 + win] - a[s0:s0 + win].mean()
        f = np.fft.rfftfreq(seg.size, 1e-3)
        P = np.abs(np.fft.rfft(seg)) ** 2
        frac = P[(f > 1.2) & (f < 2.6)].sum() / max(1e-12, P[(f > 0.3) & (f < 20)].sum())
        if seg.std() > 0.25 and frac > 0.2:
            n_walk += 1
        elif np.sqrt(np.mean(g[s0:s0 + win] ** 2)) > 0.15:
            n_turn += 1
        else:
            n_still += 1
    if n_walk + n_turn + n_still == 0:
        return out
    n = n_walk + n_turn + n_still
    out.update({"walk_frac": n_walk / n, "turn_frac": n_turn / n, "still_frac": n_still / n})
    out["label"] = max((("marcha", n_walk), ("giros", n_turn), ("reposo", n_still)), key=lambda kv: kv[1])[0]
    return out


def correction_jumps(poll: np.ndarray, stereo: np.ndarray, thresh_mm: float = 1.0, imu: Optional[np.ndarray] = None) -> Dict:
    """Saltos de traslacion no explicables por movimiento continuo.

    Predice cada muestra extrapolando la velocidad media de los ultimos ~10 ms y llama salto al residuo. A
    500 Hz el movimiento fisico (|a| < 30 m/s^2) produce < 0.2 mm de residuo, asi que > 1 mm es una correccion.
    """
    t_eff, _ = pose_sample_times(poll, imu if imu is not None else np.zeros(0))
    ok = dedupe_poll(poll, t_eff)
    if ok.sum() < 50:
        return {}
    poll = poll[ok]
    t = t_eff[ok]
    ok = np.ones(poll.size, dtype=bool)
    p = poll["pose"][:, :3].astype(np.float64)
    gen = poll["gen"]
    dt_med = float(np.median(np.diff(t)))
    k = max(2, int(round(0.010 / dt_med)))
    sizes, times = [], []
    for i in range(k + 1, t.size):
        if not (ok[i] and ok[i - 1] and ok[i - 1 - k]) or gen[i] != gen[i - 1 - k]:
            continue
        if t[i] - t[i - 1] > 4 * dt_med or t[i - 1] - t[i - 1 - k] > 3 * k * dt_med:
            continue
        if t[i] - t[i - 1] < 1e-5 or t[i - 1] - t[i - 1 - k] < 1e-4:
            continue  # misma marca IMU: sin instante fiable para extrapolar
        v = (p[i - 1] - p[i - 1 - k]) / (t[i - 1] - t[i - 1 - k])
        pred = p[i - 1] + v * (t[i] - t[i - 1])
        r = np.linalg.norm(p[i] - pred) * 1000.0
        if r > thresh_mm:
            sizes.append(r)
            times.append(t[i])
    dur = float(t[ok][-1] - t[ok][0])
    out = {"jumps_per_s": len(sizes) / dur if dur > 0 else float("nan"),
           "jump_mm_p50": pct(sizes, 50), "jump_mm_p95": pct(sizes, 95), "jump_mm_max": float(max(sizes)) if sizes else 0.0,
           "jump_mm_sum_per_s": float(np.sum(sizes)) / dur if dur > 0 else float("nan")}
    # retardo desde el ultimo fotograma estereo (llegada al callback) hasta el salto
    if stereo.size and times:
        ts = stereo["mono_ns"].astype(np.float64) * NS
        idx = np.searchsorted(ts, np.array(times)) - 1
        lag = np.array(times)[idx >= 0] - ts[idx[idx >= 0]]
        out["lag_from_stereo_ms_p50"] = pct(lag, 50) * 1e3
        out["lag_from_stereo_ms_p95"] = pct(lag, 95) * 1e3
        # histograma de fase (0-40 ms) para ver si las correcciones se alinean con los fotogramas
        h, _ = np.histogram(lag * 1e3, bins=8, range=(0, 40))
        out["lag_hist_0_40ms"] = h.tolist()
    return out


def hf_power(poll: np.ndarray, fs: float = 100.0, imu: Optional[np.ndarray] = None) -> Dict:
    """Energia de la aceleracion de traslacion por bandas (pose remuestreada a fs, con su instante real)."""
    t_eff, _ = pose_sample_times(poll, imu if imu is not None else np.zeros(0))
    ok = dedupe_poll(poll, t_eff)
    if ok.sum() < 300:
        return {}
    t = t_eff[ok]
    order = np.argsort(t, kind="stable")
    if np.any(np.diff(t) < 0):
        t = t[order]
    p = poll["pose"][ok][:, :3].astype(np.float64)
    if np.any(np.diff(order) < 0):
        p = p[order]
    keep = np.concatenate([[True], np.diff(t) > 1e-5])
    t, p = t[keep], p[keep]
    gaps = np.where(np.diff(t) > 0.05)[0]
    bounds = [0] + (gaps + 1).tolist() + [t.size]
    spec = None
    nwin = 0
    N = 256
    f = np.fft.rfftfreq(N, 1 / fs)
    for a, b in zip(bounds[:-1], bounds[1:]):
        if t[b - 1] - t[a] < N / fs + 0.1:
            continue
        tu = np.arange(t[a], t[b - 1], 1 / fs)
        pu = np.stack([np.interp(tu, t[a:b], p[a:b, j]) for j in range(3)], 1)
        acc = np.diff(pu, 2, axis=0) * fs * fs
        for s in range(0, acc.shape[0] - N, N // 2):
            seg = acc[s:s + N] - acc[s:s + N].mean(0)
            pw = (np.abs(np.fft.rfft(seg * np.hanning(N)[:, None], axis=0)) ** 2).sum(1)
            spec = pw if spec is None else spec + pw
            nwin += 1
    if spec is None:
        return {}
    spec = spec / nwin / (N * fs)
    out = {"nwin": nwin}
    for lo, hi in ((0.3, 4), (4, 10), (10, 20), (20, 50)):
        m = (f >= lo) & (f < hi)
        out[f"acc_rms_{lo:g}_{hi:g}hz"] = float(math.sqrt(2 * spec[m].sum() * (f[1] - f[0]) * N / N))
    return out


def posecb_summary(run_dir: str, phase: str, posecb: np.ndarray) -> Dict:
    """Callback de pose: ritmo, llegada menos marca y, con matriz completa (trazas v2), comparacion con la pose
    consultada DESPUES de estimar la relacion fija entre ambas (ejes del mundo, extrinseco, desfase temporal)."""
    if posecb.size < 10:
        return {}
    tc = posecb["mono_ns"].astype(np.float64) * NS
    lat = tc - posecb["sdk_ts"].astype(np.float64)
    out = {"posecb_hz": float((posecb.size - 1) / (tc[-1] - tc[0])) if tc[-1] > tc[0] else float("nan"),
           "arrival_minus_ts_ms_p50": pct(lat, 50) * 1e3, "arrival_minus_ts_ms_p95": pct(lat, 95) * 1e3,
           "complete_matrix": "m" in posecb.dtype.names}
    if out["complete_matrix"] and posecb.size >= 40:
        conv = lab_conventions.analyze(run_dir, None if phase == "todo" else phase)
        out["convention"] = conv
    return out


def posecb_vs_poll(posecb: np.ndarray, poll: np.ndarray) -> Dict:
    """OBSOLETO (trazas v1): comparaba la pose del callback como si fuera [p, q]; el SDK entrega una matriz."""
    if posecb.size < 10 or poll.size < 10:
        return {}
    ok = (poll["rc"] == 0) & (poll["status"] == 0)
    tp = poll["t_req_ns"][ok].astype(np.float64) * NS
    pp = poll["pose"][ok][:, :3].astype(np.float64)
    if tp.size < 10:
        return {}
    tc = posecb["mono_ns"].astype(np.float64) * NS
    lat = tc - posecb["sdk_ts"].astype(np.float64)
    out = {"posecb_hz": float((posecb.size - 1) / (tc[-1] - tc[0])) if tc[-1] > tc[0] else float("nan")}
    same = abs(np.median(lat)) < 5.0
    out["sdk_ts_same_clock"] = bool(same)
    if same:
        out["vio_latency_ms_p50"] = pct(lat, 50) * 1e3
        out["vio_latency_ms_p95"] = pct(lat, 95) * 1e3
        tq = posecb["sdk_ts"].astype(np.float64)  # instante al que se refiere la pose VIO
    else:
        tq = tc
    m = (tq > tp[0]) & (tq < tp[-1])
    if m.sum() < 5:
        return out
    pi = np.stack([np.interp(tq[m], tp, pp[:, j]) for j in range(3)], 1)
    d = np.linalg.norm(posecb["pose"][m][:, :3].astype(np.float64) - pi, axis=1) * 1000.0
    out["cb_minus_poll_mm_p50"] = pct(d, 50)
    out["cb_minus_poll_mm_p95"] = pct(d, 95)
    # suavidad propia de la pose callback: 2a diferencia (mm) a 25 Hz
    pc = posecb["pose"][:, :3].astype(np.float64)
    if pc.shape[0] > 5:
        dd = np.linalg.norm(np.diff(pc, 2, axis=0), axis=1) * 1000.0
        out["cb_second_diff_mm_p95"] = pct(dd, 95)
    return out


def render_stats(render: np.ndarray, vsync: np.ndarray) -> Dict:
    if render.size < 10:
        return {}
    sw = render[render["swapped"] == 1]
    out = {"frames": int(render.size), "swapped": int(sw.size)}
    if sw.size > 3:
        d = np.diff(sw["swap_done_ns"].astype(np.float64)) * 1e-6
        age = (sw["swap_done_ns"].astype(np.float64) - sw["pose_ns"].astype(np.float64)) * 1e-6
        out.update({"swap_interval_p50_ms": pct(d, 50), "swap_interval_p99_ms": pct(d, 99),
                    "swaps_over_25ms": int((d > 25).sum()), "pose_age_at_swap_p50_ms": pct(age, 50),
                    "pose_age_at_swap_p95_ms": pct(age, 95)})
        wq = sw[sw["n_quads"] + sw["n_lines"] > 0]
        out["frames_with_content"] = int(wq.size)
    if vsync.size > 3:
        dv = np.diff(vsync["mono_ns"].astype(np.float64)) * 1e-6
        out["vsync_p50_ms"] = pct(dv, 50)
        out["vsync_p99_ms"] = pct(dv, 99)
    return out


# ------------------------------------------------------------------------------------------------ CPU
def cpu_by_thread(system: List[Dict], t0: int, t1: int) -> Dict:
    acc = defaultdict(list)
    board = []
    for s in system:
        m = s.get("mono_ns")
        if m is None or not (t0 <= m < t1):
            continue
        board.append(float(np.mean(s.get("core_pct", [0]))))
        tot = defaultdict(float)
        for pid, d in s.get("procs", {}).items():
            cmd = d.get("cmd", "")
            if "anda_carina_owner" in cmd:
                proc = "owner"
            elif "carina_probe" in cmd:
                proc = "probe"
            else:
                proc = "python" if "python" in cmd else "native"
            for k, v in d.get("thr", {}).items():
                name = k.split(":", 1)[1] if ":" in k else k
                tot[f"{proc}:{name}"] += v[0]
                tot[f"{proc}:TOTAL"] += v[0]
        for k, v in tot.items():
            acc[k].append(v)
    n = max(1, len(board))
    out = {k: float(np.sum(v) / n) for k, v in acc.items()}
    top = dict(sorted(out.items(), key=lambda kv: -kv[1])[:12])
    return {"board_pct_mean": float(np.mean(board)) if board else float("nan"), "threads_pct": top}


# ------------------------------------------------------------------------------------------------ informe
def analyze_run(run_dir: str) -> Dict:
    run = load_run(run_dir)
    sdkv = run["sdk"].get("sdk_version") or run["meta"].get("sdk_version") or ""
    res = {"run": os.path.basename(os.path.normpath(run_dir)), "meta": run["meta"], "phases": {},
           "sdk_version": sdkv or "desconocido", "sdk_runtime": run["sdk_runtime"],
           "sdk_libs": {k: v.get("sha256", "")[:12] for k, v in run["sdk"].get("libs", {}).items()}}
    # coherencia: la version pedida debe coincidir con la que informa el SDK cargado
    if sdkv and run["sdk_runtime"] and f"version={sdkv}" not in run["sdk_runtime"]:
        res["sdk_mismatch"] = True
    res["events"] = [e for e in run["events"] if e.get("kind") not in ("SDK_CALL_BEGIN", "NATIVE_LOG")][:200]
    res["native_log_events"] = [e["detail"] for e in run["events"] if e.get("kind") == "NATIVE_LOG"
                                and any(k in e["detail"] for k in (
                                    "Guard", "Level", "frozen", "teardown", "observe", "Carina lifecycle",
                                    "Carina L1 ", "Carina L2 ", "Carina L3 ", "Carina owner"))][:200]
    for name, t0, t1 in phases(run):
        ph = {"dur_s": (t1 - t0) * NS}
        imu = sl(run["imu"], "mono_ns", t0, t1)
        st = sl(run["stereo"], "mono_ns", t0, t1)
        pc = sl(run["posecb"], "mono_ns", t0, t1)
        vs = sl(run["vsync"], "mono_ns", t0, t1)
        po = sl(run["poll"], "t_req_ns", t0, t1)
        rd = sl(run["render"], "f_start_ns", t0, t1)
        ph["imu"] = stream_stats(imu)
        ph["imu"]["clock"] = clock_offset(imu)
        ph["stereo"] = stream_stats(st)
        ph["stereo"]["clock"] = clock_offset(st)
        if st.size:
            ph["stereo"]["mean_l"] = float(np.mean(st["mean_l"]))
            ph["stereo"]["grad_l"] = float(np.mean(st["grad_l"]))
            ph["stereo"]["grad_r"] = float(np.mean(st["grad_r"]))
        ph["imu_frozen_s"] = imu_freeze(imu, st, t0, t1)
        ph["activity"] = activity(run["imu"], t0, t1)
        ph["poll"] = poll_stats(po)
        if po.size:
            imu_ext = sl(run["imu"], "mono_ns", t0 - 50_000_000, t1)
            _, age = pose_sample_times(po, imu_ext)
            ok = (po["rc"] == 0) & (po["status"] == 0)
            ph["poll"]["pose_age_ms_p50"] = pct(age[ok], 50) * 1e3
            ph["poll"]["pose_age_ms_p95"] = pct(age[ok], 95) * 1e3
            ph["jumps"] = correction_jumps(po, st, imu=imu_ext)
            ph["hf"] = hf_power(po, imu=imu_ext)
        ph["posecb"] = posecb_summary(run_dir, name, pc) if (name == "todo" or ph["dur_s"] >= 5) else {}
        ph["render"] = render_stats(rd, vs)
        ph["cpu"] = cpu_by_thread(run["system"], t0, t1)
        res["phases"][name] = ph
    return res


def fmt(v, nd=1):
    if v is None or (isinstance(v, float) and not math.isfinite(v)):
        return "–"
    if isinstance(v, float):
        return f"{v:.{nd}f}"
    return str(v)


def to_markdown(results: List[Dict]) -> str:
    L = ["# Laboratorio Carina · informe", ""]
    for r in results:
        line = f"- **{r['run']}** · SDK {r['sdk_version']}"
        if r.get("sdk_runtime"):
            line += f" · cargado: `{r['sdk_runtime'][:160]}`"
        if r.get("sdk_mismatch"):
            line += " · **AVISO: la version cargada no coincide con la pedida**"
        L.append(line)
    L.append("")
    hdr = ("| Ejecución | SDK | Fase | s | Actividad IMU | IMU Hz | Estéreo Hz | VIO Hz | IMU congelada s | Pose estable % "
           "| Edad pose p95 ms | Saltos/s | Salto p95 mm | mm/s corregidos | Acc 4–10 Hz | Acc 10–20 Hz "
           "| cb llegada−marca ms | cb vs poll rot p50 ° | cb vs poll tras. p50 mm | Edad render p95 ms | MsckfVio % | Placa % |")
    L += [hdr, "|" + "|".join(["---"] * (hdr.count("|") - 1)) + "|"]
    for r in results:
        for name, ph in r["phases"].items():
            j = ph.get("jumps", {})
            hf = ph.get("hf", {})
            cb = ph.get("posecb", {})
            conv = cb.get("convention", {}) if isinstance(cb, dict) else {}
            cpu = ph.get("cpu", {})
            act = ph.get("activity", {})
            msckf = sum(v for k, v in cpu.get("threads_pct", {}).items() if "Msckf" in k)
            L.append("| " + " | ".join([
                r["run"], r["sdk_version"], name, fmt(ph["dur_s"], 0),
                (f"{act.get('label', '–')} ({fmt(100 * act.get('walk_frac', float('nan')), 0)} % marcha)" if act else "–"),
                fmt(ph["imu"].get("hz"), 0), fmt(ph["stereo"].get("hz")), fmt(cb.get("posecb_hz")),
                fmt(ph.get("imu_frozen_s")), fmt(100 * ph["poll"].get("stable_frac", float("nan")), 0),
                fmt(ph["poll"].get("pose_age_ms_p95")),
                fmt(j.get("jumps_per_s")), fmt(j.get("jump_mm_p95")), fmt(j.get("jump_mm_sum_per_s")),
                fmt(hf.get("acc_rms_4_10hz"), 2), fmt(hf.get("acc_rms_10_20hz"), 2),
                fmt(cb.get("arrival_minus_ts_ms_p50")), fmt(conv.get("rot_resid_deg_p50"), 2),
                fmt(conv.get("trans_resid_mm_p50")),
                fmt(ph.get("render", {}).get("pose_age_at_swap_p95_ms")), fmt(msckf, 0), fmt(cpu.get("board_pct_mean"), 0),
            ]) + " |")
    L.append("")
    L.append("cb vs poll: solo con trazas v2 (matriz completa del callback) y tras ajustar ejes del mundo, extrínseco "
             "y desfase (lab_conventions.py). Con trazas v1 se deja vacío: no son comparables.")
    L.append("")
    for r in results:
        if r.get("native_log_events") or r.get("events"):
            L.append(f"## Eventos · {r['run']}")
            for e in r.get("events", []):
                if e.get("kind") in ("SDK_CALL_END", "SDK_CALL_SLOW", "SDK_HANG", "IMU_RESUMED", "IMU_DEAD_AFTER_RECREATE",
                                     "FIRST_STABLE", "L2_BEGIN", "L2_END", "SDK_THREADS", "SDK_IDENTITY", "EXPOSURE"):
                    L.append(f"- `{e['kind']}` {e.get('detail', '')}")
            for d in r.get("native_log_events", []):
                L.append(f"- {d}")
            L.append("")
    return "\n".join(L)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--json", default="")
    ap.add_argument("--md", default="")
    a = ap.parse_args(argv)
    results = []
    for r in a.runs:
        try:
            results.append(analyze_run(r))
        except FileNotFoundError as e:
            print(f"{r}: {e}", file=sys.stderr)
    md = to_markdown(results)
    print(md)
    if a.json:
        with open(a.json, "w") as fh:
            json.dump(results, fh, indent=1, default=float)
    if a.md:
        with open(a.md, "w") as fh:
            fh.write(md + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())

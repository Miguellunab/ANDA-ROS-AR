#!/usr/bin/env python3
"""Carga unificada de trazas del laboratorio Carina para el estudio de fusion espacial (solo numpy).

Unifica relojes: todas las marcas se expresan en segundos de CLOCK_MONOTONIC de la placa.
  * IMU: la marca del SDK (``sdk_ts``) es regular a 1 kHz; su desfase con la llegada monotona es constante salvo
    el retardo de entrega. Se estima el desfase con la envolvente inferior (percentil 1 de llegada - marca) y se
    usa ``t = sdk_ts + desfase`` como instante fisico de cada muestra.
  * Poses ``get_gl_pose``: el SDK propaga hasta la ultima muestra IMU recibida, no hasta la llamada. El instante
    de la pose es el de la ultima IMU llegada antes de la consulta. Las repeticiones exactas se descartan.
"""
from __future__ import annotations

import os
import sys
from dataclasses import dataclass, field
from typing import Dict, List, Optional

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "carina_lab"))
from lab_trace import load_run  # noqa: E402

G = 9.80665
RUNS_DIR = os.environ.get("CARINA_LAB_RUNS", "/Volumes/HumanDev/ANDA/Results/unoq-carina-lab-20261211/runs")


def quat_to_mat(q: np.ndarray) -> np.ndarray:
    q = np.asarray(q, dtype=np.float64)
    n = np.linalg.norm(q, axis=-1, keepdims=True)
    n[n == 0] = 1.0
    w, x, y, z = np.moveaxis(q / n, -1, 0)
    r = np.empty(q.shape[:-1] + (3, 3))
    r[..., 0, 0] = 1 - 2 * (y * y + z * z)
    r[..., 0, 1] = 2 * (x * y - z * w)
    r[..., 0, 2] = 2 * (x * z + y * w)
    r[..., 1, 0] = 2 * (x * y + z * w)
    r[..., 1, 1] = 1 - 2 * (x * x + z * z)
    r[..., 1, 2] = 2 * (y * z - x * w)
    r[..., 2, 0] = 2 * (x * z - y * w)
    r[..., 2, 1] = 2 * (y * z + x * w)
    r[..., 2, 2] = 1 - 2 * (x * x + y * y)
    return r


def kabsch(u: np.ndarray, v: np.ndarray) -> np.ndarray:
    """R que minimiza sum ||R u_i - v_i||^2."""
    h = u.T @ v
    uu, _, vt = np.linalg.svd(h)
    d = np.sign(np.linalg.det(vt.T @ uu.T))
    return vt.T @ np.diag([1.0, 1.0, d]) @ uu.T


@dataclass
class Run:
    name: str
    stage: str
    # IMU (1 kHz)
    imu_t: np.ndarray        # s mono (instante fisico)
    imu_arr: np.ndarray      # s mono (llegada al proceso)
    acc: np.ndarray          # (N,3) m/s^2, marco IMU
    gyr: np.ndarray          # (N,3) rad/s
    # poses get_gl_pose (sin repeticiones)
    pose_t: np.ndarray       # s mono: instante de la ultima IMU usada por la pose
    pose_req: np.ndarray     # s mono: instante de la consulta
    pos: np.ndarray          # (M,3) marco GL (x der, y arriba, z atras)
    quat: np.ndarray         # (M,4) w,x,y,z
    status: np.ndarray
    gen: np.ndarray
    pred: np.ndarray         # (M,7) prediccion del SDK (si la hubo; NaN si no)
    # callback de pose del VIO (marco de mundo distinto)
    cb_t: np.ndarray
    cb_arr: np.ndarray
    cb_m: np.ndarray
    stereo_arr: np.ndarray
    markers: List[Dict] = field(default_factory=list)
    t0: float = 0.0
    r_bi: Optional[np.ndarray] = None   # IMU -> cuerpo del SDK
    meta: Dict = field(default_factory=dict)

    def phase_at(self, t: np.ndarray) -> np.ndarray:
        out = np.array(["-"] * len(t), dtype=object)
        mk = [(m["mono_ns"] * 1e-9, m.get("phase") or m.get("name") or m.get("label") or "?")
              for m in self.markers if "mono_ns" in m]
        mk.sort()
        for i, (ts, ph) in enumerate(mk):
            te = mk[i + 1][0] if i + 1 < len(mk) else 1e18
            out[(t >= ts) & (t < te)] = ph
        return out


def load(name: str, runs_dir: str = RUNS_DIR, poll_hz: float = 60.0) -> Run:
    """``poll_hz``: submuestrea las consultas al ritmo del bucle de pose nativo (E0 consulta a 500 Hz)."""
    d = name if os.path.isdir(name) else os.path.join(runs_dir, name)
    name = os.path.basename(os.path.normpath(d))
    r = load_run(d)
    imu = r["imu"]
    arr = imu["mono_ns"].astype(np.float64) * 1e-9
    sdk = imu["sdk_ts"].astype(np.float64)
    off = np.percentile(arr - sdk, 1.0)
    imu_t = sdk + off
    order = np.argsort(imu_t, kind="stable")
    imu_t, arr = imu_t[order], arr[order]
    acc = imu["v"][order, :3].astype(np.float64)
    gyr = imu["v"][order, 3:].astype(np.float64)

    poll = r["poll"]
    req = poll["t_req_ns"].astype(np.float64) * 1e-9
    ok = poll["rc"] == 0
    if poll_hz and len(req) > 2 and np.median(np.diff(req)) < 0.5 / poll_hz:
        sel = np.zeros(len(req), bool)
        last = -1e9
        for i in range(len(req)):
            if req[i] - last >= 1.0 / poll_hz - 0.0005:
                sel[i] = True
                last = req[i]
        ok &= sel
    # ultima IMU llegada antes de la consulta (por llegada, no por marca)
    arr_sorted = np.sort(arr)
    idx = np.searchsorted(arr_sorted, req, side="right") - 1
    # instante fisico de esa muestra: la marca mas reciente entre las llegadas <= req
    imu_t_by_arr = imu_t[np.argsort(arr, kind="stable")]
    cummax_t = np.maximum.accumulate(imu_t_by_arr)
    pose_t = np.where(idx >= 0, cummax_t[np.clip(idx, 0, None)], np.nan)
    pose = poll["pose"].astype(np.float64)
    keep = ok & np.isfinite(pose).all(1) & np.isfinite(pose_t)
    # descarta repeticiones exactas de la pose anterior
    same = np.zeros(len(pose), bool)
    same[1:] = np.all(pose[1:] == pose[:-1], axis=1)
    keep &= ~same
    pred = poll["pred"].astype(np.float64)
    pred_ok = (poll["pred_rc"] == 0) & (poll["pred_status"] == 0)
    pred[~pred_ok] = np.nan

    cb = r["posecb"]
    cb_m = np.zeros((0, 16))
    cb_t = np.zeros(0)
    cb_arr = np.zeros(0)
    if len(cb) and "m" in cb.dtype.names:
        cb_m = cb["m"].astype(np.float64)
        cb_arr = cb["mono_ns"].astype(np.float64) * 1e-9
        cb_t = cb["sdk_ts"].astype(np.float64) + off   # mismo reloj que la IMU (verificado: latencia 40-130 ms)
    st = r["stereo"]
    run = Run(
        name=name, stage=str(r["meta"].get("stage", (name.split("_") + ["?", "?", "?"])[2])),
        imu_t=imu_t, imu_arr=arr, acc=acc, gyr=gyr,
        pose_t=pose_t[keep], pose_req=req[keep], pos=pose[keep, :3], quat=pose[keep, 3:7],
        status=poll["status"][keep].astype(int), gen=poll["gen"][keep].astype(np.int64), pred=pred[keep],
        cb_t=cb_t, cb_arr=cb_arr, cb_m=cb_m, stereo_arr=st["mono_ns"].astype(np.float64) * 1e-9,
        markers=r["markers"], t0=float(imu_t[0]), meta=r["meta"],
    )
    run.r_bi = fit_imu_to_body(run)
    run.meta["_imu_offset"] = float(off)
    run.meta["_dir"] = d
    return run


def fit_imu_to_body(run: Run) -> np.ndarray:
    """Rotacion fija IMU->cuerpo del SDK: alinea la fuerza especifica en reposo con la gravedad (eje +Y GL)."""
    ok = run.status == 0
    if ok.sum() < 50:
        return np.eye(3)
    us, vs = [], []
    it = run.imu_t
    for i in np.flatnonzero(ok)[::3]:
        a = np.searchsorted(it, run.pose_t[i] - 0.02)
        b = np.searchsorted(it, run.pose_t[i])
        if b - a < 10:
            continue
        f = run.acc[a:b].mean(0)
        g = np.linalg.norm(run.gyr[a:b], axis=1).max()
        nf = np.linalg.norm(f)
        if g > 0.15 or abs(nf - G) > 0.4:
            continue
        rwb = quat_to_mat(run.quat[i])
        us.append(f / nf)
        vs.append(rwb.T @ np.array([0.0, 1.0, 0.0]))
    if len(us) < 30:
        return np.eye(3)
    return kabsch(np.array(us), np.array(vs))


def apply_divergence_guard(run: Run) -> int:
    """Reproduce la guardia de divergencia nativa (anda_ar_linux.cpp) sobre las poses crudas.

    Las poses que la guardia habria ocultado (y su retencion de 450 ms) pasan a status=1, como en el binario: el
    estimador y las metricas ven exactamente lo que veria el render. Devuelve el numero de disparos.
    Aproximacion: la cinematica IMU (gyr, |a|-g) se calcula sobre la ventana de 16 ms previa a cada pose.
    """
    st = run.status.copy()
    win: List = []
    vh: List = []
    hi = ramp = 0
    latch_until = -1e9
    fires = 0
    it = run.imu_t
    for i in range(len(st)):
        t = run.pose_req[i]
        if st[i] != 0:
            win, vh, hi, ramp = [], [], 0, 0
            continue
        if t < latch_until:
            st[i] = 1
            continue
        a, b = np.searchsorted(it, run.pose_t[i] - 0.0167), np.searchsorted(it, run.pose_t[i], side="right")
        if b > a:
            am = run.acc[a:b].mean(0)
            acc_dev = abs(float(np.linalg.norm(am)) - 9.81)
            gyr = float(np.sqrt(np.mean(np.sum(run.gyr[a:b] ** 2, axis=1))))
        else:
            acc_dev, gyr = 0.0, 0.0
        p = run.pos[i]
        step = 0.0
        if win and t - win[-1][0] <= 0.25:
            step = float(np.linalg.norm(p - win[-1][1]))
        win.append((t, p, acc_dev))
        while len(win) > 2 and t - win[0][0] > 0.28:
            win.pop(0)
        dtw = t - win[0][0]
        vwin = float(np.linalg.norm(p - win[0][1]) / dtw) if dtw >= 0.14 else 0.0
        acc_mean = float(np.mean([w[2] for w in win]))
        vh.append((t, vwin))
        while len(vh) > 2 and t - vh[0][0] > 0.85:
            vh.pop(0)
        dv = vwin - vh[0][1] if t - vh[0][0] >= 0.55 else 0.0
        hi = min(hi + 1, 20) if vwin > 1.75 else max(hi - 1, 0)
        ramp = min(ramp + 1, 20) if (vwin > 1.35 and dv >= 0.65 and gyr < 1.0 and acc_mean < 1.3) else max(ramp - 1, 0)
        if step > 0.14 or hi >= 6 or ramp >= 6:
            fires += 1
            st[i] = 1
            latch_until = t + 0.45
            win, vh, hi, ramp = [], [], 0, 0
    run.status = st
    return fires

#!/usr/bin/env python3
"""Convenciones de las dos poses de Carina: get_gl_pose (consulta) frente al callback de pose del VIO.

Lo que ha comprobado el laboratorio (E0 del 11-dic, SDK 2.4.1):
  * get_gl_pose rellena 7 floats [px, py, pz, qw, qx, qy, qz] en marco OpenGL (x der, y arriba, z atras), Twb.
  * El callback de pose NO usa ese formato aunque el header lo documente: entrega una matriz 4x4 por columnas
    (16 floats; los indices 3, 7 y 11 valen 0 y la traslacion esta en 12..14). Las trazas v1 solo copiaban
    7 floats (columna 0 y 3 elementos de la columna 1): sirven para la rotacion, no para la traslacion.
  * La marca del callback es CLOCK_MONOTONIC en segundos (mismo reloj que las marcas del laboratorio).

Este modulo estima, sin suponer convenciones, la relacion  R_cb(t) = A · R_poll(t + dt) · B  (A: cambio de
ejes del mundo, B: extrinseco cuerpo->camara, dt: desfase entre la marca del callback y la pose consultada) y,
con trazas v2, la traslacion  p_cb = A p_poll + A R_poll l + c  (l: brazo de palanca, c: origen).
Solo despues de quitar esa relacion fija tiene sentido hablar de "error" entre ambas poses.

Uso: python3 lab_conventions.py RUN [--phase giros]
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
from typing import Dict, Optional

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lab_analysis import quat_to_mat  # noqa: E402
from lab_trace import load_run  # noqa: E402


def proj_so3(M: np.ndarray) -> np.ndarray:
    U, _, Vt = np.linalg.svd(M)
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(U @ Vt))])
    return U @ D @ Vt


def rot_angle_deg(R: np.ndarray) -> np.ndarray:
    tr = np.einsum("...ii->...", R)
    return np.degrees(np.arccos(np.clip((tr - 1.0) / 2.0, -1.0, 1.0)))


def cb_matrices(posecb: np.ndarray) -> Dict[str, np.ndarray]:
    """Rotacion (N,3,3) y, si hay 16 floats, traslacion (N,3) del callback (matriz por columnas)."""
    m = posecb["m"].astype(np.float64) if "m" in posecb.dtype.names else None
    if m is not None:
        R = np.stack([m[:, 0:3], m[:, 4:7], m[:, 8:11]], axis=2)
        return {"R": R, "p": m[:, 12:15], "complete": True,
                "homog_ok": bool(np.allclose(m[:, [3, 7, 11]], 0, atol=1e-5) and np.allclose(m[:, 15], 1, atol=1e-4))}
    v = posecb["pose"].astype(np.float64)
    c0, c1 = v[:, 0:3], v[:, 4:7]
    R = np.stack([c0, c1, np.cross(c0, c1)], axis=2)
    return {"R": R, "p": None, "complete": False, "homog_ok": bool(np.allclose(v[:, 3], 0, atol=1e-5))}


def poll_interp(poll: np.ndarray, t: np.ndarray):
    """Pose consultada (R, p) en los instantes t (s, monotono). Rotacion por vecino mas cercano + slerp lineal."""
    ok = (poll["rc"] == 0) & (poll["status"] == 0)
    tp = poll["t_req_ns"][ok].astype(np.float64) * 1e-9
    pp = poll["pose"][ok][:, :3].astype(np.float64)
    qp = poll["pose"][ok][:, 3:7].astype(np.float64)
    gen = poll["gen"][ok]
    valid = (t > tp[0]) & (t < tp[-1])
    i = np.clip(np.searchsorted(tp, t), 1, tp.size - 1)
    valid &= (tp[i] - tp[i - 1]) < 0.02
    w = np.clip((t - tp[i - 1]) / np.maximum(tp[i] - tp[i - 1], 1e-9), 0, 1)
    p = pp[i - 1] * (1 - w)[:, None] + pp[i] * w[:, None]
    q0, q1 = qp[i - 1], qp[i].copy()
    q1[(q0 * q1).sum(1) < 0] *= -1
    q = q0 * (1 - w)[:, None] + q1 * w[:, None]
    return quat_to_mat(q), p, valid, gen[i]


def fit_two_sided(Rc: np.ndarray, Rp: np.ndarray, iters: int = 30):
    """A, B en SO(3) que minimizan sum ||Rc - A Rp B||."""
    A = np.eye(3)
    B = np.eye(3)
    for _ in range(iters):
        A = proj_so3(np.einsum("nij,nkj->ik", Rc, np.einsum("nij,jk->nik", Rp, B)))
        B = proj_so3(np.einsum("nji,njk->ik", np.einsum("ij,njk->nik", A, Rp), Rc))
    res = rot_angle_deg(np.einsum("nji,njk->nik", Rc, np.einsum("ij,njk,kl->nil", A, Rp, B)))
    return A, B, res


def analyze(run_dir: str, phase: Optional[str] = None, dt_range_ms=(-150, 60), dt_step_ms=2.0) -> Dict:
    run = load_run(run_dir)
    cb = run["posecb"]
    po = run["poll"]
    if cb.size < 20 or po.size < 100:
        return {"error": "sin datos de callback o consulta"}
    if phase:
        mk = [m for m in run["markers"] if "phase" in m]
        for k, m in enumerate(mk):
            if m["phase"] == phase:
                t0 = m["mono_ns"]
                t1 = mk[k + 1]["mono_ns"] if k + 1 < len(mk) else 1 << 62
                cb = cb[(cb["mono_ns"] >= t0) & (cb["mono_ns"] < t1)]
                break
    C = cb_matrices(cb)
    ts = cb["sdk_ts"].astype(np.float64)
    out: Dict = {"run": os.path.basename(os.path.normpath(run_dir)), "phase": phase or "todo",
                 "cb_complete_matrix": C["complete"], "cb_homogeneous_ok": C["homog_ok"], "n_cb": int(cb.size)}
    arr = cb["mono_ns"].astype(np.float64) * 1e-9
    out["cb_arrival_minus_ts_ms_p50"] = float(np.median(arr - ts) * 1e3)
    best = None
    for dt_ms in np.arange(dt_range_ms[0], dt_range_ms[1] + 1e-9, dt_step_ms):
        Rp, pp, valid, gen = poll_interp(po, ts + dt_ms * 1e-3)
        if valid.sum() < 20:
            continue
        A, B, res = fit_two_sided(C["R"][valid], Rp[valid])
        score = float(np.median(res))
        if best is None or score < best[0]:
            best = (score, dt_ms, A, B, res, valid, Rp, pp)
    if best is None:
        out["error"] = "sin solape temporal"
        return out
    score, dt_ms, A, B, res, valid, Rp, pp = best
    out["dt_ms"] = float(dt_ms)
    out["rot_resid_deg_p50"] = float(np.percentile(res, 50))
    out["rot_resid_deg_p95"] = float(np.percentile(res, 95))
    out["A_world"] = np.round(A, 4).tolist()
    out["B_body"] = np.round(B, 4).tolist()
    out["A_angle_deg"] = float(rot_angle_deg(A))
    out["B_angle_deg"] = float(rot_angle_deg(B))
    if C["complete"]:
        # p_cb = A p_poll + A R_poll l + c  -> minimos cuadrados en (l, c)
        pc = C["p"][valid]
        Rpv = Rp[valid]
        ppv = pp[valid]
        y = (pc - ppv @ A.T).reshape(-1)
        X = np.zeros((pc.shape[0] * 3, 6))
        for n in range(pc.shape[0]):
            X[3 * n:3 * n + 3, 0:3] = A @ Rpv[n]
            X[3 * n:3 * n + 3, 3:6] = np.eye(3)
        sol, *_ = np.linalg.lstsq(X, y, rcond=None)
        resid = (y - X @ sol).reshape(-1, 3)
        d = np.linalg.norm(resid, axis=1) * 1000.0
        out["lever_arm_m"] = np.round(sol[0:3], 4).tolist()
        out["origin_offset_m"] = np.round(sol[3:6], 4).tolist()
        out["trans_resid_mm_p50"] = float(np.percentile(d, 50))
        out["trans_resid_mm_p95"] = float(np.percentile(d, 95))
        raw = np.linalg.norm(pc - ppv, axis=1) * 1000.0
        out["trans_raw_diff_mm_p50"] = float(np.percentile(raw, 50))
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--phase", action="append", default=None)
    ap.add_argument("--json", default="")
    a = ap.parse_args(argv)
    res = []
    for r in a.runs:
        for ph in (a.phase or [None]):
            o = analyze(r, ph)
            res.append(o)
            print(json.dumps(o, ensure_ascii=False))
    if a.json:
        json.dump(res, open(a.json, "w"), indent=1)
    return 0


if __name__ == "__main__":
    sys.exit(main())

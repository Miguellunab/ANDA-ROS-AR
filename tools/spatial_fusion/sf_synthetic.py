#!/usr/bin/env python3
"""Prueba con verdad conocida: marcha sintetica + IMU a 1 kHz + un "SDK" que imita lo medido en la UNO Q.

Las metricas de sf_replay.py usan la IMU como referencia de alta frecuencia y por eso favorecen a la fusion por
construccion.  Aqui la verdad es la trayectoria simulada, asi que el error de cada estimador es absoluto.

Modelo del SDK (calibrado para que la pose "raw" sintetica reproduzca las estadisticas reales, ver informe):
  * VIO a 25 Hz con latencia 45-110 ms; su estimacion en el instante de la camara = verdad + ruido blanco
    (1,5 mm, 0,05 grados) + error de guinada que cambia a saltos persistentes durante la marcha.
  * Entre actualizaciones el SDK propaga con la IMU con un sesgo y una velocidad erroneos que se renuevan en cada
    actualizacion (diente de sierra: deriva de decenas de mm/s y vuelta atras en cada fotograma).
  * La consulta a 60 Hz devuelve esa propagacion hasta la ultima IMU.
Movimientos reales incluidos: giro de cabeza de 40 grados en 0,4 s, paso lateral de 0,3 m en 0,5 s, cabeceo.

Uso: python3 sf_synthetic.py [--seeds 5] [--json out.json]
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from sf_data import Run  # noqa: E402
from sf_estimators import R_BI_DEFAULT, make, quat_to_mat1, mat_to_quat1, so3_exp, so3_log  # noqa: E402
from sf_replay import ANCHOR_DIST, ANCHOR_U, PX_PER_RAD, filtfilt, replay  # noqa: E402

G = np.array([0.0, 9.80665, 0.0])
FS_IMU = 1000.0


def smoothstep(x):
    x = np.clip(x, 0, 1)
    return x * x * (3 - 2 * x)


def truth(T=60.0, seed=0):
    rng = np.random.default_rng(seed)
    t = np.arange(0, T, 1 / FS_IMU)
    walk = smoothstep((t - 10) / 1.5) * (1 - smoothstep((t - 50) / 1.5))     # 0 parado, 1 andando
    f_step = 1.8 + 0.1 * rng.standard_normal()
    phase0 = rng.uniform(0, 2 * np.pi)
    speed = 1.0
    z = -np.cumsum(walk * speed) / FS_IMU
    x = 0.02 * walk * np.sin(np.pi * f_step * t + phase0)                       # balanceo lateral (medio paso)
    y = 1.6 + 0.025 * walk * np.sin(2 * np.pi * f_step * t + phase0)            # rebote vertical por paso
    x = x + 0.3 * smoothstep((t - 30) / 0.5)                                    # paso lateral real 0,3 m en 0,5 s
    # sway en reposo
    x = x + 0.004 * np.sin(2 * np.pi * 0.3 * t) * (1 - walk)
    pos = np.stack([x, y, z], 1)
    yaw = np.radians(5 * walk * np.sin(np.pi * f_step * t + 1.0) + 40 * smoothstep((t - 20) / 0.4)
                     - 40 * smoothstep((t - 24) / 0.6))
    pitch = np.radians(-15 + 2 * walk * np.sin(2 * np.pi * f_step * t + 0.5) + 10 * smoothstep((t - 40) / 0.3)
                       - 10 * smoothstep((t - 42) / 0.3))
    roll = np.radians(1.5 * walk * np.sin(np.pi * f_step * t))
    R = np.array([_ypr(a, b, c) for a, b, c in zip(yaw, pitch, roll)])
    return t, pos, R, walk


def _ypr(yaw, pitch, roll):
    cy, sy = math.cos(yaw), math.sin(yaw)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cr, sr = math.cos(roll), math.sin(roll)
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    Rx = np.array([[1, 0, 0], [0, cp, -sp], [0, sp, cp]])
    Rz = np.array([[cr, -sr, 0], [sr, cr, 0], [0, 0, 1]])
    return Ry @ Rx @ Rz


def imu_from_truth(t, pos, R, rng, acc_noise=0.10, gyr_noise=0.0012, ba=(0.08, -0.05, 0.12), bg=(0.018, 0.010, -0.0015)):
    dt = 1 / FS_IMU
    vel = np.gradient(pos, dt, axis=0)
    acc_w = np.gradient(vel, dt, axis=0)
    n = len(t)
    f_b = np.einsum("nji,nj->ni", R, acc_w + G)                 # R^T (a + g), cuerpo
    f_i = f_b @ R_BI_DEFAULT                                     # R_bi^T f_b (filas)
    w_b = np.zeros((n, 3))
    for i in range(1, n):
        w_b[i] = so3_log(R[i - 1].T @ R[i]) / dt
    w_b[0] = w_b[1]
    w_i = w_b @ R_BI_DEFAULT
    acc = f_i + np.array(ba) + acc_noise * rng.standard_normal((n, 3))
    gyr = w_i + np.array(bg) + gyr_noise * rng.standard_normal((n, 3))
    return acc, gyr, vel


class SdkSim:
    """Imitacion del comportamiento del SDK en la placa (no de su algoritmo)."""

    def __init__(self, t, pos, R, vel, walk, acc, gyr, rng, cam_hz=25.0, lat=(0.045, 0.110),
                 vel_err=0.05, bias_err=0.35, yaw_jump_rate=0.6, yaw_jump_deg=4.0, white_pos=0.0015,
                 white_rot_deg=0.05):
        self.t, self.pos, self.R, self.vel, self.walk = t, pos, R, vel, walk
        self.acc, self.gyr, self.rng = acc, gyr, rng
        self.cam_t = np.arange(0.2, t[-1] - 0.2, 1 / cam_hz)
        self.lat = rng.uniform(*lat, size=len(self.cam_t))
        self.arr_t = self.cam_t + self.lat
        self.vel_err, self.bias_err = vel_err, bias_err
        self.white_pos, self.white_rot = white_pos, math.radians(white_rot_deg)
        # error de guinada persistente que cambia a saltos durante la marcha
        yaw_err = np.zeros(len(self.cam_t))
        cur = 0.0
        for k in range(len(self.cam_t)):
            w = walk[int(self.cam_t[k] * FS_IMU)]
            if rng.random() < yaw_jump_rate * w / cam_hz:
                cur += math.radians(yaw_jump_deg) * rng.standard_normal()
            cur *= math.exp(-1.0 / (cam_hz * 3.0))   # las excursiones reales se revierten en segundos
            yaw_err[k] = cur
        self.yaw_err = yaw_err

    def updates(self):
        """Estado del VIO en cada actualizacion: (instante de llegada, t_cam, p, v, R, sesgo de propagacion)."""
        out = []
        for k in range(len(self.cam_t)):
            i = int(self.cam_t[k] * FS_IMU)
            Ry = so3_exp(np.array([0, self.yaw_err[k], 0]))
            Rk = Ry @ self.R[i] @ so3_exp(self.white_rot * self.rng.standard_normal(3))
            pk = self.pos[i] + self.white_pos * self.rng.standard_normal(3)
            w = 0.3 + 0.7 * self.walk[i]          # en reposo el SDK de la placa se equivoca menos (medido: HF 1-1,6 mm)
            vk = self.vel[i] + w * self.vel_err * self.rng.standard_normal(3)
            bk = np.array([0.08, -0.05, 0.12]) + w * self.bias_err * self.rng.standard_normal(3)
            out.append((self.arr_t[k], i, pk, vk, Rk, bk))
        return out

    def poll(self, poll_hz=60.0):
        """Poses get_gl_pose a 60 Hz: propagacion IMU desde la ultima actualizacion llegada."""
        ups = self.updates()
        ui = -1
        out_t, out_p, out_q = [], [], []
        state = None
        last_i = 0
        g = G
        for tq in np.arange(0.5, self.t[-1] - 0.05, 1 / poll_hz):
            iq = int(tq * FS_IMU)                 # ultima IMU disponible
            while ui + 1 < len(ups) and ups[ui + 1][0] <= tq:
                ui += 1
                _, i0, pk, vk, Rk, bk = ups[ui]
                state = [i0, pk.copy(), vk.copy(), Rk.copy(), bk]
                last_i = i0
                # re-propaga desde t_cam hasta la ultima IMU
                self._prop(state, iq)
            if state is None:
                continue
            self._prop(state, iq)
            out_t.append(self.t[iq])
            out_p.append(state[1].copy())
            out_q.append(mat_to_quat1(state[3]))
        return np.array(out_t), np.array(out_p), np.array(out_q)

    def _prop(self, st, i1):
        i0, p, v, R, b = st
        dt = 1 / FS_IMU
        for i in range(i0 + 1, i1 + 1):
            R = R @ so3_exp(R_BI_DEFAULT @ (self.gyr[i] - np.array([0.018, 0.010, -0.0015])) * dt)
            a = R @ R_BI_DEFAULT @ (self.acc[i] - b) - G
            p = p + v * dt + 0.5 * a * dt * dt
            v = v + a * dt
        st[0], st[1], st[2], st[3] = max(i0, i1), p, v, R


def make_run(seed=0, **sdk_kw):
    rng = np.random.default_rng(1000 + seed)
    t, pos, R, walk = truth(seed=seed)
    acc, gyr, vel = imu_from_truth(t, pos, R, rng)
    sdk = SdkSim(t, pos, R, vel, walk, acc, gyr, rng, **sdk_kw)
    pt, pp, pq = sdk.poll()
    n = len(pt)
    imu_arr = t + 0.0004 + 0.0003 * rng.random(len(t))
    markers = [{"mono_ns": 0, "phase": "de_pie"}, {"mono_ns": int(11.5e9), "phase": "marcha"},
               {"mono_ns": int(51.5e9), "phase": "parada"}]
    run = Run(name=f"sint{seed}", stage="SINT", imu_t=t, imu_arr=imu_arr, acc=acc, gyr=gyr,
              pose_t=pt, pose_req=pt + 0.001, pos=pp, quat=pq, status=np.zeros(n, int), gen=np.ones(n, np.int64),
              pred=np.full((n, 7), np.nan), cb_t=np.zeros(0), cb_arr=np.zeros(0), cb_m=np.zeros((0, 16)),
              stereo_arr=np.zeros(0), markers=markers, t0=0.0, r_bi=R_BI_DEFAULT)
    return run, (t, pos, R)


def truth_metrics(run, res, tr, label):
    t, pos, R = tr
    idx = np.clip(np.round(run.pose_t * FS_IMU).astype(int), 0, len(t) - 1)
    pe = res["pos"] - pos[idx]
    re = np.array([so3_log(quat_to_mat1(q) @ R[i].T) for q, i in zip(res["quat"], idx)])  # mundo
    # error angular del ancla (marco cuerpo verdadero)
    Rb = R[idx]
    rb = np.einsum("nji,nj->ni", Rb, re)
    pb = np.einsum("nji,nj->ni", Rb, pe)
    du = np.cross(rb, ANCHOR_U) + (pb - np.outer(pb @ ANCHOR_U, ANCHOR_U)) / ANCHOR_DIST
    px = np.linalg.norm(du, axis=1) * PX_PER_RAD
    fj = np.linalg.norm(np.diff(du, axis=0), axis=1) * PX_PER_RAD
    ph = run.phase_at(run.pose_t)
    fs = 60.0
    # parte "nerviosa" del error (>1 Hz): lo que se ve como vibracion/saltos del ancla
    du_hf = filtfilt(du, 1.0, fs, "high")
    pxh = np.linalg.norm(du_hf, axis=1) * PX_PER_RAD
    out = {}
    for phase in ("de_pie", "marcha", "todo"):
        m = np.ones(len(px), bool) if phase == "todo" else ph == phase
        m[:30] = False
        out[phase] = {
            "pos_err_mm_rms": float(np.sqrt(np.mean(np.sum(pe[m] ** 2, 1))) * 1e3),
            "rot_err_deg_rms": float(np.degrees(np.sqrt(np.mean(np.sum(re[m] ** 2, 1))))),
            "anchor_px_rms": float(np.sqrt(np.mean(px[m] ** 2))),
            "anchor_hf_px_rms": float(np.sqrt(np.mean(pxh[m] ** 2))),
            "frame_jump_px_p99": float(np.percentile(fj[m[1:]], 99)),
            "frame_jump_px_max": float(fj[m[1:]].max()),
        }
    # respuesta a movimientos reales: error maximo durante el giro de 40 grados (t 20-20,6 s) y el paso lateral
    for name, (a, b) in {"giro40": (19.9, 20.8), "paso_lateral": (29.9, 30.8)}.items():
        m = (run.pose_t >= a) & (run.pose_t <= b)
        out[name] = {"anchor_px_max": float(px[m].max()), "pos_err_mm_max": float(np.linalg.norm(pe[m], axis=1).max() * 1e3),
                     "rot_err_deg_max": float(np.degrees(np.linalg.norm(re[m], axis=1).max()))}
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=5)
    ap.add_argument("--est", default="raw,ema3,fusion_t,fusion")
    ap.add_argument("--json", default="")
    ap.add_argument("--set", action="append", default=[], help="parametro de la fusion k=v")
    a = ap.parse_args(argv)
    kw = {k: float(v) for k, v in (x.split("=") for x in a.set)}
    agg = {}
    for seed in range(a.seeds):
        run, tr = make_run(seed)
        for e in a.est.split(","):
            res = replay(run, make(e, **kw) if e.startswith("fusion") else make(e))
            m = truth_metrics(run, res, tr, e)
            for ph, d in m.items():
                for k, v in d.items():
                    agg.setdefault(e, {}).setdefault(ph, {}).setdefault(k, []).append(v)
    summary = {e: {ph: {k: float(np.mean(v)) for k, v in d.items()} for ph, d in byph.items()} for e, byph in agg.items()}
    print(f"Prueba sintetica, {a.seeds} semillas (media). Error frente a la VERDAD.")
    print(f"{'est':<10} {'fase':<8} {'px rms':>7} {'px>1Hz':>7} {'cuad99':>7} {'cuadMx':>7} {'mm rms':>7} {'° rms':>6}")
    for e, byph in summary.items():
        for ph in ("de_pie", "marcha", "todo"):
            d = byph[ph]
            print(f"{e:<10} {ph:<8} {d['anchor_px_rms']:7.1f} {d['anchor_hf_px_rms']:7.1f} {d['frame_jump_px_p99']:7.1f} "
                  f"{d['frame_jump_px_max']:7.1f} {d['pos_err_mm_rms']:7.1f} {d['rot_err_deg_rms']:6.2f}")
        for ph in ("giro40", "paso_lateral"):
            d = byph[ph]
            print(f"{e:<10} {ph:<12} error maximo durante el movimiento real: {d['anchor_px_max']:6.1f} px, "
                  f"{d['pos_err_mm_max']:5.1f} mm, {d['rot_err_deg_max']:5.2f}°")
    if a.json:
        with open(a.json, "w") as fh:
            json.dump(summary, fh, indent=1)
    return summary


if __name__ == "__main__":
    main()

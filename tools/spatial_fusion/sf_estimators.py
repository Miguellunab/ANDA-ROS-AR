#!/usr/bin/env python3
"""Estimadores de pose para el render de ANDA en UNO Q (referencia Python, causal y en streaming).

Todos reciben la misma secuencia que vera el binario nativo:
  * ``imu(t, acc, gyr)``: cada muestra IMU (marco IMU, m/s^2 y rad/s) con su instante en el reloj del SDK,
  * ``pose(t, pos, quat, status, gen)``: cada ``get_gl_pose`` nuevo, fechado con la ultima IMU que lo propago
    (el SDK propaga hasta la ultima IMU recibida, no hasta la llamada),
y devuelven la pose a dibujar en el instante de la pose (``Out``) mas lo necesario para extrapolar al render.

``Fusion`` es la propuesta (docs/ANDA_UNOQ_SPATIAL_FUSION.md). Su gemelo C++ es
native/viture_bridge/include/anda_spatial_fusion.hpp; tools/spatial_fusion/sf_parity.py comprueba que coinciden.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

import numpy as np

G0 = 9.80665
# IMU -> cuerpo del SDK (marco GL: x der, y arriba, z atras). sf_calib.py: permutacion exacta (0,15 grados de
# diferencia con todas las trazas juntas), desfase temporal IMU/pose 0 ms.
R_BI_DEFAULT = np.array([[-1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0]])


# ------------------------------------------------------------------------------------------- SO(3)
def quat_to_mat1(q) -> np.ndarray:
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z) or 1.0
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def mat_to_quat1(r: np.ndarray) -> np.ndarray:
    tr = r[0, 0] + r[1, 1] + r[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = [0.25 * s, (r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s]
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2
        q = [(r[2, 1] - r[1, 2]) / s, 0.25 * s, (r[0, 1] + r[1, 0]) / s, (r[0, 2] + r[2, 0]) / s]
    elif r[1, 1] > r[2, 2]:
        s = math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2
        q = [(r[0, 2] - r[2, 0]) / s, (r[0, 1] + r[1, 0]) / s, 0.25 * s, (r[1, 2] + r[2, 1]) / s]
    else:
        s = math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2
        q = [(r[1, 0] - r[0, 1]) / s, (r[0, 2] + r[2, 0]) / s, (r[1, 2] + r[2, 1]) / s, 0.25 * s]
    q = np.array(q)
    return q if q[0] >= 0 else -q


def so3_exp(w) -> np.ndarray:
    a = math.sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2])
    K = np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])
    if a < 1e-8:
        return np.eye(3) + K
    return np.eye(3) + (math.sin(a) / a) * K + ((1 - math.cos(a)) / (a * a)) * (K @ K)


def so3_log(R) -> np.ndarray:
    c = max(-1.0, min(1.0, (R[0, 0] + R[1, 1] + R[2, 2] - 1) * 0.5))
    a = math.acos(c)
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if a < 1e-6:
        return 0.5 * v
    return v * (a / (2 * math.sin(a)))


def orthonormalize(R) -> np.ndarray:
    """Gram-Schmidt por filas (igual que la version C++)."""
    a = R[0] / np.linalg.norm(R[0])
    b = R[1] - np.dot(a, R[1]) * a
    b = b / np.linalg.norm(b)
    return np.stack([a, b, np.cross(a, b)])


# ------------------------------------------------------------------------------------------- interfaz
@dataclass
class Out:
    pos: np.ndarray
    vel: np.ndarray
    quat: np.ndarray           # w,x,y,z (R_wb)
    omega_b: np.ndarray        # velocidad angular en el cuerpo (rad/s), para extrapolar la rotacion
    valid: bool
    flags: int = 0             # bit0 reinicio, bit1 salto de traslacion mostrado de golpe, bit2 correccion grande
    #   de traslacion repartida, bit3 salto de rotacion de golpe, bit4 correccion grande de rotacion repartida,
    #   bit5 rotacion en la cota dura, bit6 traslacion en la cota dura


class Estimator:
    name = "base"

    def imu(self, t: float, acc: np.ndarray, gyr: np.ndarray) -> None:
        pass

    def pose(self, t: float, pos: np.ndarray, quat: np.ndarray, status: int, gen: int) -> Out:
        raise NotImplementedError


class Raw(Estimator):
    """Lo que dibuja hoy ``--render-pose poll``: la pose de Carina tal cual."""
    name = "raw"

    def __init__(self):
        self.prev = None

    def pose(self, t, pos, quat, status, gen):
        v = np.zeros(3)
        if self.prev is not None and status == 0 and self.prev[2] == 0 and self.prev[3] == gen and t > self.prev[0]:
            v = (pos - self.prev[1]) / (t - self.prev[0])
        self.prev = (t, pos.copy(), status, gen)
        return Out(pos.copy(), v, np.asarray(quat, float), np.zeros(3), status == 0)


class Ema(Estimator):
    """Suavizado exponencial de posicion y orientacion: la referencia de 'suavizado artificial'."""

    def __init__(self, fc_hz: float = 3.0):
        self.fc = fc_hz
        self.name = f"ema{fc_hz:g}"
        self.p = None
        self.R = None
        self.t = None
        self.gen = None

    def pose(self, t, pos, quat, status, gen):
        Rc = quat_to_mat1(quat)
        if status != 0:
            self.p = None
            return Out(pos.copy(), np.zeros(3), np.asarray(quat, float), np.zeros(3), False)
        if self.p is None or gen != self.gen or t <= self.t:
            self.p, self.R, self.t, self.gen = pos.copy(), Rc, t, gen
            return Out(pos.copy(), np.zeros(3), np.asarray(quat, float), np.zeros(3), True, 1)
        dt = t - self.t
        a = 1.0 - math.exp(-2 * math.pi * self.fc * dt)
        p_old = self.p
        self.p = self.p + a * (pos - self.p)
        self.R = so3_exp(a * so3_log(Rc @ self.R.T)) @ self.R
        self.t = t
        return Out(self.p.copy(), (self.p - p_old) / dt, mat_to_quat1(self.R), np.zeros(3), True)


# ------------------------------------------------------------------------------------------- fusion
@dataclass
class FusionParams:
    # traslacion: estado [p, v, b_a]
    sigma_acc: float = 0.3        # m/s^2/sqrt(Hz): aceleracion no modelada + ruido IMU
    sigma_ba: float = 0.01        # m/s^2/sqrt(s): paseo aleatorio del sesgo del acelerometro
    sigma_pos: float = 0.015      # m: ruido efectivo de la posicion de Carina (sus correcciones)
    ba_init: float = 0.25         # m/s^2
    vel_init: float = 0.5         # m/s
    reset_gate_m: float = 0.15    # innovacion mayor -> salto de Carina que se muestra de golpe (la guardia salta a 0,14)
    soft_dev_m: float = 0.012     # por encima, la correccion de Carina se aplica entera con constante blend_tau_s
    max_dev_m: float = 0.060      # |fusion - Carina| nunca supera esto
    # rotacion: estado de error [dtheta, b_g]
    rotation: bool = True
    sigma_gyr: float = 0.01       # rad/s/sqrt(Hz): ruido del giroscopo (ruido angular blanco)
    sigma_bg: float = 0.0005      # rad/s/sqrt(s): paseo aleatorio del sesgo del giroscopo
    sigma_rot_deg: float = 0.6    # grados: ruido efectivo de la orientacion de Carina
    bg_init: float = 0.02         # rad/s
    rot_gate_deg: float = 25.0    # salto de orientacion mayor -> se acepta de golpe (reanclaje)
    soft_dev_deg: float = 0.8     # por encima, la correccion de Carina se aplica entera con constante blend_tau_s
    max_dev_deg: float = 10.0     # |fusion - Carina| en orientacion nunca supera esto
    blend_tau_s: float = 0.30     # constante de tiempo con la que se aplican las correcciones grandes de Carina
    # comunes
    max_gap_s: float = 0.25
    use_bias: bool = True
    g: float = G0


class Fusion(Estimator):
    """Fusion IMU + Carina de 6 grados de libertad (dos filtros de Kalman acoplados en cascada).

    Rotacion (EKF de error, 6 estados):  R <- R Exp(R_bi (w - b_g) dt) con cada muestra del giroscopo; se corrige
    hacia la orientacion de Carina con la innovacion Log(R_c R^T).
    Traslacion (KF lineal, 9 estados):   a_w = R R_bi (f - b_a) - g ; p += v dt + a dt^2/2 ; v += a dt ;
    se corrige con la posicion de Carina.

    En alta frecuencia mandan las medidas inerciales (sin retardo, sin el diente de sierra de la propagacion del
    SDK); en baja frecuencia manda Carina. Salvaguardas: reinicio con perdida de seguimiento, cambio de generacion
    o hueco; saltos grandes de Carina (reanclajes, correcciones reales) se muestran tal cual; y la pose fusionada
    nunca se separa de Carina mas de max_dev_m / max_dev_deg.
    """

    def __init__(self, prm: Optional[FusionParams] = None, r_bi: Optional[np.ndarray] = None, name: str = "fusion"):
        self.prm = prm or FusionParams()
        self.r_bi = R_BI_DEFAULT if r_bi is None else np.asarray(r_bi, float)
        self.name = name
        self.init = False
        self.t = None
        self.gen = None
        self.imu_buf = []
        # traslacion
        self.x = np.zeros(9)
        self.P = np.eye(9)
        self.ba = np.zeros(3)
        self.Pba = np.eye(3) * self.prm.ba_init ** 2
        # rotacion
        self.R = np.eye(3)
        self.bg = np.zeros(3)
        self.Pr = np.eye(6)
        self.Pbg = np.eye(3) * self.prm.bg_init ** 2
        self.last_gyr = np.zeros(3)
        self.n_reset = 0
        self.n_jump = 0
        self.n_clamp = 0
        self.last_innov = np.zeros(3)
        self.last_rot_innov = np.zeros(3)

    def imu(self, t, acc, gyr):
        self.imu_buf.append((t, np.asarray(acc, float), np.asarray(gyr, float)))

    # ---------------------------------------------------------------- reinicios
    def _reset_trans(self, pos):
        p = self.prm
        self.x[:] = 0
        self.x[0:3] = pos
        self.x[6:9] = self.ba if p.use_bias else 0
        self.P = np.zeros((9, 9))
        self.P[0:3, 0:3] = np.eye(3) * p.sigma_pos ** 2
        self.P[3:6, 3:6] = np.eye(3) * p.vel_init ** 2
        self.P[6:9, 6:9] = self.Pba if p.use_bias else 0

    def _reset_rot(self, Rc):
        p = self.prm
        self.R = Rc.copy()
        self.Pr = np.zeros((6, 6))
        self.Pr[0:3, 0:3] = np.eye(3) * math.radians(p.sigma_rot_deg) ** 2
        self.Pr[3:6, 3:6] = self.Pbg

    def _reset(self, t, pos, Rc, gen):
        self._reset_trans(pos)
        self._reset_rot(Rc)
        self.t, self.gen = t, gen
        self.init = True
        self.n_reset += 1

    # ---------------------------------------------------------------- prediccion
    def _propagate(self, t1, Rc1):
        p = self.prm
        t0 = self.t
        buf = [s for s in self.imu_buf if t0 < s[0] <= t1]
        self.imu_buf = [s for s in self.imu_buf if s[0] > t1]
        gvec = np.array([0.0, p.g, 0.0])
        pos, vel, ba = self.x[0:3].copy(), self.x[3:6].copy(), self.x[6:9].copy()
        R = self.R if p.rotation else None
        A_p = np.zeros((3, 3))
        A_v = np.zeros((3, 3))
        F_tb = np.zeros((3, 3))       # d dtheta / d b_g
        tc = t0
        Rc0 = quat_to_mat1(self.q_prev) if not p.rotation else None
        n_used = 0
        for (ts, f, w) in buf:
            dt = ts - tc
            if dt <= 0:
                continue
            if p.rotation:
                wb = self.r_bi @ (w - self.bg)
                R = R @ so3_exp(wb * dt)
                Rs = R
                F_tb = F_tb - dt * (R @ self.r_bi)
            else:
                # sin fusion de rotacion: rotacion de Carina de la pose anterior
                Rs = Rc0
            Rw = Rs @ self.r_bi
            a = Rw @ (f - ba) - gvec
            pos = pos + vel * dt + 0.5 * a * dt * dt
            vel = vel + a * dt
            A_p = A_p + A_v * dt - 0.5 * dt * dt * Rw
            A_v = A_v - dt * Rw
            tc = ts
            self.last_gyr = w
            n_used += 1
        dt = t1 - tc
        if dt > 0:
            pos = pos + vel * dt
            A_p = A_p + A_v * dt
        T = t1 - t0
        # covarianza de traslacion
        F = np.eye(9)
        F[0:3, 3:6] = np.eye(3) * T
        if p.use_bias:
            F[0:3, 6:9] = A_p
            F[3:6, 6:9] = A_v
        qa = p.sigma_acc ** 2
        Q = np.zeros((9, 9))
        Q[0:3, 0:3] = np.eye(3) * qa * T ** 3 / 3
        Q[0:3, 3:6] = Q[3:6, 0:3] = np.eye(3) * qa * T ** 2 / 2
        Q[3:6, 3:6] = np.eye(3) * qa * T
        if p.use_bias:
            Q[6:9, 6:9] = np.eye(3) * p.sigma_ba ** 2 * T
        self.P = F @ self.P @ F.T + Q
        self.x[0:3], self.x[3:6] = pos, vel
        # covarianza de rotacion
        if p.rotation:
            self.R = orthonormalize(R) if n_used > 200 else R
            Fr = np.eye(6)
            Fr[0:3, 3:6] = F_tb
            Qr = np.zeros((6, 6))
            Qr[0:3, 0:3] = np.eye(3) * p.sigma_gyr ** 2 * T
            Qr[3:6, 3:6] = np.eye(3) * p.sigma_bg ** 2 * T
            self.Pr = Fr @ self.Pr @ Fr.T + Qr
        self.t = t1

    # ---------------------------------------------------------------- correccion
    def pose(self, t, pos, quat, status, gen):
        p = self.prm
        pos = np.asarray(pos, float)
        quat = np.asarray(quat, float)
        Rc = quat_to_mat1(quat)
        flags = 0
        if status != 0:
            self.init = False
            self.imu_buf = [s for s in self.imu_buf if s[0] > t]
            return Out(pos.copy(), np.zeros(3), quat, np.zeros(3), False)
        if (not self.init) or gen != self.gen or t <= self.t or (t - self.t) > p.max_gap_s:
            self.imu_buf = [s for s in self.imu_buf if s[0] > t]
            self._reset(t, pos, Rc, gen)
            self.q_prev = quat
            return Out(pos.copy(), np.zeros(3), quat, self.r_bi @ (self.last_gyr - self.bg), True, 1)
        dt_pose = t - self.t
        self._propagate(t, Rc)
        self.q_prev = quat

        # -- rotacion
        if p.rotation:
            e = so3_log(Rc @ self.R.T)            # error en el marco del mundo: Rc = Exp(e) R
            self.last_rot_innov = e
            if np.degrees(np.linalg.norm(e)) > p.rot_gate_deg:
                flags |= 8
                self._keep_biases()
                self._reset_rot(Rc)
            else:
                Sr = self.Pr[0:3, 0:3] + np.eye(3) * math.radians(p.sigma_rot_deg) ** 2
                Kr = self.Pr[:, 0:3] @ np.linalg.inv(Sr)
                dx = Kr @ e
                self.R = so3_exp(dx[0:3]) @ self.R
                self.bg = self.bg + dx[3:6]
                IKH = np.eye(6)
                IKH[:, 0:3] -= Kr
                self.Pr = IKH @ self.Pr @ IKH.T + Kr @ (np.eye(3) * math.radians(p.sigma_rot_deg) ** 2) @ Kr.T
                e2 = so3_log(Rc @ self.R.T)
                n2 = math.degrees(np.linalg.norm(e2))
                if n2 > p.soft_dev_deg:
                    # correccion grande de Carina (el giroscopo no la vio): se aplica entera, repartida en ~tau
                    k = 1.0 - math.exp(-dt_pose / p.blend_tau_s)
                    self.R = so3_exp(e2 * k) @ self.R
                    e2 = so3_log(Rc @ self.R.T)
                    n2 = math.degrees(np.linalg.norm(e2))
                    flags |= 16
                if n2 > p.max_dev_deg:
                    self.R = so3_exp(-e2 * (p.max_dev_deg / n2)) @ Rc
                    flags |= 32
        R_out = self.R if p.rotation else Rc

        # -- traslacion
        innov = pos - self.x[0:3]
        self.last_innov = innov
        if np.linalg.norm(innov) > p.reset_gate_m:
            self.n_jump += 1
            flags |= 2
            self._keep_biases()
            self._reset_trans(pos)
        else:
            S = self.P[0:3, 0:3] + np.eye(3) * p.sigma_pos ** 2
            K = self.P[:, 0:3] @ np.linalg.inv(S)
            self.x = self.x + K @ innov
            IKH = np.eye(9)
            IKH[:, 0:3] -= K
            self.P = IKH @ self.P @ IKH.T + K @ (np.eye(3) * p.sigma_pos ** 2) @ K.T
            dev = self.x[0:3] - pos
            nd = np.linalg.norm(dev)
            if nd > p.soft_dev_m:
                k = 1.0 - math.exp(-dt_pose / p.blend_tau_s)
                self.x[0:3] = self.x[0:3] - dev * k
                dev = self.x[0:3] - pos
                nd = np.linalg.norm(dev)
                flags |= 4
            if nd > p.max_dev_m:
                self.x[0:3] = pos + dev * (p.max_dev_m / nd)
                self.n_clamp += 1
                flags |= 64
        self._keep_biases()
        w_b = self.r_bi @ (self.last_gyr - (self.bg if p.rotation else 0))
        return Out(self.x[0:3].copy(), self.x[3:6].copy(), mat_to_quat1(R_out), w_b, True, flags)

    def _keep_biases(self):
        if self.prm.use_bias:
            self.ba = self.x[6:9].copy()
            self.Pba = self.P[6:9, 6:9].copy() + np.eye(3) * 1e-4
        if self.prm.rotation:
            self.Pbg = self.Pr[3:6, 3:6].copy() + np.eye(3) * 1e-6


def _interp_rot(R0, R1, f):
    return so3_exp(f * so3_log(R1 @ R0.T)) @ R0


def extrapolate(out: Out, h: float):
    """Pose para el render en t + h: p + v h, R Exp(w_b h)."""
    R = quat_to_mat1(out.quat) @ so3_exp(out.omega_b * h)
    return out.pos + out.vel * h, mat_to_quat1(R)


def make(name: str, **kw) -> Estimator:
    if name == "raw":
        return Raw()
    if name.startswith("ema"):
        return Ema(float(name[3:] or 3.0))
    if name == "fusion":
        return Fusion(FusionParams(**kw), name=name)
    if name == "fusion_t":          # solo traslacion (rotacion de Carina)
        return Fusion(FusionParams(rotation=False, **kw), name=name)
    if name == "fusion_nobias":
        return Fusion(FusionParams(use_bias=False, **kw), name=name)
    raise ValueError(name)

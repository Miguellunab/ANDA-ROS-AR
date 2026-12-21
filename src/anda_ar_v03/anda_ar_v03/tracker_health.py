"""Salud del tracker 6DoF (Carina): detecta cuando la pose deja de ser confiable y entrega el contexto para recuperarse.

Complementa (no sustituye) la guarda nativa de divergencia/reinicio de Carina: aqui se vigilan señales que el nucleo
nativo no ve (deriva vertical lenta, velocidades implausibles por debajo de su umbral, movimiento fantasma con la
IMU en reposo) y, sobre todo, se conserva la calibracion del usuario al volver el tracking.

Piezas (solo numpy, causales, O(1) por muestra):
  * ``TrackerHealthMonitor``: maquina de estados HEALTHY / DEGRADED / LOST con histeresis.  Mientras el estado no sea
    HEALTHY el nucleo oculta las lineas (negro, igual que TRACKING_LOST); al recuperarse emite ``recovered=True`` una
    sola vez para que el nucleo re-ancle suelo y rumbo.  Tambien mantiene ``z_ref``: referencia vertical lenta de la
    cabeza (el suelo se desliza con ella para que una deriva vertical lenta no cambie el tamaño de las lineas).
  * ``YawBridge``: integra el giroscopio alrededor de la gravedad.  Cuando Carina se reinicia, su marco de referencia
    cambia (nuevo yaw cero); el giro de la cabeza acumulado durante el hueco permite conservar el rumbo FISICO de la
    pista en lugar de volver a "hacia donde miro".  Validado contra el yaw de la pose: error 1-3 grados por 6 s.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import math
from typing import Deque, List, Optional, Sequence, Tuple

import numpy as np

# Mapa IMU -> ejes del cuerpo de la pose (minimos cuadrados sobre 12 sesiones fisicas, R2>0.97):
#   v_body = (-v_y, +v_x, +v_z), igual para giroscopio y acelerometro.


@dataclass
class TrackerHealthConfig:
    enabled: bool = True
    # Salto de posicion entre muestras consecutivas (a 60 Hz 0.12 m = 7 m/s): inmediato.
    jump_m: float = 0.12
    jump_dt_max_s: float = 0.10
    # Velocidad horizontal sobre 0.5 s: sanas <= 1.0 m/s en todas las sesiones fisicas; divergencias 1.5-5 m/s.
    speed_hard_mps: float = 1.5
    speed_win_s: float = 0.5
    speed_confirm_s: float = 0.25
    # Velocidad vertical sobre 1 s: caminando en plano las sesiones sanas <= 0.21 m/s.
    vz_hard_mps: float = 0.30
    vz_win_s: float = 1.0
    vz_confirm_s: float = 0.25
    # Salida rapida de la cabeza respecto a la referencia vertical lenta.
    dz_hard_m: float = 0.30
    dz_confirm_s: float = 0.35
    z_ref_tau_s: float = 8.0
    z_ref_max_rate_mps: float = 0.05
    # Movimiento fantasma: avance horizontal con la IMU en reposo.
    phantom_speed_mps: float = 0.40
    phantom_win_s: float = 1.0
    phantom_confirm_s: float = 1.0
    quiet_gyr_rms: float = 0.15
    quiet_acc_dev: float = 0.60
    # Histeresis: se recupera cuando pasan `recover_after_s` desde la ultima violacion (o muestra perdida).
    recover_after_s: float = 1.2
    # Tras una pérdida sin cambio de marco (la pose sigue en el mismo mundo) se puede volver antes. Igual que recover_after_s = como antes.
    recover_same_frame_s: float = 1.2
    stale_pose_s: float = 0.45
    history_s: float = 2.5


@dataclass(frozen=True)
class HealthReport:
    state: str  # "HEALTHY" | "DEGRADED" | "LOST"
    reason: str
    risk: float  # max(señal/umbral); >=1 implica violacion
    recovered: bool  # True una unica vez al volver a HEALTHY tras DEGRADED/LOST
    frame_reset: bool  # hubo cambio de marco (gen) durante el episodio degradado/perdido
    frame_reset_now: bool  # cambio de marco con el tracker sano (recentrado del usuario): reanclar de inmediato
    episode_start_t: Optional[float]  # inicio del episodio degradado (t del ultimo instante sano)
    episode_s: float  # duracion del episodio que termina en este `recovered`
    z_ref: Optional[float]

    @property
    def ok(self) -> bool:
        return self.state == "HEALTHY"


class YawBridge:
    """Integra la velocidad de giro alrededor de la gravedad (CCW positivo) con historial acumulado."""

    def __init__(self, tau_up_s: float = 0.5, history_s: float = 20.0) -> None:
        self.tau_up_s = float(tau_up_s)
        self.history_s = float(history_s)
        self._up_body: Optional[np.ndarray] = None
        self._last_t: Optional[float] = None
        self._cum_rad = 0.0
        self._hist: Deque[Tuple[float, float]] = deque()
        self.samples = 0

    def reset(self) -> None:
        self._up_body = None
        self._last_t = None
        self._cum_rad = 0.0
        self._hist.clear()
        self.samples = 0

    def ingest(self, t: float, imu6: Sequence[float]) -> None:
        if imu6 is None or len(imu6) < 6:
            return
        v = np.asarray(imu6[:6], dtype=np.float64)
        if not np.all(np.isfinite(v)):
            return
        acc = np.array([-v[1], v[0], v[2]])
        gyr = np.array([-v[4], v[3], v[5]])
        n = float(np.linalg.norm(acc))
        if n < 2.0:
            return
        up = acc / n
        if self._last_t is not None and t <= self._last_t:
            return
        dt = 0.0 if self._last_t is None else min(0.1, t - self._last_t)
        if self._up_body is None or dt <= 0.0:
            self._up_body = up
        else:
            a = 1.0 - math.exp(-dt / max(1e-3, self.tau_up_s))
            self._up_body = (1.0 - a) * self._up_body + a * up
            m = float(np.linalg.norm(self._up_body))
            if m > 1e-6:
                self._up_body = self._up_body / m
        if self._last_t is not None and dt > 0.0:
            self._cum_rad += float(np.dot(self._up_body, gyr)) * dt
        self._last_t = float(t)
        self.samples += 1
        self._hist.append((float(t), self._cum_rad))
        while len(self._hist) > 2 and (t - self._hist[0][0]) > self.history_s:
            self._hist.popleft()

    def cum_at(self, t: float) -> Optional[float]:
        """Yaw acumulado (rad) interpolado en t; None si no hay datos cerca."""
        h = self._hist
        if len(h) < 2 or t < h[0][0] - 0.2 or t > h[-1][0] + 0.2:
            return None
        prev = h[0]
        for cur in h:
            if cur[0] >= t:
                span = cur[0] - prev[0]
                if span <= 1e-9:
                    return cur[1]
                w = (t - prev[0]) / span
                return prev[1] + w * (cur[1] - prev[1])
            prev = cur
        return h[-1][1]

    def delta_deg(self, t0: float, t1: float) -> Optional[float]:
        a = self.cum_at(t0)
        b = self.cum_at(t1)
        if a is None or b is None:
            return None
        return math.degrees(b - a)


class TrackerHealthMonitor:
    """Valida causalmente la pose de Carina y gestiona el episodio degradado -> recuperado."""

    def __init__(self, cfg: Optional[TrackerHealthConfig] = None) -> None:
        self.cfg = cfg or TrackerHealthConfig()
        self.reset()

    def reset(self) -> None:
        self._hist: Deque[Tuple[float, float, float, float]] = deque()
        self._gen: Optional[int] = None
        self._state = "HEALTHY"
        self._reason = ""
        self._risk = 0.0
        self._since: dict = {"speed": None, "vz": None, "dz": None, "phantom": None}
        self._last_violation_t: Optional[float] = None
        self._last_healthy_t: Optional[float] = None
        self._episode_start: Optional[float] = None
        self._frame_reset = False
        self._frame_reset_now = False
        self._z_ref: Optional[float] = None
        self._z_lp: Optional[float] = None
        self._last_t: Optional[float] = None
        self._first_pose = True

    # ------------------------------------------------------------------ propiedades
    @property
    def state(self) -> str:
        return self._state

    @property
    def z_ref(self) -> Optional[float]:
        return self._z_ref

    @property
    def last_healthy_t(self) -> Optional[float]:
        return self._last_healthy_t

    def set_z_ref(self, z: float) -> None:
        self._z_ref = float(z)
        self._z_lp = float(z)

    # ------------------------------------------------------------------ nucleo
    def _window_rate(self, t: float, win_s: float) -> Optional[Tuple[float, float, float]]:
        """Velocidad media (vx, vy, vz) sobre ~win_s, o None si no hay ventana suficiente."""
        h = self._hist
        if len(h) < 2:
            return None
        cur = h[-1]
        ref = None
        for s in reversed(h):
            if cur[0] - s[0] >= win_s:
                ref = s
                break
        if ref is None:
            return None
        dt = cur[0] - ref[0]
        if dt <= 1e-6 or dt > 2.5 * win_s:
            return None
        return ((cur[1] - ref[1]) / dt, (cur[2] - ref[2]) / dt, (cur[3] - ref[3]) / dt)

    def _confirm(self, key: str, active: bool, t: float, confirm_s: float) -> bool:
        if not active:
            self._since[key] = None
            return False
        if self._since[key] is None:
            self._since[key] = t
        return (t - self._since[key]) >= confirm_s

    def _enter_degraded(self, t: float, reason: str) -> None:
        if self._state == "HEALTHY":
            self._episode_start = self._last_healthy_t if self._last_healthy_t is not None else t
        self._state = "DEGRADED"
        self._reason = reason
        self._last_violation_t = t

    def mark_lost(self, t: float, reason: str = "TRACKING PERDIDO") -> HealthReport:
        """Pose no valida (status != 0 o caducada)."""
        if self._last_healthy_t is not None and self._episode_start is None:
            self._episode_start = self._last_healthy_t
        self._state = "LOST"
        self._reason = reason
        self._last_violation_t = t
        self._hist.clear()
        for k in self._since:
            self._since[k] = None
        self._last_t = t
        return self._report(False)

    def _report(self, recovered: bool, episode_s: float = 0.0) -> HealthReport:
        return HealthReport(
            state=self._state,
            reason=self._reason,
            risk=float(self._risk),
            recovered=bool(recovered),
            frame_reset=bool(self._frame_reset),
            frame_reset_now=bool(self._frame_reset_now),
            episode_start_t=self._episode_start,
            episode_s=float(episode_s),
            z_ref=self._z_ref,
        )

    def update(
        self,
        t: float,
        pos_xyz: Sequence[float],
        gen: int,
        imu_quiet: Optional[bool] = None,
        z_upright: Optional[float] = None,
    ) -> HealthReport:
        """Procesa una muestra de pose con status==0. ``imu_quiet``: IMU sin movimiento (gyr/acc bajos).

        ``z_upright``: altura de los ojos descontada la postura; solo alimenta la referencia vertical lenta. Los saltos
        y las velocidades se vigilan siempre con la posición sin corregir."""
        c = self.cfg
        t = float(t)
        self._frame_reset_now = False
        x, y, z = float(pos_xyz[0]), float(pos_xyz[1]), float(pos_xyz[2])
        zu = z if z_upright is None else float(z_upright)
        if not c.enabled:
            if self._z_ref is None:
                self.set_z_ref(zu)
            self._last_healthy_t = t
            return self._report(False)

        if self._last_t is not None and t < self._last_t:
            self._hist.clear()
        gap = self._last_t is not None and (t - self._last_t) > c.stale_pose_s
        self._last_t = t

        was_lost = self._state == "LOST"
        if was_lost:
            # primera muestra valida tras una perdida: el episodio sigue abierto hasta estabilizarse
            # (la adquisicion inicial no es un episodio: aun no hay calibracion que proteger)
            self._state = "HEALTHY" if self._last_healthy_t is None else "DEGRADED"
            self._reason = "" if self._last_healthy_t is None else "recuperando tras perdida"
            self._hist.clear()

        if self._gen is not None and int(gen) != self._gen:
            # Cambio de marco. Si venia sano (recentrado del usuario) el nucleo re-ancla de inmediato; si estaba en un
            # episodio degradado/perdido el episodio sigue y se resuelve al recuperarse.
            self._hist.clear()
            self._z_ref = None
            self._z_lp = None
            if self._state != "HEALTHY":
                self._frame_reset = True
                self._last_violation_t = t
            else:
                self._frame_reset_now = True
        self._gen = int(gen)

        if gap and not was_lost:
            self._hist.clear()
            self._enter_degraded(t, "hueco de pose")

        # salto instantaneo
        jump = False
        if self._hist:
            p = self._hist[-1]
            dt = t - p[0]
            if 0.0 < dt <= c.jump_dt_max_s:
                d = math.sqrt((x - p[1]) ** 2 + (y - p[2]) ** 2 + (z - p[3]) ** 2)
                jump = d > c.jump_m
        prev_t = self._hist[-1][0] if self._hist else t
        if not self._hist or t > self._hist[-1][0]:
            self._hist.append((t, x, y, z))
        while len(self._hist) > 2 and (t - self._hist[0][0]) > c.history_s:
            self._hist.popleft()

        # referencia vertical lenta (solo se actualiza con la pose sana)
        if self._z_lp is None:
            self._z_lp = zu
        else:
            self._z_lp += (1.0 - math.exp(-max(0.0, min(0.2, t - prev_t)) / 0.25)) * (zu - self._z_lp)
        if self._z_ref is None:
            self._z_ref = self._z_lp

        r_speed = self._window_rate(t, c.speed_win_s)
        r_vz = self._window_rate(t, c.vz_win_s)
        r_ph = self._window_rate(t, c.phantom_win_s)
        v_h = math.hypot(r_speed[0], r_speed[1]) if r_speed else 0.0
        v_z = abs(r_vz[2]) if r_vz else 0.0
        v_ph = math.hypot(r_ph[0], r_ph[1]) if r_ph else 0.0
        dz = abs(self._z_lp - self._z_ref) if self._z_ref is not None else 0.0

        self._risk = max(v_h / c.speed_hard_mps, v_z / c.vz_hard_mps, dz / c.dz_hard_m)
        viol_speed = self._confirm("speed", v_h > c.speed_hard_mps, t, c.speed_confirm_s)
        viol_vz = self._confirm("vz", v_z > c.vz_hard_mps, t, c.vz_confirm_s)
        viol_dz = self._confirm("dz", dz > c.dz_hard_m, t, c.dz_confirm_s)
        viol_ph = self._confirm(
            "phantom", bool(imu_quiet) and v_ph > c.phantom_speed_mps, t, c.phantom_confirm_s
        )

        # violaciones que bloquean la recuperacion (la deriva vertical se resuelve re-anclando z_ref)
        blocking = jump or viol_speed or viol_vz or viol_ph
        reason = (
            "salto de pose" if jump
            else "velocidad implausible" if viol_speed
            else "deriva vertical rapida" if viol_vz
            else "movimiento fantasma (IMU en reposo)" if viol_ph
            else "altura fuera de referencia" if viol_dz
            else ""
        )

        if blocking or (viol_dz and self._state == "HEALTHY"):
            self._enter_degraded(t, reason)
        elif self._state == "DEGRADED":
            # la deriva vertical se re-ancla durante el episodio
            self._z_ref = self._z_lp
            wait = c.recover_after_s if self._frame_reset else min(c.recover_after_s, c.recover_same_frame_s)
            if self._last_violation_t is None or (t - self._last_violation_t) >= wait:
                ep = 0.0
                if self._episode_start is not None:
                    ep = max(0.0, t - self._episode_start)
                self._state = "HEALTHY"
                self._reason = ""
                self._z_ref = self._z_lp
                rep = self._report(True, ep)
                self._frame_reset = False
                self._episode_start = None
                self._last_healthy_t = t
                self._last_violation_t = None
                return rep

        if self._state == "HEALTHY":
            self._last_healthy_t = t
            self._reason = ""
            # deslizamiento lento de la referencia vertical (limitado en tasa)
            if self._z_ref is not None and self._z_lp is not None:
                dt = max(0.0, min(0.2, t - prev_t))
                step = (1.0 - math.exp(-dt / max(1e-3, c.z_ref_tau_s))) * (self._z_lp - self._z_ref)
                lim = c.z_ref_max_rate_mps * dt
                self._z_ref += max(-lim, min(lim, step))
        return self._report(False)

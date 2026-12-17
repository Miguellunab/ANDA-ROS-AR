"""Lazo adaptativo de prueba: IMU + estado del motor -> BPM objetivo, con los límites clínicos del Mac.

Reutiliza sin cambios ``AdaptiveMetronomeController`` (tope +10 %, paso máx. 0,8 BPM cada 2,5 s, banda muerta,
confianza mínima). Nuevo: la cadencia sale del IMU (``ImuStepTracker``) y se queda quieto si no hay datos.
"""
from __future__ import annotations
from dataclasses import dataclass
from typing import Optional
from anda_ar_v03.adaptive_metronome import AdaptiveCueConfig, AdaptiveMetronomeController, CUE_MODE_ADAPTIVE
from anda_ar_v03.gait_cadence import GaitCadenceSnapshot
from cadencia_imu import ImuStepTracker

TICK_S = 1.0 / 30.0          # el controlador se diseñó para ~30 ticks/s (lock = 20 ticks estables)
IMU_STALE_S = 0.5            # sin IMU más de esto: quieto
MOTOR_LOST_HOLD_S = 0.0      # sin seguimiento del motor: quieto de inmediato


@dataclass
class Salida:
    bpm: float
    estado: str
    motivo: str
    cadencia: Optional[float]
    confianza: float
    cambio: bool


class AdaptativoLab:
    def __init__(self, bpm_inicial: float = 50.0, **cfg) -> None:
        self.cfg = AdaptiveCueConfig(cue_mode=CUE_MODE_ADAPTIVE, **cfg)
        self.ctrl = AdaptiveMetronomeController(self.cfg, initial_bpm=bpm_inicial)
        self.imu = ImuStepTracker()
        self.tracking_ok = True
        self._t_imu: Optional[float] = None
        self._next_tick: Optional[float] = None

    def push_imu(self, t: float, ax: float, ay: float, az: float) -> None:
        self._t_imu = t
        self.imu.push_imu(t, ax, ay, az)

    def set_tracking(self, ok: bool) -> None:
        """ok=False cuando el motor no tiene pose válida (sin seguimiento)."""
        self.tracking_ok = bool(ok)

    def tick(self, t: float) -> Optional[Salida]:
        """Llamar con el reloj del IMU; actúa a ~30 Hz. Devuelve la decisión o None entre ticks."""
        if self._next_tick is None:
            self._next_tick = t
        if t < self._next_tick:
            return None
        self._next_tick = t + TICK_S
        snap = self.imu.snapshot()
        razon = None
        if not self.tracking_ok:
            razon = "sin_seguimiento"
        elif self._t_imu is None or t - self._t_imu > IMU_STALE_S:
            razon = "sin_imu"
        if razon:
            snap = GaitCadenceSnapshot(snap.step_count, None, 0.0, False, None, None, 0, None, 0.0)
        d = self.ctrl.update(t, snap, audio_enabled=True)
        return Salida(d.current_bpm, d.state, razon or d.reason, snap.cadence_spm, snap.confidence,
                      d.recommended_bpm is not None)

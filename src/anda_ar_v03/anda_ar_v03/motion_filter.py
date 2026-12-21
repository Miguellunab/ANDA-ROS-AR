"""Filtro causal en tiempo real de marcha, pausas, arco cervical y manipulación (IMU + 6DoF)."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from typing import Deque, Optional, Sequence, Tuple

import numpy as np

from anda_ar_v03.heading_estimator import GaitCycleHeadingEstimator
from anda_ar_v03.pose_buffer import quat_xyzw_to_rotmat

# Calibración física verificada (B01-B04): rotación fija +90° en Z de ejes IMU -> cuerpo ROS gafas
R_IMU_TO_GLASSES_BODY = np.array(
    [
        [0.0, -1.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0],
    ],
    dtype=np.float64,
)


class CausalBiquad:
    """Filtro IIR biquad pasa-banda de 2º orden causal (Direct-Form II Transposed)."""

    def __init__(self, fs: float = 60.0, f_lo: float = 0.85, f_hi: float = 3.0) -> None:
        self.f_lo = float(f_lo)
        self.f_hi = float(f_hi)
        self.fs = 60.0
        self.b0 = 0.0
        self.b1 = 0.0
        self.b2 = 0.0
        self.a1 = 0.0
        self.a2 = 0.0
        self._z1 = 0.0
        self._z2 = 0.0
        self.set_sample_rate(fs)

    def set_sample_rate(self, fs: float) -> None:
        fs_min = max(10.0, 2.2 * self.f_hi)
        fs_clamped = min(240.0, max(fs_min, float(fs)))
        self.fs = fs_clamped
        f0 = math.sqrt(self.f_lo * self.f_hi)
        bw = max(1e-4, self.f_hi - self.f_lo)
        q = f0 / bw
        w0 = 2.0 * math.pi * f0 / self.fs
        alpha = math.sin(w0) / (2.0 * q)
        cosw0 = math.cos(w0)
        a0 = 1.0 + alpha
        self.b0 = alpha / a0
        self.b1 = 0.0
        self.b2 = -alpha / a0
        self.a1 = (-2.0 * cosw0) / a0
        self.a2 = (1.0 - alpha) / a0

    def reset(self) -> None:
        self._z1 = 0.0
        self._z2 = 0.0

    def step(self, x: float, dt: Optional[float] = None) -> float:
        if dt is not None and (dt <= 0.0 or dt > 0.15):
            self.reset()
        xi = float(x)
        if not math.isfinite(xi):
            return 0.0
        yi = self.b0 * xi + self._z1
        self._z1 = self.b1 * xi - self.a1 * yi + self._z2
        self._z2 = self.b2 * xi - self.a2 * yi
        return yi


@dataclass(frozen=True)
class MotionEstimate:
    """Estimación causal instantánea del estado motor del usuario."""

    state: str  # "PAUSE" | "HEAD_SCAN" | "WALKING" | "HANDLING"
    is_walking: bool
    is_paused: bool
    is_handling: bool
    v_raw_mps: float
    v_comp_mps: float
    omega_yaw_rads: float
    az_rms: float
    gyr_rms: float
    jerk_metric: float
    pause_duration_s: float
    move_dir_xy: Optional[np.ndarray]
    imu_active: bool
    effective_hz: float = 0.0
    biquad_fs_hz: float = 60.0
    rate_mode: str = "legacy_60hz"
    estimated_cadence_spm: Optional[float] = None
    # Estimador de rumbo por ciclo de marcha (None con el estimador "legacy")
    heading_sigma_deg: Optional[float] = None
    heading_confidence: Optional[float] = None
    heading_window_s: Optional[float] = None
    heading_fast_dir_xy: Optional[np.ndarray] = None
    heading_fast_sigma_deg: Optional[float] = None


def _normalize_rate_mode(mode: str) -> str:
    m = str(mode or "legacy_60hz").strip().lower()
    return m if m in ("adaptive", "fixed", "legacy_60hz") else "legacy_60hz"


class RealtimeMotionFilter:
    """Clasificador causal ligero (sin futuro) de marcha/pausa/giro/acomodo manual."""

    def __init__(
        self,
        move_window_s: float = 0.45,
        move_min_disp_m: float = 0.12,
        move_min_speed_mps: float = 0.15,
        neck_lever_arm_m: float = 0.13,
        handling_jerk_thresh: float = 850.0,
        gravity_mps2: float = 9.72,
        biquad_fs_hz: float = 60.0,
        rate_mode: str = "legacy_60hz",
        heading_estimator: str = "legacy",
        heading_sway_amp_m: float = 0.05,
        heading_default_stride_s: float = 1.9,
    ) -> None:
        self.heading_estimator_mode = "gait_cycle" if str(heading_estimator).strip().lower() == "gait_cycle" else "legacy"
        self._cycle_est = GaitCycleHeadingEstimator(
            default_stride_s=heading_default_stride_s, sway_amp_m=heading_sway_amp_m
        )
        self.move_window_s = float(move_window_s)
        self.move_min_disp_m = float(move_min_disp_m)
        self.move_min_speed_mps = float(move_min_speed_mps)
        self.neck_lever_arm_m = float(neck_lever_arm_m)
        self.handling_jerk_thresh = float(handling_jerk_thresh)
        self.gravity_mps2 = float(gravity_mps2)
        self.rate_mode = _normalize_rate_mode(rate_mode)
        self.biquad_fs_hz = float(biquad_fs_hz)

        init_fs = 60.0 if self.rate_mode == "legacy_60hz" else self.biquad_fs_hz
        self._biquad = CausalBiquad(fs=init_fs, f_lo=0.85, f_hi=3.0)
        self._dt_ema: Optional[float] = None
        self._dt_samples: int = 0
        self._pose_hist: Deque[Tuple[float, np.ndarray, float]] = deque()
        self._az_hist: Deque[Tuple[float, float]] = deque()
        self._jerk_hist: Deque[Tuple[float, float]] = deque()
        self._cadence_az_buf: Deque[Tuple[float, float]] = deque()
        self._step_peak_times: Deque[float] = deque()

        self._last_raw_yaw: Optional[float] = None
        self._unwrapped_yaw: float = 0.0
        self._last_tick_s: Optional[float] = None

        self._last_acc_imu: Optional[np.ndarray] = None
        self._last_gyr_rms: float = 0.0
        self._last_imu_t_s: Optional[float] = None

        self._prev_raw_imu_acc: Optional[np.ndarray] = None
        self._prev_raw_imu_t_s: Optional[float] = None

        self._hang_walk_until: float = -1.0
        self._hang_handle_until: float = -1.0
        self._pause_since_s: Optional[float] = None
        self._last_move_dir_xy: Optional[np.ndarray] = None

    def set_heading_estimator(self, mode: str) -> None:
        """Conmuta legacy <-> gait_cycle en caliente; el estimador entrante parte sin historial."""
        new = "gait_cycle" if str(mode).strip().lower() == "gait_cycle" else "legacy"
        if new != self.heading_estimator_mode:
            self._cycle_est.reset()
            self._last_move_dir_xy = None
        self.heading_estimator_mode = new

    def forget_path(self) -> None:
        """Olvida el recorrido usado para el rumbo, no la cadencia ni el estado de marcha."""
        self._cycle_est.forget_path()

    def reset_position_history(self) -> None:
        """Descarta solo lo derivado de la posicion (tras un salto/cambio de marco); conserva la cadencia IMU."""
        self._biquad.reset()
        self._pose_hist.clear()
        self._last_raw_yaw = None
        self._unwrapped_yaw = 0.0
        self._last_tick_s = None
        self._pause_since_s = None
        self._last_move_dir_xy = None
        self._cycle_est.reset()

    def reset(self) -> None:
        self._biquad.reset()
        self._dt_ema = None
        self._dt_samples = 0
        self._pose_hist.clear()
        self._az_hist.clear()
        self._jerk_hist.clear()
        self._cadence_az_buf.clear()
        self._step_peak_times.clear()
        self._last_raw_yaw = None
        self._unwrapped_yaw = 0.0
        self._last_tick_s = None
        self._last_acc_imu = None
        self._last_gyr_rms = 0.0
        self._last_imu_t_s = None
        self._prev_raw_imu_acc = None
        self._prev_raw_imu_t_s = None
        self._hang_walk_until = -1.0
        self._hang_handle_until = -1.0
        self._pause_since_s = None
        self._last_move_dir_xy = None
        self._cycle_est.reset()

    def set_rate_mode(self, rate_mode: str, fs_hz: Optional[float] = None) -> str:
        """Alterna en vivo entre 'adaptive', 'fixed' y 'legacy_60hz'."""
        mode = _normalize_rate_mode(rate_mode)
        self.rate_mode = mode
        if fs_hz is not None and math.isfinite(float(fs_hz)):
            self.biquad_fs_hz = float(fs_hz)
        if mode == "legacy_60hz":
            self._biquad.set_sample_rate(60.0)
        elif mode == "fixed":
            self._biquad.set_sample_rate(self.biquad_fs_hz)
        else:
            eff = (1.0 / self._dt_ema) if (self._dt_ema is not None and self._dt_ema > 0.0) else (
                float(fs_hz) if fs_hz is not None else self.biquad_fs_hz
            )
            self._biquad.set_sample_rate(eff)
        return self.rate_mode

    def ingest_imu_agg(
        self,
        acc_mean_imu_3: Sequence[float],
        gyr_rms: float,
        jerk_max: float,
        n_samples: int,
        now_s: float,
    ) -> None:
        """Ingiere el agregado de IMU 1000 Hz entre ticks de 60 Hz."""
        if int(n_samples) <= 0:
            return
        acc = np.asarray(acc_mean_imu_3, dtype=np.float64).reshape(3)
        if not np.all(np.isfinite(acc)) or not math.isfinite(gyr_rms) or not math.isfinite(jerk_max):
            return
        t_now = float(now_s)
        if self._last_imu_t_s is not None and t_now < self._last_imu_t_s:
            self._jerk_hist.clear()
        self._last_acc_imu = acc.copy()
        self._last_gyr_rms = max(0.0, float(gyr_rms))
        self._last_imu_t_s = t_now
        self._jerk_hist.append((t_now, max(0.0, float(jerk_max))))
        cutoff = t_now - 0.50
        while len(self._jerk_hist) > 1 and self._jerk_hist[0][0] < cutoff:
            self._jerk_hist.popleft()

    def ingest_imu_sample(self, imu_6: Sequence[float], now_s: float) -> None:
        """Fallback causal para paquetes con muestra IMU cruda única [ax,ay,az,gx,gy,gz]."""
        arr = np.asarray(imu_6, dtype=np.float64).reshape(6)
        if not np.all(np.isfinite(arr)):
            return
        t_now = float(now_s)
        acc = arr[:3]
        gyr_rms = float(np.linalg.norm(arr[3:6]))
        jerk = 0.0
        if self._prev_raw_imu_acc is not None and self._prev_raw_imu_t_s is not None:
            dt = t_now - self._prev_raw_imu_t_s
            if 0.0002 <= dt <= 0.15:
                jerk = float(np.linalg.norm(acc - self._prev_raw_imu_acc)) / dt
        self._prev_raw_imu_acc = acc.copy()
        self._prev_raw_imu_t_s = t_now
        self.ingest_imu_agg(acc, gyr_rms, jerk, 1, t_now)

    def update(
        self,
        pos_xy: np.ndarray,
        quat_ros_xyzw: np.ndarray,
        head_fwd_xy: np.ndarray,
        now_s: float,
    ) -> MotionEstimate:
        t_now = float(now_s)
        xy = np.asarray(pos_xy, dtype=np.float64).reshape(2).copy()
        hf = np.asarray(head_fwd_xy, dtype=np.float64).reshape(2)
        raw_yaw = math.atan2(float(hf[1]), float(hf[0]))

        if self._last_tick_s is not None and (t_now < self._last_tick_s or (t_now - self._last_tick_s) > 1.2):
            self._pose_hist.clear()
            self._az_hist.clear()
            self._cadence_az_buf.clear()
            self._step_peak_times.clear()
            self._biquad.reset()
            self._last_raw_yaw = None
            self._unwrapped_yaw = 0.0

        dt_tick = (t_now - self._last_tick_s) if self._last_tick_s is not None else None
        self._last_tick_s = t_now
        if dt_tick is not None and 0.004 < dt_tick < 0.20:
            self._dt_ema = dt_tick if self._dt_ema is None else (0.90 * self._dt_ema + 0.10 * dt_tick)
            self._dt_samples += 1

        effective_hz = (1.0 / self._dt_ema) if (self._dt_ema is not None and self._dt_ema > 0.0) else self._biquad.fs
        if self.rate_mode == "adaptive" and self._dt_samples >= 10:
            fs_min = max(10.0, 2.2 * self._biquad.f_hi)
            clamped_hz = min(240.0, max(fs_min, effective_hz))
            if abs(clamped_hz - self._biquad.fs) / max(1.0, self._biquad.fs) >= 0.06:
                self._biquad.set_sample_rate(clamped_hz)

        if self._last_raw_yaw is None:
            self._unwrapped_yaw = raw_yaw
        else:
            dyaw = raw_yaw - self._last_raw_yaw
            while dyaw > math.pi:
                dyaw -= 2.0 * math.pi
            while dyaw < -math.pi:
                dyaw += 2.0 * math.pi
            self._unwrapped_yaw += dyaw
        self._last_raw_yaw = raw_yaw

        if not self._pose_hist or t_now > self._pose_hist[-1][0]:
            self._pose_hist.append((t_now, xy, self._unwrapped_yaw))

        win_s = max(0.35, self.move_window_s)
        keep_s = max(1.0, win_s)
        while len(self._pose_hist) > 1 and (t_now - self._pose_hist[0][0]) > keep_s:
            self._pose_hist.popleft()

        # Velocidad lineal y angular sobre ventana causal [t_now - win_s, t_now]
        v_raw = 0.0
        omega_yaw = 0.0
        v_comp = 0.0
        best_dir: Optional[np.ndarray] = None
        best_dist = 0.0

        ref_entry: Optional[Tuple[float, np.ndarray, float]] = None
        for entry in reversed(self._pose_hist):
            dt = t_now - entry[0]
            if dt >= 0.10:
                ref_entry = entry
            if dt >= win_s:
                break

        if ref_entry is not None:
            dt_w = t_now - ref_entry[0]
            disp_w = xy - ref_entry[1]
            dist_w = float(np.linalg.norm(disp_w))
            v_raw = dist_w / dt_w
            omega_yaw = abs(self._unwrapped_yaw - ref_entry[2]) / dt_w
            v_comp = max(0.0, v_raw - self.neck_lever_arm_m * omega_yaw)
            best_dist = dist_w
            if dist_w >= self.move_min_disp_m and v_comp >= self.move_min_speed_mps:
                best_dir = disp_w / dist_w

        # Además comprobar subventana rápida (dt >= 0.08) para respuesta ágil en giros reales de marcha
        if best_dir is None:
            for t_old, p_old, yaw_old in reversed(self._pose_hist):
                dt = t_now - t_old
                if dt < 0.08:
                    continue
                if dt > win_s:
                    break
                disp = xy - p_old
                dist = float(np.linalg.norm(disp))
                spd = dist / dt
                w_sub = abs(self._unwrapped_yaw - yaw_old) / dt
                vc_sub = max(0.0, spd - self.neck_lever_arm_m * w_sub)
                if dist >= self.move_min_disp_m and vc_sub >= self.move_min_speed_mps:
                    best_dir = disp / dist
                    best_dist = dist
                    v_comp = max(v_comp, vc_sub)
                    v_raw = max(v_raw, spd)
                    break

        imu_active = (
            self._last_imu_t_s is not None
            and self._last_acc_imu is not None
            and (t_now - self._last_imu_t_s) <= 0.25
            and (self._last_imu_t_s - t_now) <= 0.25
        )
        az_rms = 0.0
        gyr_rms = 0.0
        jerk_metric = 0.0
        az_f_cur: Optional[float] = None

        if imu_active:
            assert self._last_acc_imu is not None
            r_wg = quat_xyzw_to_rotmat(quat_ros_xyzw)
            acc_body = R_IMU_TO_GLASSES_BODY @ self._last_acc_imu
            az_world = float((r_wg @ acc_body)[2] - self.gravity_mps2)
            az_f = self._biquad.step(az_world, dt_tick)
            az_f_cur = az_f
            self._az_hist.append((t_now, az_f))
            while len(self._az_hist) > 1 and (t_now - self._az_hist[0][0]) > 0.50:
                self._az_hist.popleft()
            if len(self._az_hist) >= 3:
                vals_az = np.array([v for _, v in self._az_hist], dtype=np.float64)
                az_rms = float(np.sqrt(np.mean(vals_az * vals_az)))

            gyr_rms = self._last_gyr_rms
            while len(self._jerk_hist) > 1 and (t_now - self._jerk_hist[0][0]) > 0.50:
                self._jerk_hist.popleft()
            if len(self._jerk_hist) >= 3:
                j_vals = [v for _, v in self._jerk_hist]
                if len(j_vals) < 10:
                    jerk_metric = sorted(j_vals, reverse=True)[2]
                else:
                    jerk_metric = float(np.percentile(j_vals, 90))
            elif self._jerk_hist:
                jerk_metric = float(self._jerk_hist[-1][1])

        is_handling_now = imu_active and (jerk_metric > self.handling_jerk_thresh)
        if is_handling_now:
            self._hang_handle_until = t_now + 0.35

        if imu_active:
            is_walk_now = (not is_handling_now) and (
                (v_comp >= 0.18 and az_rms >= 0.16)
                or (v_comp >= 0.09 and az_rms >= 0.30)
                or (v_comp >= 0.28)
            )
        else:
            is_walk_now = (best_dir is not None) and (best_dist >= self.move_min_disp_m) and (v_comp >= self.move_min_speed_mps)

        if is_walk_now:
            self._hang_walk_until = t_now + 0.35

        if (
            self.heading_estimator_mode == "legacy"
            and is_walk_now
            and best_dir is not None
            and not is_handling_now
        ):
            self._last_move_dir_xy = best_dir.copy()

        if t_now <= self._hang_handle_until:
            state = "HANDLING"
        elif t_now <= self._hang_walk_until:
            state = "WALKING"
        elif (imu_active and gyr_rms > 0.30) or omega_yaw > 0.35:
            state = "HEAD_SCAN"
        else:
            state = "PAUSE"

        is_walking = state == "WALKING"
        is_handling = state == "HANDLING"
        is_paused = state in ("PAUSE", "HEAD_SCAN")

        if is_paused:
            if self._pause_since_s is None:
                self._pause_since_s = t_now
            pause_duration_s = max(0.0, t_now - self._pause_since_s)
        else:
            self._pause_since_s = None
            pause_duration_s = 0.0

        estimated_cadence_spm: Optional[float] = None
        if imu_active and az_f_cur is not None:
            self._cadence_az_buf.append((t_now, az_f_cur))
            while len(self._cadence_az_buf) > 1 and (t_now - self._cadence_az_buf[0][0]) > 3.5:
                self._cadence_az_buf.popleft()
            if is_walking and len(self._cadence_az_buf) >= 3:
                t_prev, v_prev = self._cadence_az_buf[-3]
                t_mid, v_mid = self._cadence_az_buf[-2]
                t_nxt, v_nxt = self._cadence_az_buf[-1]
                del t_prev, t_nxt
                if v_mid >= 0.20 and v_mid >= v_prev and v_mid > v_nxt:
                    if not self._step_peak_times or (t_mid - self._step_peak_times[-1]) >= 0.30:
                        if self._step_peak_times and (t_mid - self._step_peak_times[-1]) > 1.35:
                            self._step_peak_times.clear()
                        self._step_peak_times.append(t_mid)
            while self._step_peak_times and (t_now - self._step_peak_times[0]) > 4.0:
                self._step_peak_times.popleft()
            if is_handling or (is_paused and pause_duration_s > 1.0):
                self._step_peak_times.clear()
            if is_walking and len(self._step_peak_times) >= 4:
                peaks = list(self._step_peak_times)
                intervals = [
                    peaks[k] - peaks[k - 1]
                    for k in range(1, len(peaks))
                    if 0.33 <= (peaks[k] - peaks[k - 1]) <= 1.20
                ]
                if len(intervals) >= 3:
                    estimated_cadence_spm = round(60.0 / float(np.median(intervals)), 1)
        elif not imu_active:
            self._cadence_az_buf.clear()
            self._step_peak_times.clear()

        heading_sigma: Optional[float] = None
        heading_conf: Optional[float] = None
        heading_win: Optional[float] = None
        fast_dir: Optional[np.ndarray] = None
        fast_sigma: Optional[float] = None
        if self.heading_estimator_mode == "gait_cycle":
            self._cycle_est.note_cadence(t_now, estimated_cadence_spm)
            obs = self._cycle_est.update(t_now, xy, is_walking and not is_handling)
            if obs.dir_xy is not None:
                self._last_move_dir_xy = obs.dir_xy.copy()
                heading_sigma = float(obs.sigma_deg)
                heading_conf = float(obs.confidence)
                heading_win = float(obs.window_s)
            fobs = self._cycle_est.fast_observation
            if fobs.dir_xy is not None:
                fast_dir = fobs.dir_xy.copy()
                fast_sigma = float(fobs.sigma_deg)

        return MotionEstimate(
            state=state,
            is_walking=is_walking,
            is_paused=is_paused,
            is_handling=is_handling,
            v_raw_mps=v_raw,
            v_comp_mps=v_comp,
            omega_yaw_rads=omega_yaw,
            az_rms=az_rms,
            gyr_rms=gyr_rms,
            jerk_metric=jerk_metric,
            pause_duration_s=pause_duration_s,
            move_dir_xy=self._last_move_dir_xy.copy() if self._last_move_dir_xy is not None else None,
            imu_active=imu_active,
            effective_hz=float(effective_hz),
            biquad_fs_hz=float(self._biquad.fs),
            rate_mode=self.rate_mode,
            estimated_cadence_spm=estimated_cadence_spm,
            heading_sigma_deg=heading_sigma,
            heading_confidence=heading_conf,
            heading_window_s=heading_win,
            heading_fast_dir_xy=fast_dir,
            heading_fast_sigma_deg=fast_sigma,
        )

"""Carga y validación explícita de parámetros calibrados vs nominales para ANDA V0.3.0."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from pathlib import Path
from typing import Any, Dict, Optional, Tuple

import numpy as np
import yaml


def rpy_deg_to_rotmat(roll_deg: float, pitch_deg: float, yaw_deg: float) -> np.ndarray:
    """Matriz de rotación ZYX (R_z(yaw) @ R_y(pitch) @ R_x(roll))."""
    r = math.radians(float(roll_deg))
    p = math.radians(float(pitch_deg))
    y = math.radians(float(yaw_deg))
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]], dtype=np.float64)
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]], dtype=np.float64)
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    return rz @ ry @ rx


# Nominal ROS body (+X fwd, +Y left, +Z up) -> OpenCV optical (+X right, +Y down, +Z fwd)
NOMINAL_BODY_TO_OPTICAL_R = np.array(
    [
        [0.0, 0.0, 1.0],
        [-1.0, 0.0, 0.0],
        [0.0, -1.0, 0.0],
    ],
    dtype=np.float64,
)


@dataclass
class RgbCameraCalibration:
    calibrated: bool = False
    image_width: int = 1920
    image_height: int = 1080
    nominal_hfov_deg: float = 72.0
    camera_matrix: Optional[np.ndarray] = None
    distortion_coefficients: Optional[np.ndarray] = None

    def intrinsics_for_size(self, width: int, height: int) -> Tuple[np.ndarray, Optional[np.ndarray]]:
        """Devuelve (K, D) escalados a (width, height)."""
        w = int(width)
        h = int(height)
        if self.camera_matrix is not None and self.camera_matrix.shape == (3, 3):
            sx = float(w) / float(max(1, self.image_width))
            sy = float(h) / float(max(1, self.image_height))
            K = self.camera_matrix.copy()
            K[0, 0] *= sx
            K[0, 2] *= sx
            K[1, 1] *= sy
            K[1, 2] *= sy
            D = self.distortion_coefficients.copy() if self.distortion_coefficients is not None else None
            return K, D

        hfov_rad = math.radians(float(np.clip(self.nominal_hfov_deg, 20.0, 140.0)))
        fx = (0.5 * float(w)) / math.tan(0.5 * hfov_rad)
        fy = fx
        cx = 0.5 * float(w)
        cy = 0.5 * float(h)
        K = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64)
        return K, None


@dataclass
class RgbExtrinsicCalibration:
    calibrated: bool = False
    parent_frame: str = "anda_glasses_link"
    child_frame: str = "anda_rgb_optical"
    translation_m: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    rpy_deg: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))

    def rotation_matrix(self) -> np.ndarray:
        """Rotación R_glasses_rgb_optical que lleva puntos del marco óptico al marco corporal."""
        r_res = rpy_deg_to_rotmat(self.rpy_deg[0], self.rpy_deg[1], self.rpy_deg[2])
        return r_res @ NOMINAL_BODY_TO_OPTICAL_R


@dataclass
class DisplayOpticsCalibration:
    calibrated: bool = False
    hfov_deg: float = 44.5
    cx_offset_px: float = 0.0
    cy_offset_px: float = 0.0
    pitch_offset_deg: float = 0.0
    yaw_offset_deg: float = 0.0
    roll_offset_deg: float = 0.0
    predict_ms: float = 12.0


@dataclass
class GaitCalibration:
    eye_height_m: float = 1.55
    eye_height_calibrated: bool = False
    step_spacing_m: float = 0.55
    target_length_m: float = 0.72
    min_length_m: float = 0.20
    max_length_m: float = 1.00
    thickness_cm: float = 3.5
    start_dist_m: float = 0.65
    max_range_m: float = 4.20
    max_lines: int = 6
    perception_target_fps: float = 7.0
    process_width: int = 640
    process_height: int = 360
    model_id: str = "auto"
    intra_op_threads: int = 2
    # Alturas separadas: `eye_height_m` es la altura de RENDER (virtual, comoda visualmente).
    # La altura FISICA del usuario (estatura / gafas al suelo) es independiente; 0 = desconocida.
    user_stature_m: float = 0.0
    physical_eye_height_m: float = 0.0
    render_height_gain: float = 0.0  # 0 = usar DEFAULT_RENDER_HEIGHT_GAIN


# Gafas ~0.97 de la estatura (usuario de 1.70 m -> ~1.65 m) y ganancia de render 2.15/1.65 elegida en pruebas.
GLASSES_HEIGHT_RATIO = 0.97
DEFAULT_RENDER_HEIGHT_GAIN = 2.15 / 1.65


def physical_eye_height_from_stature(stature_m: float) -> float:
    return float(GLASSES_HEIGHT_RATIO * stature_m)


def resolve_heights(
    stature_m: float = 0.0,
    physical_eye_m: float = 0.0,
    render_height_m: float = 0.0,
    gain: float = 0.0,
) -> Tuple[float, float]:
    """(altura fisica de gafas, altura de render). La de render manda si se da; si no, gain * fisica."""
    phys = float(physical_eye_m) if physical_eye_m > 0.2 else (physical_eye_height_from_stature(stature_m) if stature_m > 0.5 else 0.0)
    g = float(gain) if gain > 0.0 else DEFAULT_RENDER_HEIGHT_GAIN
    render = float(render_height_m) if render_height_m > 0.2 else (g * phys if phys > 0.0 else 0.0)
    if phys <= 0.0 and render > 0.0:
        phys = render / g
    return phys, render


@dataclass
class SpatialDevConfig:
    step_spacing_m: float = 0.50
    line_length_m: float = 0.72
    thickness_cm: float = 3.5
    start_dist_m: float = 0.20
    max_range_m: float = 4.20
    behind_retire_m: float = -0.35
    lateral_retire_m: float = 1.60
    max_lines: int = 10
    touch_offset_m: float = 0.03
    tile_grid_spacing_m: float = 0.60
    move_window_s: float = 0.45
    move_min_disp_m: float = 0.12
    move_min_speed_mps: float = 0.15
    turn_realign_deg: float = 25.0
    turn_realign_disp_m: float = 0.18
    # Rumbo de marcha: "gait_cycle" (ventana de ciclo completo + incertidumbre) o "legacy" (ventana fija 0.45 s)
    heading_estimator: str = "gait_cycle"
    heading_sway_amp_m: float = 0.05
    heading_default_stride_s: float = 1.9
    heading_confirm_s: float = 0.25
    heading_sigma_k: float = 2.5
    heading_fine_min_dev_deg: float = 25.0
    heading_fast_sigma_k: float = 2.5
    heading_head_agree_deg: float = 25.0
    heading_head_assist_dev_deg: float = 0.0
    # Guardas de la via rapida / evidencia minima (evita realinear con ruido al arrancar/parar)
    heading_fast_max_sigma_deg: float = 20.0
    heading_min_speed_mps: float = 0.10
    heading_mode: str = "move_aligned"
    auto_calibrate_on_lock: bool = True
    down_gaze_enabled: bool = False
    down_gaze_enter_deg: float = 42.0
    down_gaze_exit_deg: float = 36.0
    down_gaze_fade_s: float = 0.16
    neck_lever_arm_m: float = 0.13
    handling_jerk_thresh: float = 850.0
    # Con metrónomo en las gafas: usar la sacudida filtrada a 40 Hz que manda la app nativa, con su propio umbral.
    vibration_filter_enabled: bool = False
    handling_jerk_lp_thresh: float = 300.0
    gaze_anticipate_deg: float = 28.0
    gaze_anticipate_hold_s: float = 0.65
    gaze_anticipate_max_omega_rads: float = 0.35
    gaze_anticipate_cooldown_s: float = 0.85
    gaze_anticipate_pause_min_s: float = 0.45
    gaze_anticipate_cone_deg: float = 12.0
    gaze_anticipate_max_gyr_rms: float = 0.45
    gaze_anticipate_use_short_omega: bool = False
    gaze_anticipate_require_down_gaze: bool = False
    gaze_anticipate_soft_decay_rate: float = 0.0
    progressive_transition: bool = False
    line_fade_in_s: float = 0.35
    line_spawn_stagger_s: float = 0.05
    retire_fade_near_s: float = 0.95
    retire_fade_far_s: float = 0.55
    retire_fade_overlap_s: float = 0.42
    retire_overlap_dist_m: float = 0.22
    retire_max_lines: int = 16
    glasses_clean_mode: bool = False
    near_proximity_enabled: bool = False
    near_min_dist_m: float = 0.12
    near_display_margin_frac: float = 0.05
    motion_filter_rate_mode: str = "legacy_60hz"
    motion_filter_fs_hz: float = 30.303
    # Salud del tracker y recuperacion (ver tracker_health.py)
    tracker_health_enabled: bool = True
    health_keep_heading_max_s: float = 2.0
    health_keep_heading_agree_deg: float = 30.0
    health_post_recover_hold_s: float = 1.5
    # Espera tras una pérdida sin cambio de marco antes de volver a dibujar (1.2 = como antes; el marco nuevo siempre espera 1.2).
    health_recover_same_frame_s: float = 1.2
    health_recover_after_s: float = 1.2   # con marco nuevo (el motor reinició el mundo)
    floor_follow_enabled: bool = True
    # --- Mejoras geométricas del 15-dic-2026 (docs/ANDA_LAB_GEOMETRIA.md). Todas apagadas: se conserva d2ee535. ---
    # Suelo según postura: al mirar abajo los ojos bajan f·sen(p) + u·(1-cos p); sin descontarlo, el suelo se hunde.
    posture_comp_enabled: bool = False
    posture_f_m: float = 0.08
    posture_u_m: float = 0.19
    # Escala del posicionamiento (metros del motor por metro real) aplicada solo a la altura del suelo.
    floor_vio_scale: float = 1.0
    # Fase de la rejilla: se recalcula al encenderse las líneas (nunca con líneas a la vista), no solo al anclar.
    gaze_rephase_enabled: bool = False
    # Parado: por debajo de gaze_small_turn_deg puede ser solo el cuello; se pide mirar gaze_small_hold_s (0 = como antes).
    gaze_small_turn_deg: float = 0.0
    gaze_small_hold_s: float = 1.2
    # Andando, la cabeza (media de heading_head_window_s) avala las realineaciones por marcha: si el rumbo nuevo se
    # aleja de ella se exige heading_head_doubt_s de evidencia; nunca se realinea solo por girar la cabeza.
    heading_head_support: bool = False
    heading_head_window_s: float = 1.0
    heading_head_doubt_s: float = 0.8
    heading_head_doubt_max_deg: float = 180.0  # desvíos mayores son giros de verdad: no se retrasan
    heading_head_joint_dev_deg: float = 18.0
    # Recentrado lateral (18-dic): las filas siguen de lado a la persona mientras camina (lejos rápido, cerca despacio).
    lane_recenter_enabled: bool = False
    lane_recenter_tau_s: float = 0.5
    lane_recenter_deadband_m: float = 0.07
    lane_recenter_near_mps: float = 0.2
    lane_recenter_far_mps: float = 0.6
    # Giro rápido (18-dic). El cuello no llega a turn_body_deg: con la cabeza tan lejos de la pista y ya frenando, giró el
    # cuerpo y no se espera la pausa. Andando, cabeza y avance de los últimos turn_path_window_s hacia el mismo lado bastan.
    turn_fast_enabled: bool = False
    turn_body_deg: float = 100.0
    turn_body_hold_s: float = 0.12
    turn_body_max_omega_rads: float = 0.9
    turn_head_deg: float = 30.0
    turn_path_window_s: float = 0.5
    turn_path_min_m: float = 0.15
    turn_path_ratio: float = 0.4
    turn_path_hold_s: float = 0.15
    turn_path_max_omega_rads: float = 1.2
    turn_cooldown_s: float = 0.5
    # Tras reorientar, un solo ajuste cuando la cabeza se asienta: el giro suele dispararse 15-20° antes de terminar.
    # En pleno giro se apunta a donde va a acabar la cabeza (velocidad x turn_lead_s, con tope), no a donde está: si no, las
    # líneas quedan en diagonal hasta el ajuste. 0 = a donde está.
    turn_lead_s: float = 0.0
    turn_lead_max_deg: float = 45.0
    # La realineación de marcha espera a que la cabeza deje de girar hacia ese lado, como mucho turn_wait_max_s (0 = no espera).
    turn_wait_max_s: float = 0.0
    turn_wait_rate_dps: float = 25.0
    turn_wait_recent_s: float = 1.5
    turn_settle_s: float = 2.5          # 0 = sin ajuste
    turn_settle_min_deg: float = 8.0
    turn_settle_max_deg: float = 60.0
    turn_settle_omega_rads: float = 0.35
    turn_settle_hold_s: float = 0.25
    turn_settle_agree_deg: float = 25.0
    # Quieto: parado, un giro de cabeza menor que esto no reorienta las líneas. Queda pendiente y solo se aplica si la
    # persona avanza gaze_pending_step_m hacia ese lado. 0 = como antes (reorienta tras sostener la mirada).
    gaze_body_turn_deg: float = 0.0
    gaze_pending_step_m: float = 0.15
    gaze_pending_cone_deg: float = 35.0
    gaze_rephase_min_hidden_s: float = 1.5
    # Parado, espera como mucho esto a que la cabeza deje de bajar para colocar la primera fila donde de verdad se mira.
    gaze_settle_max_s: float = 0.5
    # Fracción de imagen por encima del borde donde cae la primera fila: la cabeza rebota unos grados al asentarse.
    gaze_rephase_margin_frac: float = 0.05
    gaze_settle_rate_dps: float = 12.0
    # Alto real del lienzo de las gafas para el borde inferior visible (la app dibuja en 1920x1080, no x1200).
    display_height_px: int = 1200


@dataclass
class AudioCueingConfig:
    enabled_on_start: bool = False
    visual_enabled_on_start: bool = True
    bpm_presets: Tuple[float, ...] = (80.0, 100.0, 120.0)
    default_bpm_index: int = 1
    bpm: float = 100.0
    volume: float = 0.70
    volume_step: float = 0.10
    click_freq_hz: float = 1046.5
    click_duration_ms: float = 35.0
    device_policy: str = "auto"
    prefer_device_keywords: Tuple[str, ...] = ("viture", "luma")
    cue_mode: str = "fixed"
    nudge_pct: float = 5.0
    max_gain_pct: float = 10.0
    min_bpm: float = 40.0
    max_bpm: float = 140.0
    max_step_bpm: float = 0.8
    adjust_interval_s: float = 2.5


@dataclass
class AndaCalibrationConfig:
    rgb_camera: RgbCameraCalibration = field(default_factory=RgbCameraCalibration)
    rgb_extrinsic: RgbExtrinsicCalibration = field(default_factory=RgbExtrinsicCalibration)
    display_optics: DisplayOpticsCalibration = field(default_factory=DisplayOpticsCalibration)
    gait: GaitCalibration = field(default_factory=GaitCalibration)
    spatial_dev: SpatialDevConfig = field(default_factory=SpatialDevConfig)
    audio_cueing: AudioCueingConfig = field(default_factory=AudioCueingConfig)
    source_path: Optional[str] = None

    def uncalibrated_warnings(self) -> Tuple[str, ...]:
        warns = []
        if not self.rgb_camera.calibrated:
            warns.append("RGB K/D nominal")
        if not self.rgb_extrinsic.calibrated:
            warns.append("Extrinseca RGB nominal")
        if not self.display_optics.calibrated:
            warns.append("Optica display nominal")
        if not self.gait.eye_height_calibrated:
            warns.append(f"Altura ocular nominal ({self.gait.eye_height_m:.2f}m)")
        return tuple(warns)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "rgb_camera": {
                "calibrated": self.rgb_camera.calibrated,
                "image_width": self.rgb_camera.image_width,
                "image_height": self.rgb_camera.image_height,
                "nominal_hfov_deg": self.rgb_camera.nominal_hfov_deg,
                "camera_matrix": self.rgb_camera.camera_matrix.tolist()
                if self.rgb_camera.camera_matrix is not None
                else [],
                "distortion_coefficients": self.rgb_camera.distortion_coefficients.tolist()
                if self.rgb_camera.distortion_coefficients is not None
                else [],
            },
            "rgb_extrinsic": {
                "calibrated": self.rgb_extrinsic.calibrated,
                "translation_m": self.rgb_extrinsic.translation_m.tolist(),
                "rpy_deg": self.rgb_extrinsic.rpy_deg.tolist(),
            },
            "display_optics": {
                "calibrated": self.display_optics.calibrated,
                "hfov_deg": self.display_optics.hfov_deg,
                "cx_offset_px": self.display_optics.cx_offset_px,
                "cy_offset_px": self.display_optics.cy_offset_px,
                "pitch_offset_deg": self.display_optics.pitch_offset_deg,
                "yaw_offset_deg": self.display_optics.yaw_offset_deg,
                "roll_offset_deg": self.display_optics.roll_offset_deg,
                "predict_ms": self.display_optics.predict_ms,
            },
            "gait": {
                "eye_height_m": self.gait.eye_height_m,
                "eye_height_calibrated": self.gait.eye_height_calibrated,
                "step_spacing_m": self.gait.step_spacing_m,
                "target_length_m": self.gait.target_length_m,
                "min_length_m": self.gait.min_length_m,
                "max_length_m": self.gait.max_length_m,
                "thickness_cm": self.gait.thickness_cm,
                "start_dist_m": self.gait.start_dist_m,
                "max_range_m": self.gait.max_range_m,
                "max_lines": self.gait.max_lines,
                "perception_target_fps": self.gait.perception_target_fps,
                "process_width": self.gait.process_width,
                "process_height": self.gait.process_height,
                "model_id": self.gait.model_id,
                "intra_op_threads": self.gait.intra_op_threads,
                "user_stature_m": self.gait.user_stature_m,
                "physical_eye_height_m": self.gait.physical_eye_height_m,
                "render_height_gain": self.gait.render_height_gain,
            },
            "spatial_dev": {
                "step_spacing_m": self.spatial_dev.step_spacing_m,
                "line_length_m": self.spatial_dev.line_length_m,
                "thickness_cm": self.spatial_dev.thickness_cm,
                "start_dist_m": self.spatial_dev.start_dist_m,
                "max_range_m": self.spatial_dev.max_range_m,
                "behind_retire_m": self.spatial_dev.behind_retire_m,
                "lateral_retire_m": self.spatial_dev.lateral_retire_m,
                "max_lines": self.spatial_dev.max_lines,
                "touch_offset_m": self.spatial_dev.touch_offset_m,
                "tile_grid_spacing_m": self.spatial_dev.tile_grid_spacing_m,
                "move_window_s": self.spatial_dev.move_window_s,
                "move_min_disp_m": self.spatial_dev.move_min_disp_m,
                "move_min_speed_mps": self.spatial_dev.move_min_speed_mps,
                "turn_realign_deg": self.spatial_dev.turn_realign_deg,
                "turn_realign_disp_m": self.spatial_dev.turn_realign_disp_m,
                "heading_estimator": self.spatial_dev.heading_estimator,
                "heading_sway_amp_m": self.spatial_dev.heading_sway_amp_m,
                "heading_default_stride_s": self.spatial_dev.heading_default_stride_s,
                "heading_confirm_s": self.spatial_dev.heading_confirm_s,
                "heading_sigma_k": self.spatial_dev.heading_sigma_k,
                "heading_fine_min_dev_deg": self.spatial_dev.heading_fine_min_dev_deg,
                "heading_fast_sigma_k": self.spatial_dev.heading_fast_sigma_k,
                "heading_head_agree_deg": self.spatial_dev.heading_head_agree_deg,
                "heading_head_assist_dev_deg": self.spatial_dev.heading_head_assist_dev_deg,
                "heading_fast_max_sigma_deg": self.spatial_dev.heading_fast_max_sigma_deg,
                "heading_min_speed_mps": self.spatial_dev.heading_min_speed_mps,
                "heading_mode": self.spatial_dev.heading_mode,
                "auto_calibrate_on_lock": self.spatial_dev.auto_calibrate_on_lock,
                "down_gaze_enabled": self.spatial_dev.down_gaze_enabled,
                "down_gaze_enter_deg": self.spatial_dev.down_gaze_enter_deg,
                "down_gaze_exit_deg": self.spatial_dev.down_gaze_exit_deg,
                "down_gaze_fade_s": self.spatial_dev.down_gaze_fade_s,
                "neck_lever_arm_m": self.spatial_dev.neck_lever_arm_m,
                "handling_jerk_thresh": self.spatial_dev.handling_jerk_thresh,
                "vibration_filter_enabled": self.spatial_dev.vibration_filter_enabled,
                "handling_jerk_lp_thresh": self.spatial_dev.handling_jerk_lp_thresh,
                "gaze_anticipate_deg": self.spatial_dev.gaze_anticipate_deg,
                "gaze_anticipate_hold_s": self.spatial_dev.gaze_anticipate_hold_s,
                "gaze_anticipate_max_omega_rads": self.spatial_dev.gaze_anticipate_max_omega_rads,
                "gaze_anticipate_cooldown_s": self.spatial_dev.gaze_anticipate_cooldown_s,
                "gaze_anticipate_pause_min_s": self.spatial_dev.gaze_anticipate_pause_min_s,
                "gaze_anticipate_cone_deg": self.spatial_dev.gaze_anticipate_cone_deg,
                "gaze_anticipate_max_gyr_rms": self.spatial_dev.gaze_anticipate_max_gyr_rms,
                "gaze_anticipate_use_short_omega": self.spatial_dev.gaze_anticipate_use_short_omega,
                "gaze_anticipate_require_down_gaze": self.spatial_dev.gaze_anticipate_require_down_gaze,
                "gaze_anticipate_soft_decay_rate": self.spatial_dev.gaze_anticipate_soft_decay_rate,
                "progressive_transition": self.spatial_dev.progressive_transition,
                "line_fade_in_s": self.spatial_dev.line_fade_in_s,
                "line_spawn_stagger_s": self.spatial_dev.line_spawn_stagger_s,
                "retire_fade_near_s": self.spatial_dev.retire_fade_near_s,
                "retire_fade_far_s": self.spatial_dev.retire_fade_far_s,
                "retire_fade_overlap_s": self.spatial_dev.retire_fade_overlap_s,
                "retire_overlap_dist_m": self.spatial_dev.retire_overlap_dist_m,
                "retire_max_lines": self.spatial_dev.retire_max_lines,
                "glasses_clean_mode": self.spatial_dev.glasses_clean_mode,
                "near_proximity_enabled": self.spatial_dev.near_proximity_enabled,
                "near_min_dist_m": self.spatial_dev.near_min_dist_m,
                "near_display_margin_frac": self.spatial_dev.near_display_margin_frac,
                "motion_filter_rate_mode": self.spatial_dev.motion_filter_rate_mode,
                "motion_filter_fs_hz": self.spatial_dev.motion_filter_fs_hz,
                "tracker_health_enabled": self.spatial_dev.tracker_health_enabled,
                "health_keep_heading_max_s": self.spatial_dev.health_keep_heading_max_s,
                "health_keep_heading_agree_deg": self.spatial_dev.health_keep_heading_agree_deg,
                "health_post_recover_hold_s": self.spatial_dev.health_post_recover_hold_s,
                "health_recover_same_frame_s": self.spatial_dev.health_recover_same_frame_s,
                "health_recover_after_s": self.spatial_dev.health_recover_after_s,
                "floor_follow_enabled": self.spatial_dev.floor_follow_enabled,
                "posture_comp_enabled": self.spatial_dev.posture_comp_enabled,
                "posture_f_m": self.spatial_dev.posture_f_m,
                "posture_u_m": self.spatial_dev.posture_u_m,
                "floor_vio_scale": self.spatial_dev.floor_vio_scale,
                "gaze_small_turn_deg": self.spatial_dev.gaze_small_turn_deg,
                "gaze_small_hold_s": self.spatial_dev.gaze_small_hold_s,
                "heading_head_support": self.spatial_dev.heading_head_support,
                "heading_head_window_s": self.spatial_dev.heading_head_window_s,
                "heading_head_doubt_s": self.spatial_dev.heading_head_doubt_s,
                "heading_head_doubt_max_deg": self.spatial_dev.heading_head_doubt_max_deg,
                "heading_head_joint_dev_deg": self.spatial_dev.heading_head_joint_dev_deg,
                "lane_recenter_enabled": self.spatial_dev.lane_recenter_enabled,
                "lane_recenter_tau_s": self.spatial_dev.lane_recenter_tau_s,
                "lane_recenter_deadband_m": self.spatial_dev.lane_recenter_deadband_m,
                "lane_recenter_near_mps": self.spatial_dev.lane_recenter_near_mps,
                "lane_recenter_far_mps": self.spatial_dev.lane_recenter_far_mps,
                "turn_fast_enabled": self.spatial_dev.turn_fast_enabled,
                "turn_body_deg": self.spatial_dev.turn_body_deg,
                "turn_body_hold_s": self.spatial_dev.turn_body_hold_s,
                "turn_body_max_omega_rads": self.spatial_dev.turn_body_max_omega_rads,
                "turn_head_deg": self.spatial_dev.turn_head_deg,
                "turn_path_window_s": self.spatial_dev.turn_path_window_s,
                "turn_path_min_m": self.spatial_dev.turn_path_min_m,
                "turn_path_ratio": self.spatial_dev.turn_path_ratio,
                "turn_path_hold_s": self.spatial_dev.turn_path_hold_s,
                "turn_path_max_omega_rads": self.spatial_dev.turn_path_max_omega_rads,
                "turn_cooldown_s": self.spatial_dev.turn_cooldown_s,
                "turn_lead_s": self.spatial_dev.turn_lead_s,
                "turn_lead_max_deg": self.spatial_dev.turn_lead_max_deg,
                "turn_wait_max_s": self.spatial_dev.turn_wait_max_s,
                "turn_wait_rate_dps": self.spatial_dev.turn_wait_rate_dps,
                "turn_wait_recent_s": self.spatial_dev.turn_wait_recent_s,
                "turn_settle_s": self.spatial_dev.turn_settle_s,
                "turn_settle_min_deg": self.spatial_dev.turn_settle_min_deg,
                "turn_settle_max_deg": self.spatial_dev.turn_settle_max_deg,
                "turn_settle_omega_rads": self.spatial_dev.turn_settle_omega_rads,
                "turn_settle_hold_s": self.spatial_dev.turn_settle_hold_s,
                "turn_settle_agree_deg": self.spatial_dev.turn_settle_agree_deg,
                "gaze_body_turn_deg": self.spatial_dev.gaze_body_turn_deg,
                "gaze_pending_step_m": self.spatial_dev.gaze_pending_step_m,
                "gaze_pending_cone_deg": self.spatial_dev.gaze_pending_cone_deg,
                "gaze_rephase_enabled": self.spatial_dev.gaze_rephase_enabled,
                "gaze_rephase_min_hidden_s": self.spatial_dev.gaze_rephase_min_hidden_s,
                "gaze_rephase_margin_frac": self.spatial_dev.gaze_rephase_margin_frac,
                "gaze_settle_max_s": self.spatial_dev.gaze_settle_max_s,
                "gaze_settle_rate_dps": self.spatial_dev.gaze_settle_rate_dps,
                "display_height_px": self.spatial_dev.display_height_px,
            },
            "audio_cueing": {
                "enabled_on_start": bool(self.audio_cueing.enabled_on_start),
                "visual_enabled_on_start": bool(self.audio_cueing.visual_enabled_on_start),
                "bpm_presets": [float(v) for v in self.audio_cueing.bpm_presets],
                "default_bpm_index": int(self.audio_cueing.default_bpm_index),
                "bpm": float(self.audio_cueing.bpm),
                "volume": float(self.audio_cueing.volume),
                "volume_step": float(self.audio_cueing.volume_step),
                "click_freq_hz": float(self.audio_cueing.click_freq_hz),
                "click_duration_ms": float(self.audio_cueing.click_duration_ms),
                "device_policy": str(self.audio_cueing.device_policy),
                "prefer_device_keywords": [str(k) for k in self.audio_cueing.prefer_device_keywords],
                "cue_mode": str(self.audio_cueing.cue_mode),
                "nudge_pct": float(self.audio_cueing.nudge_pct),
                "max_gain_pct": float(self.audio_cueing.max_gain_pct),
                "min_bpm": float(self.audio_cueing.min_bpm),
                "max_bpm": float(self.audio_cueing.max_bpm),
                "max_step_bpm": float(self.audio_cueing.max_step_bpm),
                "adjust_interval_s": float(self.audio_cueing.adjust_interval_s),
            },
        }


def load_calibration_config(path: Optional[str | Path] = None) -> AndaCalibrationConfig:
    """Carga un YAML de calibración V0.3.0; si no se especifica, devuelve valores nominales."""
    if not path:
        return AndaCalibrationConfig()
    p = Path(path)
    if not p.is_file():
        return AndaCalibrationConfig(source_path=str(p))

    raw = yaml.safe_load(p.read_text(encoding="utf-8")) or {}
    return calibration_from_dict(raw, source_path=str(p))


def calibration_from_dict(raw: Dict[str, Any], source_path: Optional[str] = None) -> AndaCalibrationConfig:
    """Construye AndaCalibrationConfig a partir de un diccionario deserializado."""

    rgb_raw = raw.get("rgb_camera") or {}
    k_list = rgb_raw.get("camera_matrix") or []
    d_list = rgb_raw.get("distortion_coefficients") or []
    k_mat = (
        np.asarray(k_list, dtype=np.float64).reshape(3, 3)
        if len(k_list) == 9 or (isinstance(k_list, list) and len(k_list) == 3)
        else None
    )
    d_vec = np.asarray(d_list, dtype=np.float64).reshape(-1) if len(d_list) > 0 else None
    rgb_cam = RgbCameraCalibration(
        calibrated=bool(rgb_raw.get("calibrated", False)) and (k_mat is not None),
        image_width=int(rgb_raw.get("image_width", 1920)),
        image_height=int(rgb_raw.get("image_height", 1080)),
        nominal_hfov_deg=float(rgb_raw.get("nominal_hfov_deg", 72.0)),
        camera_matrix=k_mat,
        distortion_coefficients=d_vec,
    )

    ext_raw = raw.get("rgb_extrinsic") or {}
    t_m = np.asarray(ext_raw.get("translation_m", [0.0, 0.0, 0.0]), dtype=np.float64).reshape(3)
    rpy = np.asarray(ext_raw.get("rpy_deg", [0.0, 0.0, 0.0]), dtype=np.float64).reshape(3)
    rgb_ext = RgbExtrinsicCalibration(
        calibrated=bool(ext_raw.get("calibrated", False)),
        parent_frame=str(ext_raw.get("parent_frame", "anda_glasses_link")),
        child_frame=str(ext_raw.get("child_frame", "anda_rgb_optical")),
        translation_m=t_m,
        rpy_deg=rpy,
    )

    disp_raw = raw.get("display_optics") or {}
    disp = DisplayOpticsCalibration(
        calibrated=bool(disp_raw.get("calibrated", False)),
        hfov_deg=float(disp_raw.get("hfov_deg", 44.5)),
        cx_offset_px=float(disp_raw.get("cx_offset_px", 0.0)),
        cy_offset_px=float(disp_raw.get("cy_offset_px", 0.0)),
        pitch_offset_deg=float(disp_raw.get("pitch_offset_deg", 0.0)),
        yaw_offset_deg=float(disp_raw.get("yaw_offset_deg", 0.0)),
        roll_offset_deg=float(disp_raw.get("roll_offset_deg", 0.0)),
        predict_ms=float(disp_raw.get("predict_ms", 12.0)),
    )

    gait_raw = raw.get("gait") or {}
    gait = GaitCalibration(
        eye_height_m=float(gait_raw.get("eye_height_m", 1.55)),
        eye_height_calibrated=bool(gait_raw.get("eye_height_calibrated", False)),
        step_spacing_m=float(gait_raw.get("step_spacing_m", 0.55)),
        target_length_m=float(gait_raw.get("target_length_m", 0.72)),
        min_length_m=float(gait_raw.get("min_length_m", 0.20)),
        max_length_m=float(gait_raw.get("max_length_m", 1.00)),
        thickness_cm=float(gait_raw.get("thickness_cm", 3.5)),
        start_dist_m=float(gait_raw.get("start_dist_m", 0.65)),
        max_range_m=float(gait_raw.get("max_range_m", 4.20)),
        max_lines=int(gait_raw.get("max_lines", 6)),
        perception_target_fps=float(gait_raw.get("perception_target_fps", 7.0)),
        process_width=int(gait_raw.get("process_width", 640)),
        process_height=int(gait_raw.get("process_height", 360)),
        model_id=str(gait_raw.get("model_id", "auto")),
        intra_op_threads=int(gait_raw.get("intra_op_threads", 2)),
        user_stature_m=float(gait_raw.get("user_stature_m", 0.0)),
        physical_eye_height_m=float(gait_raw.get("physical_eye_height_m", 0.0)),
        render_height_gain=float(gait_raw.get("render_height_gain", 0.0)),
    )

    sdev_raw = raw.get("spatial_dev") or {}
    sdev = SpatialDevConfig(
        step_spacing_m=float(sdev_raw.get("step_spacing_m", 0.50)),
        line_length_m=float(sdev_raw.get("line_length_m", 0.72)),
        thickness_cm=float(sdev_raw.get("thickness_cm", 3.5)),
        start_dist_m=float(sdev_raw.get("start_dist_m", 0.20)),
        max_range_m=float(sdev_raw.get("max_range_m", 4.20)),
        behind_retire_m=float(sdev_raw.get("behind_retire_m", -0.35)),
        lateral_retire_m=float(sdev_raw.get("lateral_retire_m", 1.60)),
        max_lines=int(sdev_raw.get("max_lines", 10)),
        touch_offset_m=float(sdev_raw.get("touch_offset_m", 0.03)),
        tile_grid_spacing_m=float(sdev_raw.get("tile_grid_spacing_m", 0.60)),
        move_window_s=float(sdev_raw.get("move_window_s", 0.45)),
        move_min_disp_m=float(sdev_raw.get("move_min_disp_m", 0.12)),
        move_min_speed_mps=float(sdev_raw.get("move_min_speed_mps", 0.15)),
        turn_realign_deg=float(sdev_raw.get("turn_realign_deg", 25.0)),
        turn_realign_disp_m=float(sdev_raw.get("turn_realign_disp_m", 0.18)),
        heading_estimator=str(sdev_raw.get("heading_estimator", "gait_cycle")),
        heading_sway_amp_m=float(sdev_raw.get("heading_sway_amp_m", 0.05)),
        heading_default_stride_s=float(sdev_raw.get("heading_default_stride_s", 1.9)),
        heading_confirm_s=float(sdev_raw.get("heading_confirm_s", 0.25)),
        heading_sigma_k=float(sdev_raw.get("heading_sigma_k", 2.5)),
        heading_fine_min_dev_deg=float(sdev_raw.get("heading_fine_min_dev_deg", 25.0)),
        heading_fast_sigma_k=float(sdev_raw.get("heading_fast_sigma_k", 2.5)),
        heading_head_agree_deg=float(sdev_raw.get("heading_head_agree_deg", 25.0)),
        heading_head_assist_dev_deg=float(sdev_raw.get("heading_head_assist_dev_deg", 0.0)),
        heading_fast_max_sigma_deg=float(sdev_raw.get("heading_fast_max_sigma_deg", 20.0)),
        heading_min_speed_mps=float(sdev_raw.get("heading_min_speed_mps", 0.10)),
        heading_mode=str(sdev_raw.get("heading_mode", "move_aligned")),
        auto_calibrate_on_lock=bool(sdev_raw.get("auto_calibrate_on_lock", True)),
        down_gaze_enabled=bool(sdev_raw.get("down_gaze_enabled", False)),
        down_gaze_enter_deg=float(sdev_raw.get("down_gaze_enter_deg", 42.0)),
        down_gaze_exit_deg=float(sdev_raw.get("down_gaze_exit_deg", 36.0)),
        down_gaze_fade_s=float(sdev_raw.get("down_gaze_fade_s", 0.16)),
        neck_lever_arm_m=float(sdev_raw.get("neck_lever_arm_m", 0.13)),
        handling_jerk_thresh=float(sdev_raw.get("handling_jerk_thresh", 850.0)),
        vibration_filter_enabled=bool(sdev_raw.get("vibration_filter_enabled", False)),
        handling_jerk_lp_thresh=float(sdev_raw.get("handling_jerk_lp_thresh", 300.0)),
        gaze_anticipate_deg=float(sdev_raw.get("gaze_anticipate_deg", 28.0)),
        gaze_anticipate_hold_s=float(sdev_raw.get("gaze_anticipate_hold_s", 0.65)),
        gaze_anticipate_max_omega_rads=float(sdev_raw.get("gaze_anticipate_max_omega_rads", 0.35)),
        gaze_anticipate_cooldown_s=float(sdev_raw.get("gaze_anticipate_cooldown_s", 0.85)),
        gaze_anticipate_pause_min_s=float(sdev_raw.get("gaze_anticipate_pause_min_s", 0.45)),
        gaze_anticipate_cone_deg=float(sdev_raw.get("gaze_anticipate_cone_deg", 12.0)),
        gaze_anticipate_max_gyr_rms=float(sdev_raw.get("gaze_anticipate_max_gyr_rms", 0.45)),
        gaze_anticipate_use_short_omega=bool(sdev_raw.get("gaze_anticipate_use_short_omega", False)),
        gaze_anticipate_require_down_gaze=bool(sdev_raw.get("gaze_anticipate_require_down_gaze", False)),
        gaze_anticipate_soft_decay_rate=float(sdev_raw.get("gaze_anticipate_soft_decay_rate", 0.0)),
        progressive_transition=bool(sdev_raw.get("progressive_transition", False)),
        line_fade_in_s=float(sdev_raw.get("line_fade_in_s", 0.35)),
        line_spawn_stagger_s=float(sdev_raw.get("line_spawn_stagger_s", 0.05)),
        retire_fade_near_s=float(sdev_raw.get("retire_fade_near_s", 0.95)),
        retire_fade_far_s=float(sdev_raw.get("retire_fade_far_s", 0.55)),
        retire_fade_overlap_s=float(sdev_raw.get("retire_fade_overlap_s", 0.42)),
        retire_overlap_dist_m=float(sdev_raw.get("retire_overlap_dist_m", 0.22)),
        retire_max_lines=int(sdev_raw.get("retire_max_lines", 16)),
        glasses_clean_mode=bool(sdev_raw.get("glasses_clean_mode", False)),
        near_proximity_enabled=bool(sdev_raw.get("near_proximity_enabled", False)),
        near_min_dist_m=float(sdev_raw.get("near_min_dist_m", 0.12)),
        near_display_margin_frac=float(sdev_raw.get("near_display_margin_frac", 0.05)),
        motion_filter_rate_mode=str(sdev_raw.get("motion_filter_rate_mode", "legacy_60hz")),
        motion_filter_fs_hz=float(sdev_raw.get("motion_filter_fs_hz", 30.303)),
        tracker_health_enabled=bool(sdev_raw.get("tracker_health_enabled", True)),
        health_keep_heading_max_s=float(sdev_raw.get("health_keep_heading_max_s", 2.0)),
        health_keep_heading_agree_deg=float(sdev_raw.get("health_keep_heading_agree_deg", 30.0)),
        health_post_recover_hold_s=float(sdev_raw.get("health_post_recover_hold_s", 1.5)),
        health_recover_same_frame_s=float(sdev_raw.get("health_recover_same_frame_s", 1.2)),
        health_recover_after_s=float(sdev_raw.get("health_recover_after_s", 1.2)),
        floor_follow_enabled=bool(sdev_raw.get("floor_follow_enabled", True)),
        posture_comp_enabled=bool(sdev_raw.get("posture_comp_enabled", False)),
        posture_f_m=float(sdev_raw.get("posture_f_m", 0.08)),
        posture_u_m=float(sdev_raw.get("posture_u_m", 0.19)),
        floor_vio_scale=float(sdev_raw.get("floor_vio_scale", 1.0)),
        gaze_small_turn_deg=float(sdev_raw.get("gaze_small_turn_deg", 0.0)),
        gaze_small_hold_s=float(sdev_raw.get("gaze_small_hold_s", 1.2)),
        heading_head_support=bool(sdev_raw.get("heading_head_support", False)),
        heading_head_window_s=float(sdev_raw.get("heading_head_window_s", 1.0)),
        heading_head_doubt_s=float(sdev_raw.get("heading_head_doubt_s", 0.8)),
        heading_head_doubt_max_deg=float(sdev_raw.get("heading_head_doubt_max_deg", 180.0)),
        heading_head_joint_dev_deg=float(sdev_raw.get("heading_head_joint_dev_deg", 18.0)),
        lane_recenter_enabled=bool(sdev_raw.get("lane_recenter_enabled", False)),
        lane_recenter_tau_s=float(sdev_raw.get("lane_recenter_tau_s", 0.5)),
        lane_recenter_deadband_m=float(sdev_raw.get("lane_recenter_deadband_m", 0.07)),
        lane_recenter_near_mps=float(sdev_raw.get("lane_recenter_near_mps", 0.2)),
        lane_recenter_far_mps=float(sdev_raw.get("lane_recenter_far_mps", 0.6)),
        turn_fast_enabled=bool(sdev_raw.get("turn_fast_enabled", False)),
        turn_body_deg=float(sdev_raw.get("turn_body_deg", 100.0)),
        turn_body_hold_s=float(sdev_raw.get("turn_body_hold_s", 0.12)),
        turn_body_max_omega_rads=float(sdev_raw.get("turn_body_max_omega_rads", 0.9)),
        turn_head_deg=float(sdev_raw.get("turn_head_deg", 30.0)),
        turn_path_window_s=float(sdev_raw.get("turn_path_window_s", 0.5)),
        turn_path_min_m=float(sdev_raw.get("turn_path_min_m", 0.15)),
        turn_path_ratio=float(sdev_raw.get("turn_path_ratio", 0.4)),
        turn_path_hold_s=float(sdev_raw.get("turn_path_hold_s", 0.15)),
        turn_path_max_omega_rads=float(sdev_raw.get("turn_path_max_omega_rads", 1.2)),
        turn_cooldown_s=float(sdev_raw.get("turn_cooldown_s", 0.5)),
        turn_lead_s=float(sdev_raw.get("turn_lead_s", 0.0)),
        turn_lead_max_deg=float(sdev_raw.get("turn_lead_max_deg", 45.0)),
        turn_wait_max_s=float(sdev_raw.get("turn_wait_max_s", 0.0)),
        turn_wait_rate_dps=float(sdev_raw.get("turn_wait_rate_dps", 25.0)),
        turn_wait_recent_s=float(sdev_raw.get("turn_wait_recent_s", 1.5)),
        turn_settle_s=float(sdev_raw.get("turn_settle_s", 2.5)),
        turn_settle_min_deg=float(sdev_raw.get("turn_settle_min_deg", 8.0)),
        turn_settle_max_deg=float(sdev_raw.get("turn_settle_max_deg", 60.0)),
        turn_settle_omega_rads=float(sdev_raw.get("turn_settle_omega_rads", 0.35)),
        turn_settle_hold_s=float(sdev_raw.get("turn_settle_hold_s", 0.25)),
        turn_settle_agree_deg=float(sdev_raw.get("turn_settle_agree_deg", 25.0)),
        gaze_body_turn_deg=float(sdev_raw.get("gaze_body_turn_deg", 0.0)),
        gaze_pending_step_m=float(sdev_raw.get("gaze_pending_step_m", 0.15)),
        gaze_pending_cone_deg=float(sdev_raw.get("gaze_pending_cone_deg", 35.0)),
        gaze_rephase_enabled=bool(sdev_raw.get("gaze_rephase_enabled", False)),
        gaze_rephase_min_hidden_s=float(sdev_raw.get("gaze_rephase_min_hidden_s", 1.5)),
        gaze_rephase_margin_frac=float(sdev_raw.get("gaze_rephase_margin_frac", 0.05)),
        gaze_settle_max_s=float(sdev_raw.get("gaze_settle_max_s", 0.5)),
        gaze_settle_rate_dps=float(sdev_raw.get("gaze_settle_rate_dps", 12.0)),
        display_height_px=int(sdev_raw.get("display_height_px", 1200)),
    )

    ac_raw = raw.get("audio_cueing") or {}
    presets_raw = ac_raw.get("bpm_presets") or [80.0, 100.0, 120.0]
    bpm_presets = tuple(float(v) for v in presets_raw) if presets_raw else (80.0, 100.0, 120.0)
    def_idx = int(ac_raw.get("default_bpm_index", 1))
    if def_idx < 0 or def_idx >= len(bpm_presets):
        def_idx = min(1, max(0, len(bpm_presets) - 1))
    kw_raw = ac_raw.get("prefer_device_keywords") or ["viture", "luma"]
    prefer_kw = tuple(str(k).strip().lower() for k in kw_raw if str(k).strip()) or ("viture", "luma")
    raw_cue_mode = str(ac_raw.get("cue_mode", "fixed")).strip().lower()
    cue_mode = raw_cue_mode if raw_cue_mode in ("fixed", "auto_fixed", "adaptive") else "fixed"
    max_gain_pct = float(np.clip(float(ac_raw.get("max_gain_pct", 10.0)), 0.0, 10.0))
    nudge_pct = float(np.clip(float(ac_raw.get("nudge_pct", 5.0)), 0.0, max_gain_pct))
    min_bpm = float(np.clip(float(ac_raw.get("min_bpm", 40.0)), 30.0, 200.0))
    max_bpm = float(np.clip(float(ac_raw.get("max_bpm", 140.0)), min_bpm + 5.0, 240.0))
    max_step_bpm = float(np.clip(float(ac_raw.get("max_step_bpm", 0.8)), 0.1, 5.0))
    adjust_interval_s = float(np.clip(float(ac_raw.get("adjust_interval_s", 2.5)), 0.5, 30.0))
    audio_cue = AudioCueingConfig(
        enabled_on_start=bool(ac_raw.get("enabled_on_start", False)),
        visual_enabled_on_start=bool(ac_raw.get("visual_enabled_on_start", True)),
        bpm_presets=bpm_presets,
        default_bpm_index=def_idx,
        bpm=float(ac_raw.get("bpm", bpm_presets[def_idx])),
        volume=float(np.clip(float(ac_raw.get("volume", 0.70)), 0.0, 1.0)),
        volume_step=float(np.clip(float(ac_raw.get("volume_step", 0.10)), 0.01, 0.50)),
        click_freq_hz=float(ac_raw.get("click_freq_hz", 1046.5)),
        click_duration_ms=float(ac_raw.get("click_duration_ms", 35.0)),
        device_policy=str(ac_raw.get("device_policy", "auto")),
        prefer_device_keywords=prefer_kw,
        cue_mode=cue_mode,
        nudge_pct=nudge_pct,
        max_gain_pct=max_gain_pct,
        min_bpm=min_bpm,
        max_bpm=max_bpm,
        max_step_bpm=max_step_bpm,
        adjust_interval_s=adjust_interval_s,
    )

    return AndaCalibrationConfig(
        rgb_camera=rgb_cam,
        rgb_extrinsic=rgb_ext,
        display_optics=disp,
        gait=gait,
        spatial_dev=sdev,
        audio_cueing=audio_cue,
        source_path=source_path,
    )


def _clean_yaml_values(obj: Any) -> Any:
    if isinstance(obj, bool):
        return obj
    if isinstance(obj, float):
        return round(obj, 4)
    if isinstance(obj, dict):
        return {k: _clean_yaml_values(v) for k, v in obj.items()}
    if isinstance(obj, list):
        return [_clean_yaml_values(v) for v in obj]
    return obj


def save_calibration_config(calib: AndaCalibrationConfig, path: Optional[str | Path] = None) -> Path:
    """Actualiza el archivo YAML de calibración preservando claves existentes."""
    default_yaml = Path(__file__).resolve().parents[3] / "config" / "v030" / "viture_calibration.yaml"
    target = Path(path or calib.source_path or default_yaml)
    data: Dict[str, Any] = {}
    if target.is_file():
        data = yaml.safe_load(target.read_text(encoding="utf-8")) or {}

    data.setdefault("schema_version", 1)
    d_new = _clean_yaml_values(calib.to_dict())
    for sec in ("display_optics", "gait", "spatial_dev", "audio_cueing"):
        merged = dict(data.get(sec) or {})
        merged.update(d_new[sec])
        data[sec] = merged

    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(yaml.safe_dump(data, sort_keys=False, allow_unicode=True), encoding="utf-8")
    calib.source_path = str(target)
    return target

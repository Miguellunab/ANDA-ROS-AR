"""Núcleo espacial puro (sin IA) para ANDA V0.3.1 en modo de desarrollo controlado."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import dataclasses
import math
from typing import Deque, Dict, List, Optional, Tuple

import numpy as np

from anda_ar_v03.calibration import AndaCalibrationConfig, SpatialDevConfig
from anda_ar_v03.motion_filter import MotionEstimate, RealtimeMotionFilter
from anda_ar_v03.tracker_health import HealthReport, TrackerHealthConfig, TrackerHealthMonitor, YawBridge
from anda_ar_v03.pose_buffer import (
    PoseBuffer,
    PoseSample,
    batch_floor_visibility,
    display_camera_transform_gl,
    display_floor_near_bound_along_track,
    gl_pose_to_ros,
    head_forward_xy_from_quat,
    project_world_points_to_display,
    quad_visible_in_display,
    quad_visible_in_rgb,
    ros_point_to_gl,
    ros_quat_to_ypr_deg,
)


def _normalize_2d(v: np.ndarray) -> np.ndarray:
    arr = np.asarray(v, dtype=np.float64).reshape(2)
    n = float(np.linalg.norm(arr))
    if not math.isfinite(n) or n < 1e-9:
        return np.array([1.0, 0.0], dtype=np.float64)
    return arr / n


def _signed_angle_deg(a: np.ndarray, b: np.ndarray) -> float:
    ua = _normalize_2d(a)
    ub = _normalize_2d(b)
    cross = float(ua[0] * ub[1] - ua[1] * ub[0])
    dot = float(np.clip(ua[0] * ub[0] + ua[1] * ub[1], -1.0, 1.0))
    return math.degrees(math.atan2(cross, dot))


def _point_to_segment_2d_dist(p: np.ndarray, a: np.ndarray, b: np.ndarray) -> float:
    ab = b - a
    denom = float(np.dot(ab, ab))
    if denom < 1e-12:
        return float(np.linalg.norm(p - a))
    t = float(np.clip(np.dot(p - a, ab) / denom, 0.0, 1.0))
    proj = a + t * ab
    return float(np.linalg.norm(p - proj))


_SEGMENT_INTERSECTION_EPS = 1e-9


def _segments_intersect_2d(a0: np.ndarray, a1: np.ndarray, b0: np.ndarray, b1: np.ndarray) -> bool:
    def ccw(p1: np.ndarray, p2: np.ndarray, p3: np.ndarray) -> float:
        return float((p2[0] - p1[0]) * (p3[1] - p1[1]) - (p2[1] - p1[1]) * (p3[0] - p1[0]))

    d1 = ccw(a0, a1, b0)
    d2 = ccw(a0, a1, b1)
    d3 = ccw(b0, b1, a0)
    d4 = ccw(b0, b1, a1)
    if ((d1 > 0.0 and d2 < 0.0) or (d1 < 0.0 and d2 > 0.0)) and (
        (d3 > 0.0 and d4 < 0.0) or (d3 < 0.0 and d4 > 0.0)
    ):
        return True
    eps = _SEGMENT_INTERSECTION_EPS
    if abs(d1) <= eps and _point_to_segment_2d_dist(b0, a0, a1) <= eps:
        return True
    if abs(d2) <= eps and _point_to_segment_2d_dist(b1, a0, a1) <= eps:
        return True
    if abs(d3) <= eps and _point_to_segment_2d_dist(a0, b0, b1) <= eps:
        return True
    if abs(d4) <= eps and _point_to_segment_2d_dist(a1, b0, b1) <= eps:
        return True
    return False


def segment_2d_distance(a0: np.ndarray, a1: np.ndarray, b0: np.ndarray, b1: np.ndarray) -> float:
    """Distancia euclidiana mínima en el plano XY entre dos segmentos 2D (0.0 si se cruzan)."""
    if _segments_intersect_2d(a0, a1, b0, b1):
        return 0.0
    return min(
        _point_to_segment_2d_dist(a0, b0, b1),
        _point_to_segment_2d_dist(a1, b0, b1),
        _point_to_segment_2d_dist(b0, a0, a1),
        _point_to_segment_2d_dist(b1, a0, a1),
    )


def _segment_bounds(a: np.ndarray, b: np.ndarray) -> Tuple[float, float, float, float]:
    ax, ay = map(float, a)
    bx, by = map(float, b)
    return min(ax, bx), max(ax, bx), min(ay, by), max(ay, by)


@dataclass
class SpatialLine:
    """Línea transversal fija en coordenadas métricas del plano Z = z_floor_m."""

    line_id: int
    track_id: int
    row_index: int
    center_xy: np.ndarray
    tangent_xy: np.ndarray
    normal_xy: np.ndarray
    length_m: float
    thickness_m: float
    z_floor_m: float
    created_s: float
    opacity: float = 1.0
    dist_along_track_m: float = 0.0
    in_glasses_fov: bool = False
    in_rgb_fov: bool = False
    local_opacity: float = 1.0
    is_retiring: bool = False
    spawn_delay_s: float = 0.0
    retire_duration_s: float = 0.65

    def endpoints_xy(self) -> Tuple[np.ndarray, np.ndarray]:
        half_l = 0.5 * self.length_m
        return (
            self.center_xy - half_l * self.tangent_xy,
            self.center_xy + half_l * self.tangent_xy,
        )

    def corners_xy(self) -> np.ndarray:
        """Devuelve las 4 esquinas (4, 2) en orden perimetral sobre el plano del suelo."""
        half_l = 0.5 * self.length_m
        half_t = 0.5 * self.thickness_m
        p_left = self.center_xy - half_l * self.tangent_xy
        p_right = self.center_xy + half_l * self.tangent_xy
        t_vec = half_t * self.normal_xy
        return np.array(
            [
                p_left - t_vec,
                p_right - t_vec,
                p_right + t_vec,
                p_left + t_vec,
            ],
            dtype=np.float64,
        )

    def corners_world(self) -> np.ndarray:
        """Devuelve las 4 esquinas (4, 3) en mundo ROS REP-103."""
        c_xy = self.corners_xy()
        return np.column_stack([c_xy, np.full(4, float(self.z_floor_m), dtype=np.float64)])

    def to_gl_quad(self, corners_xy: Optional[np.ndarray] = None) -> List[float]:
        """Serializa el quad en coordenadas Carina OpenGL (13 floats: 4 vértices + opacidad)."""
        flat: List[float] = []
        z_fl = float(self.z_floor_m)
        for xy in (self.corners_xy() if corners_xy is None else corners_xy):
            gx, gy, gz = ros_point_to_gl((float(xy[0]), float(xy[1]), z_fl))
            flat.extend([round(gx, 4), round(gy, 4), round(gz, 4)])
        flat.append(round(float(self.opacity), 3))
        return flat


@dataclass
class SpatialTrack:
    """Sistema local de fila longitudinal fijo en el plano del suelo."""

    track_id: int
    origin_xy: np.ndarray
    heading_xy: np.ndarray
    tangent_xy: np.ndarray  # vector derecho (+hy, -hx) en ROS XY
    phase_offset_m: float = 0.0
    lane_u_m: float = 0.0  # centro lateral de las filas (solo con recentrado)
    lane_user_u_m: Optional[float] = None  # lateral de la persona sin el balanceo del paso
    lane_moving: bool = False
    lines_by_row: Dict[int, SpatialLine] = field(default_factory=dict)

    @classmethod
    def create(
        cls,
        track_id: int,
        origin_xy: np.ndarray,
        heading_xy: np.ndarray,
        phase_offset_m: float = 0.0,
    ) -> "SpatialTrack":
        h = _normalize_2d(heading_xy)
        t = np.array([h[1], -h[0]], dtype=np.float64)
        return cls(
            track_id=int(track_id),
            origin_xy=np.asarray(origin_xy, dtype=np.float64).reshape(2).copy(),
            heading_xy=h,
            tangent_xy=t,
            phase_offset_m=float(phase_offset_m),
        )

    def world_to_local(self, xy: np.ndarray) -> Tuple[float, float]:
        rel = np.asarray(xy, dtype=np.float64).reshape(2) - self.origin_xy
        return float(np.dot(rel, self.heading_xy)), float(np.dot(rel, self.tangent_xy))

    def local_to_world(self, s_m: float, u_m: float) -> np.ndarray:
        return self.origin_xy + float(s_m) * self.heading_xy + float(u_m) * self.tangent_xy


class SpatialHeadingTracker:
    """Separa orientación instantánea de cabeza frente a dirección real de desplazamiento."""

    def __init__(self, cfg: SpatialDevConfig) -> None:
        self.cfg = cfg
        self._history: Deque[Tuple[float, np.ndarray]] = deque()
        self.head_fwd_xy: np.ndarray = np.array([1.0, 0.0], dtype=np.float64)
        self.move_dir_xy: Optional[np.ndarray] = None
        self.is_moving: bool = False
        self.speed_mps: float = 0.0
        self.head_vs_move_deg: Optional[float] = None
        self.head_vs_track_deg: float = 0.0
        self._turn_accum_disp_m: float = 0.0
        self._prev_pos_xy: Optional[np.ndarray] = None
        self._turn_sign: int = 0
        self._head_hist: Deque[Tuple[float, float, float]] = deque()
        self._head_avg_xy: np.ndarray = self.head_fwd_xy
        self._pending: Optional[Tuple[np.ndarray, np.ndarray, float]] = None  # (rumbo, posición, instante)
        self._dev: Dict[str, list] = {"fine": [0.0, 0, None], "fast": [0.0, 0, None]}
        self.last_realign_info: str = ""
        self._turn: List[float] = [0.0, 0.0, 0.0]  # evidencia acumulada (s): cuerpo girado, cabeza + avance, cabeza asentada
        self._settle: Optional[Tuple[float, bool]] = None  # ajuste pendiente: (instante de la reorientación, fue por giro)
        self._turn_prev_s: Optional[float] = None
        self._turn_head: Optional[np.ndarray] = None
        self._turn_rate = 0.0
        self._turn_last_s: float = -10.0
        self._turn_path_dev: Optional[float] = None  # avance de los últimos turn_path_window_s respecto a la pista
        self._turn_seen: Tuple[float, float] = (-10.0, 0.0)  # última vez que la cabeza giraba: (instante, signo)
        self._wait: Optional[Tuple[float, float]] = None  # realineación de marcha retenida: (desde, última vez)
        self._anticipate_anchor_xy: Optional[np.ndarray] = None
        self._anticipate_last_t_s: Optional[float] = None
        self._anticipate_hold_s: float = 0.0
        self._last_anticipate_s: float = -10.0
        self.anticipate_progress: float = 0.0
        self.last_realign_reason: str = "MOVE"
        self._short_yaw_hist: Deque[Tuple[float, float]] = deque()
        self._short_last_raw_yaw: Optional[float] = None
        self._short_unwrapped_yaw: float = 0.0

    def reset(self, initial_head_xy: Optional[np.ndarray] = None) -> None:
        self._history.clear()
        self.head_fwd_xy = _normalize_2d(initial_head_xy) if initial_head_xy is not None else np.array([1.0, 0.0])
        self.move_dir_xy = None
        self.is_moving = False
        self.speed_mps = 0.0
        self.head_vs_move_deg = None
        self.head_vs_track_deg = 0.0
        self._turn_accum_disp_m = 0.0
        self._prev_pos_xy = None
        self._turn_sign = 0
        self._reset_cycle_dev()
        self._head_hist.clear()
        self._head_avg_xy = self.head_fwd_xy
        self._pending = None
        self._turn = [0.0, 0.0, 0.0]
        self._settle = None
        self._turn_prev_s = None
        self._turn_head = None
        self._turn_rate = 0.0
        self._turn_last_s = -10.0
        self._turn_path_dev = None
        self._turn_seen = (-10.0, 0.0)
        self._wait = None
        self._anticipate_anchor_xy = None
        self._anticipate_last_t_s = None
        self._anticipate_hold_s = 0.0
        self.anticipate_progress = 0.0
        self.last_realign_reason = "MOVE"
        self._short_yaw_hist.clear()
        self._short_last_raw_yaw = None
        self._short_unwrapped_yaw = 0.0

    def _gaze_hold_s(self) -> float:
        hold = max(0.15, float(self.cfg.gaze_anticipate_hold_s))
        small = abs(self.head_vs_track_deg) < float(self.cfg.gaze_small_turn_deg)
        return max(hold, float(self.cfg.gaze_small_hold_s)) if small else hold

    def _check_pending(self, xy: np.ndarray, track_heading_xy: np.ndarray, now_s: float) -> Optional[np.ndarray]:
        """Giro de cabeza sostenido en parado: se confirma con el primer avance hacia ese lado o se olvida."""
        if self._pending is None:
            return None
        new_dir, p0, t0 = self._pending
        step = xy - p0
        dist = float(np.linalg.norm(step))
        if not 0.0 <= now_s - t0 <= 6.0 or abs(_signed_angle_deg(track_heading_xy, new_dir)) < 15.0:
            self._pending = None
        elif dist >= float(self.cfg.gaze_pending_step_m):
            off = abs(_signed_angle_deg(new_dir, step))
            if off <= float(self.cfg.gaze_pending_cone_deg) and off < abs(_signed_angle_deg(track_heading_xy, step)):
                self._pending = None
                self._reset_cycle_dev()
                self._reset_anticipation()
                self.last_realign_reason = "MOVE"
                self.last_realign_info = f"pendiente e={_signed_angle_deg(track_heading_xy, new_dir):+.0f}deg d={dist:.2f}m"
                return new_dir.copy()
            if dist >= 2.5 * float(self.cfg.gaze_pending_step_m):
                self._pending = (new_dir, xy, t0)  # aún recto: puede girar unos pasos más adelante
        return None

    def _check_fast_turn(self, xy: np.ndarray, track_heading_xy: np.ndarray, now_s: float, omega: float) -> Optional[np.ndarray]:
        """Giro del cuerpo sin esperar a la pausa ni a una zancada entera. Un vistazo no lo dispara: o la cabeza está más
        lejos de lo que llega el cuello, o la persona ya avanza hacia donde mira."""
        cfg = self.cfg
        dt = 0.0 if self._turn_prev_s is None else max(0.0, min(0.2, now_s - self._turn_prev_s))
        self._turn_prev_s = now_s
        dev = self.head_vs_track_deg
        if self._turn_head is None or dt <= 0.0 or dt >= 0.2:
            self._turn_rate = 0.0
        else:   # velocidad de la cabeza con signo (°/s), suavizada ~0,1 s
            self._turn_rate += min(1.0, dt / 0.1) * (_signed_angle_deg(self._turn_head, self.head_fwd_xy) / dt - self._turn_rate)
        self._turn_head = self.head_fwd_xy.copy()
        old = next((p for t, p in reversed(self._history) if now_s - t >= float(cfg.turn_path_window_s)), None)
        path_dev: Optional[float] = None
        if old is not None and float(np.linalg.norm(xy - old)) >= float(cfg.turn_path_min_m):
            path_dev = _signed_angle_deg(track_heading_xy, xy - old)
        self._turn_path_dev = path_dev
        if abs(self._turn_rate) >= float(cfg.turn_wait_rate_dps):
            self._turn_seen = (now_s, math.copysign(1.0, self._turn_rate))
        cooled = now_s - self._turn_last_s >= float(cfg.turn_cooldown_s)
        body = cooled and abs(dev) >= float(cfg.turn_body_deg) and omega <= float(cfg.turn_body_max_omega_rads)
        path = (
            cooled
            and path_dev is not None
            and abs(dev) >= float(cfg.turn_head_deg)
            and omega <= float(cfg.turn_path_max_omega_rads)
            and path_dev * dev > 0.0
            and abs(path_dev) >= float(cfg.turn_path_ratio) * abs(dev)
        )
        if self._settle is not None and not 0.0 <= now_s - self._settle[0] <= float(cfg.turn_settle_s):
            self._settle = None
        settled = (
            self._settle is not None
            and omega <= float(cfg.turn_settle_omega_rads)
            and float(cfg.turn_settle_min_deg) <= abs(dev) <= float(cfg.turn_settle_max_deg)
            and (
                abs((path_dev - dev + 180.0) % 360.0 - 180.0) <= float(cfg.turn_settle_agree_deg)
                if path_dev is not None
                else self._settle[1]
            )
        )
        for i, ok in enumerate((body, path, settled)):
            self._turn[i] = self._turn[i] + dt if ok else max(0.0, self._turn[i] - 2.0 * dt)
        if body and self._turn[0] >= float(cfg.turn_body_hold_s):
            hit = "cuerpo"
        elif path and self._turn[1] >= float(cfg.turn_path_hold_s):
            hit = "avance"
        elif settled and self._turn[2] >= float(cfg.turn_settle_hold_s):
            hit = "ajuste"
        else:
            return None
        self._turn = [0.0, 0.0, 0.0]
        self._settle = None if hit == "ajuste" else (now_s, True)
        self._turn_last_s = now_s
        self._pending = None
        self._reset_cycle_dev()
        self._reset_anticipation()
        self.last_realign_reason = "TURN"
        self.last_realign_info = f"giro {hit} cabeza={dev:+.0f}deg" + (f" avance={path_dev:+.0f}deg" if path_dev is not None else "")
        lead = 0.0
        if hit != "ajuste" and self._turn_rate * dev > 0.0:
            cap = float(cfg.turn_lead_max_deg)
            lead = float(np.clip(self._turn_rate * float(cfg.turn_lead_s), -cap, cap))
        if lead == 0.0:
            return self.head_fwd_xy.copy()
        self.last_realign_info += f" adelanto={lead:+.0f}deg"
        c, s = math.cos(math.radians(lead)), math.sin(math.radians(lead))
        x, y = self.head_fwd_xy
        return np.array([c * x - s * y, s * x + c * y])

    def _wait_turn(self, new_dir: np.ndarray, track_heading_xy: np.ndarray, now_s: float) -> Optional[np.ndarray]:
        """Realineación de marcha en pleno giro. Su rumbo es la media de toda una zancada: a medio giro queda en diagonal.
        Se retiene mientras la cabeza siga girando hacia ese lado (tope turn_wait_max_s) y, si el avance reciente lo
        respalda, se apunta a la cabeza. None = esperar."""
        cfg = self.cfg
        diff = _signed_angle_deg(track_heading_xy, new_dir)
        dev = self.head_vs_track_deg
        sgn = 1.0 if diff >= 0.0 else -1.0
        if self._wait is not None and not 0.0 <= now_s - self._wait[1] <= 0.5:
            self._wait = None
        turning = self._turn_rate * sgn >= float(cfg.turn_wait_rate_dps)
        since = now_s if self._wait is None else self._wait[0]
        if turning and now_s - since < float(cfg.turn_wait_max_s):
            self._wait = (since, now_s)
            return None
        self._wait = None
        recent = now_s - self._turn_seen[0] <= float(cfg.turn_wait_recent_s) and self._turn_seen[1] == sgn
        path = self._turn_path_dev
        if not (
            recent
            and dev * sgn > diff * sgn + float(cfg.turn_settle_min_deg)
            and path is not None
            and path * sgn >= float(cfg.turn_path_ratio) * dev * sgn
        ):
            return new_dir
        self._settle = (now_s, True)
        self._turn_last_s = now_s
        self.last_realign_reason = "TURN"
        lead = float(np.clip(self._turn_rate * float(cfg.turn_lead_s), -float(cfg.turn_lead_max_deg), float(cfg.turn_lead_max_deg))) if turning else 0.0
        c, s = math.cos(math.radians(lead)), math.sin(math.radians(lead))
        x, y = self.head_fwd_xy
        return np.array([c * x - s * y, s * x + c * y])

    def note_realigned(self, now_s: float) -> None:
        """La pista giró por otra vía (marcha o mirada): también admite un ajuste cuando la cabeza se asiente."""
        if self.last_realign_reason != "TURN":
            self._settle = (now_s, False)
            self._turn[2] = 0.0

    def _reset_anticipation(self) -> None:
        self._anticipate_anchor_xy = None
        self._anticipate_last_t_s = None
        self._anticipate_hold_s = 0.0
        self.anticipate_progress = 0.0

    def _check_move_realign(
        self,
        move_dir: np.ndarray,
        step_dist: float,
        track_heading_xy: np.ndarray,
    ) -> Optional[np.ndarray]:
        if self.cfg.heading_mode not in ("move_aligned", "hybrid_preview"):
            self._turn_accum_disp_m = 0.0
            self._turn_sign = 0
            return None
        diff_track = _signed_angle_deg(track_heading_xy, move_dir)
        if abs(diff_track) >= self.cfg.turn_realign_deg:
            sgn = 1 if diff_track >= 0.0 else -1
            if sgn != self._turn_sign:
                self._turn_sign = sgn
                self._turn_accum_disp_m = 0.0
            self._turn_accum_disp_m += step_dist
            req_disp = (
                min(self.cfg.turn_realign_disp_m, 0.10)
                if abs(diff_track) >= 50.0
                else self.cfg.turn_realign_disp_m
            )
            if self._turn_accum_disp_m >= req_disp:
                self._turn_accum_disp_m = 0.0
                self._turn_sign = 0
                self.last_realign_reason = "MOVE"
                self.last_realign_info = ""
                return move_dir.copy()
        else:
            self._turn_accum_disp_m = 0.0
            self._turn_sign = 0
        return None

    def _reset_cycle_dev(self) -> None:
        self._dev = {"fine": [0.0, 0, None], "fast": [0.0, 0, None]}

    def _head_mean(self, now_s: float) -> np.ndarray:
        """Dirección media de la cabeza en la ventana: un vistazo corto pesa poco."""
        h = self._head_hist
        h.append((now_s, float(self.head_fwd_xy[0]), float(self.head_fwd_xy[1])))
        while h[0][0] < now_s - float(self.cfg.heading_head_window_s) or h[0][0] > now_s:
            h.popleft()
        x, y = sum(v[1] for v in h), sum(v[2] for v in h)
        return _normalize_2d(np.array([x, y])) if math.hypot(x, y) > 0.2 * len(h) else self.head_fwd_xy

    def _scale_check(
        self,
        key: str,
        move_dir: Optional[np.ndarray],
        sigma: Optional[float],
        track_heading_xy: np.ndarray,
        now_s: float,
        window_s: float,
    ) -> Optional[Tuple[np.ndarray, str]]:
        """Evidencia temporal de desviación sostenida para una escala (fina = ciclo completo, rápida = media zancada)."""
        st = self._dev[key]
        dt = 0.0 if st[2] is None else max(0.0, min(0.2, now_s - st[2]))
        st[2] = now_s
        if sigma is None or move_dir is None:
            st[0] = max(0.0, st[0] - 2.0 * dt)
            return None
        diff = _signed_angle_deg(track_heading_xy, move_dir)
        head_agrees = abs(_signed_angle_deg(self.head_fwd_xy, move_dir)) <= float(self.cfg.heading_head_agree_deg)
        if key == "fine":
            base = float(self.cfg.heading_fine_min_dev_deg)
            k_sig = float(self.cfg.heading_sigma_k)
        else:
            base = float(self.cfg.turn_realign_deg)
            k_sig = float(self.cfg.heading_fast_sigma_k)
        assist = float(self.cfg.heading_head_assist_dev_deg)
        if head_agrees and 0.0 < assist < base:
            base = assist  # la cabeza respalda el nuevo rumbo: umbral base menor (nunca obligatoria)
        thr = max(base, k_sig * float(sigma))
        support = bool(self.cfg.heading_head_support)
        head_dev = _signed_angle_deg(track_heading_xy, self._head_avg_xy) if support else 0.0
        head_vs_new = abs(_signed_angle_deg(self._head_avg_xy, move_dir)) if support else 0.0
        joint = float(self.cfg.heading_head_joint_dev_deg)
        if support and joint > 0.0 and head_dev * diff > 0.0 and abs(head_dev) >= joint:
            thr = max(joint, 0.5 * thr)  # marcha y cabeza se desvían hacia el mismo lado
        if abs(diff) >= thr:
            sgn = 1 if diff >= 0.0 else -1
            if sgn != st[1]:
                st[1] = sgn
                st[0] = 0.0
            st[0] += dt
            req = float(self.cfg.heading_confirm_s)
            if abs(diff) >= max(2.0 * base, 2.0 * thr):
                req *= 0.5
            if head_agrees:
                req *= 0.7
            if support and head_vs_new > abs(head_dev) and abs(diff) <= float(self.cfg.heading_head_doubt_max_deg):
                req = max(req, float(self.cfg.heading_head_doubt_s))  # el rumbo nuevo se aleja de la cabeza
            if st[0] >= req:
                info = f"e={diff:+.0f}deg sig={sigma:.1f}deg thr={thr:.0f}deg win={window_s:.2f}s sc={key}"
                return move_dir.copy(), info
        else:
            st[0] = max(0.0, st[0] - 2.0 * dt)
            if st[0] <= 1e-6:
                st[1] = 0
        return None

    def _check_cycle_realign(
        self,
        motion: MotionEstimate,
        track_heading_xy: np.ndarray,
        now_s: float,
    ) -> Optional[np.ndarray]:
        """Realineación por rumbo de ciclo completo; umbral e histéresis dependen de la incertidumbre (velocidad).

        No exige un desplazamiento mínimo fijo: a velocidad baja la incertidumbre angular sube y con ella el
        umbral; a velocidad normal basta el umbral base. Una segunda escala (media zancada) solo dispara con
        desviaciones grandes frente a su propia incertidumbre (giros amplios), acortando la respuesta.
        La orientación de la cabeza solo acorta la confirmación cuando coincide con el nuevo rumbo; nunca es
        condición necesaria.
        """
        slow = float(motion.v_comp_mps) < float(self.cfg.heading_min_speed_mps)
        fast_sigma = motion.heading_fast_sigma_deg
        if fast_sigma is not None and float(fast_sigma) > float(self.cfg.heading_fast_max_sigma_deg):
            fast_sigma = None  # media zancada demasiado incierta: sin evidencia (A/B: 32.1 s, sesion 140707)
        hit = self._scale_check(
            "fine",
            None if slow else motion.move_dir_xy,
            None if slow else motion.heading_sigma_deg,
            track_heading_xy,
            now_s,
            motion.heading_window_s or 0.0,
        )
        fast_hit = self._scale_check(
            "fast",
            None if (slow or fast_sigma is None) else motion.heading_fast_dir_xy,
            None if (slow or fast_sigma is None) else fast_sigma,
            track_heading_xy,
            now_s,
            0.0,
        )
        if hit is None:
            hit = fast_hit
        if hit is None:
            return None
        new_dir: Optional[np.ndarray] = hit[0]
        self.last_realign_reason = "MOVE"
        if self.cfg.turn_fast_enabled and float(self.cfg.turn_wait_max_s) > 0.0:
            new_dir = self._wait_turn(hit[0], track_heading_xy, now_s)
            if new_dir is None:
                return None  # conserva la evidencia: se aplica en cuanto la cabeza frene
        self._reset_cycle_dev()
        self.last_realign_info = hit[1] + (f" a la cabeza={self.head_vs_track_deg:+.0f}deg" if self.last_realign_reason == "TURN" else "")
        return new_dir

    def update(
        self,
        pos_xy: np.ndarray,
        quat_ros_xyzw: np.ndarray,
        track_heading_xy: np.ndarray,
        now_s: float,
        motion: Optional[MotionEstimate] = None,
        pitch_deg: Optional[float] = None,
    ) -> Optional[np.ndarray]:
        """Actualiza cabeza y movimiento; devuelve nuevo rumbo de pista si hay giro sostenido o anticipación."""
        self.head_fwd_xy = head_forward_xy_from_quat(quat_ros_xyzw)
        self.head_vs_track_deg = _signed_angle_deg(track_heading_xy, self.head_fwd_xy)
        if self.cfg.heading_head_support:
            self._head_avg_xy = self._head_mean(float(now_s))
        raw_yaw_rad = math.atan2(float(self.head_fwd_xy[1]), float(self.head_fwd_xy[0]))

        xy = np.asarray(pos_xy, dtype=np.float64).reshape(2).copy()
        t_now = float(now_s)
        if self._history and (t_now < self._history[-1][0] or (t_now - self._history[-1][0]) > 1.2):
            self._history.clear()
            self._short_yaw_hist.clear()
            self._short_last_raw_yaw = None
            self._short_unwrapped_yaw = 0.0
            self._prev_pos_xy = None
            self._turn_accum_disp_m = 0.0
            self._reset_anticipation()
        if not self._history or t_now > self._history[-1][0]:
            self._history.append((t_now, xy))

        if self._short_last_raw_yaw is None:
            self._short_unwrapped_yaw = raw_yaw_rad
        else:
            dyaw = raw_yaw_rad - self._short_last_raw_yaw
            while dyaw > math.pi:
                dyaw -= 2.0 * math.pi
            while dyaw < -math.pi:
                dyaw += 2.0 * math.pi
            self._short_unwrapped_yaw += dyaw
        self._short_last_raw_yaw = raw_yaw_rad
        if not self._short_yaw_hist or t_now > self._short_yaw_hist[-1][0]:
            self._short_yaw_hist.append((t_now, self._short_unwrapped_yaw))
        while len(self._short_yaw_hist) > 1 and (t_now - self._short_yaw_hist[0][0]) > 0.18:
            self._short_yaw_hist.popleft()
        omega_short = None
        if len(self._short_yaw_hist) >= 2:
            dt_short = t_now - self._short_yaw_hist[0][0]
            if dt_short >= 0.08:
                omega_short = abs(self._short_unwrapped_yaw - self._short_yaw_hist[0][1]) / dt_short

        win_s = max(0.35, float(self.cfg.move_window_s))
        keep_s = max(1.0, win_s)
        while len(self._history) > 1 and (t_now - self._history[0][0]) > keep_s:
            self._history.popleft()

        step_dist = 0.0
        if self._prev_pos_xy is not None:
            step_dist = float(np.linalg.norm(xy - self._prev_pos_xy))
        self._prev_pos_xy = xy

        if motion is not None:
            self.is_moving = bool(motion.is_walking)
            self.speed_mps = float(motion.v_comp_mps)
            self.move_dir_xy = motion.move_dir_xy
            self.head_vs_move_deg = (
                _signed_angle_deg(self.move_dir_xy, self.head_fwd_xy)
                if self.move_dir_xy is not None
                else None
            )

            if motion.is_handling:
                self._turn_accum_disp_m = 0.0
                self._turn_sign = 0
                self._reset_cycle_dev()
                self._reset_anticipation()
                return None

            if self.cfg.turn_fast_enabled and self.cfg.heading_mode in ("move_aligned", "hybrid_preview"):
                turned = self._check_fast_turn(
                    xy, track_heading_xy, t_now, omega_short if omega_short is not None else float(motion.omega_yaw_rads)
                )
                if turned is not None:
                    return turned

            confirmed = self._check_pending(xy, track_heading_xy, t_now)
            if confirmed is not None:
                return confirmed

            if (
                motion.is_walking
                and self.cfg.heading_estimator == "gait_cycle"
                and self.cfg.heading_mode in ("move_aligned", "hybrid_preview")
            ):
                self._reset_anticipation()
                return self._check_cycle_realign(motion, track_heading_xy, t_now)

            if motion.is_walking and motion.move_dir_xy is not None:
                self._reset_anticipation()
                return self._check_move_realign(motion.move_dir_xy, step_dist, track_heading_xy)

            self._turn_accum_disp_m = 0.0
            self._turn_sign = 0
            self._reset_cycle_dev()

            pause_min = float(self.cfg.gaze_anticipate_pause_min_s)
            cone_limit = float(self.cfg.gaze_anticipate_cone_deg)
            max_gyr = float(self.cfg.gaze_anticipate_max_gyr_rms)
            omega_val = (
                omega_short
                if (bool(self.cfg.gaze_anticipate_use_short_omega) and omega_short is not None)
                else float(motion.omega_yaw_rads)
            )
            pitch_ok = (
                (not bool(self.cfg.gaze_anticipate_require_down_gaze))
                or (not bool(self.cfg.down_gaze_enabled))
                or (pitch_deg is None)
                or (float(pitch_deg) >= float(self.cfg.down_gaze_exit_deg))
            )

            # En pausa (modo experimental hybrid_preview): mirada sostenida y quieta anticipa la siguiente dirección
            if (
                self.cfg.heading_mode == "hybrid_preview"
                and motion.pause_duration_s >= pause_min
                and (t_now - self._last_anticipate_s) >= float(self.cfg.gaze_anticipate_cooldown_s)
                and abs(self.head_vs_track_deg) >= float(self.cfg.gaze_anticipate_deg)
                and omega_val <= float(self.cfg.gaze_anticipate_max_omega_rads)
                and motion.gyr_rms <= max_gyr
                and pitch_ok
            ):
                if self._anticipate_anchor_xy is None:
                    self._anticipate_anchor_xy = self.head_fwd_xy.copy()
                    self._anticipate_last_t_s = t_now
                    self._anticipate_hold_s = 0.0
                else:
                    cone = abs(_signed_angle_deg(self._anticipate_anchor_xy, self.head_fwd_xy))
                    if cone <= cone_limit and self._anticipate_last_t_s is not None:
                        dt_hold = max(0.0, min(0.25, t_now - self._anticipate_last_t_s))
                        self._anticipate_hold_s += dt_hold
                    else:
                        self._anticipate_anchor_xy = self.head_fwd_xy.copy()
                        self._anticipate_hold_s = 0.0
                    self._anticipate_last_t_s = t_now

                req_hold = self._gaze_hold_s()
                self.anticipate_progress = min(1.0, self._anticipate_hold_s / req_hold)
                if self._anticipate_hold_s >= req_hold and abs(self.head_vs_track_deg) < float(self.cfg.gaze_body_turn_deg):
                    self._pending = (self.head_fwd_xy.copy(), xy, t_now)
                elif self._anticipate_hold_s >= req_hold:
                    new_dir = self.head_fwd_xy.copy()
                    self._reset_anticipation()
                    self._last_anticipate_s = t_now
                    self.last_realign_reason = "GAZE"
                    return new_dir
            else:
                decay_rate = float(self.cfg.gaze_anticipate_soft_decay_rate)
                if (
                    decay_rate > 0.0
                    and self._anticipate_anchor_xy is not None
                    and abs(self.head_vs_track_deg) >= float(self.cfg.gaze_anticipate_deg)
                    and pitch_ok
                ):
                    cone = abs(_signed_angle_deg(self._anticipate_anchor_xy, self.head_fwd_xy))
                    if cone <= cone_limit and self._anticipate_last_t_s is not None:
                        dt_decay = max(0.0, min(0.25, t_now - self._anticipate_last_t_s))
                        self._anticipate_hold_s = max(0.0, self._anticipate_hold_s - decay_rate * dt_decay)
                        self._anticipate_last_t_s = t_now
                        req_hold = self._gaze_hold_s()
                        self.anticipate_progress = min(1.0, self._anticipate_hold_s / req_hold)
                        if self._anticipate_hold_s <= 1e-4:
                            self._reset_anticipation()
                    else:
                        self._reset_anticipation()
                else:
                    self._reset_anticipation()
            return None

        # Ruta legacy sin MotionEstimate (compatibilidad con llamadas externas directas)
        best_dir: Optional[np.ndarray] = None
        best_speed = 0.0
        for t_old, p_old in reversed(self._history):
            dt = t_now - t_old
            if dt < 0.08:
                continue
            if dt > win_s:
                break
            disp = xy - p_old
            dist = float(np.linalg.norm(disp))
            spd = dist / dt
            if dist >= self.cfg.move_min_disp_m and spd >= self.cfg.move_min_speed_mps:
                best_dir = disp / dist
                best_speed = spd
                break

        if best_dir is not None:
            self.is_moving = True
            self.speed_mps = best_speed
            self.move_dir_xy = best_dir
            self.head_vs_move_deg = _signed_angle_deg(best_dir, self.head_fwd_xy)
            return self._check_move_realign(best_dir, step_dist, track_heading_xy)

        self.is_moving = False
        self.speed_mps = 0.0
        self.head_vs_move_deg = (
            _signed_angle_deg(self.move_dir_xy, self.head_fwd_xy)
            if self.move_dir_xy is not None
            else None
        )
        self._turn_accum_disp_m = 0.0
        self._turn_sign = 0
        return None


@dataclass(frozen=True)
class SpatialEvent:
    """Evento cronológico de ciclo de vida del núcleo espacial."""

    t_s: float
    kind: str
    detail: str


@dataclass
class SpatialStatus:
    """Estado completo instantáneo del núcleo espacial V0.3.1 / V0.3.2 Preview."""

    state_code: str  # "ACTIVE_VISIBLE" | "ACTIVE_OUT_OF_FOV" | "ACTIVE_GAZE_HIDDEN" | "WAIT_FLOOR_CALIB" | "TRACKING_LOST"
    visibility_reason: str
    floor_calib_state: str  # "UNSET" | "PROVISIONAL" | "CALIBRATED_STANDING" | "CALIBRATED_TOUCH"
    heading_mode: str
    recenter_gen: int
    pose_status: int
    pos_ros: Tuple[float, float, float]
    ypr_deg: Tuple[float, float, float]
    head_yaw_deg: float
    move_heading_deg: Optional[float]
    track_heading_deg: float
    head_vs_move_deg: Optional[float]
    head_vs_track_deg: float
    is_moving: bool
    speed_mps: float
    eye_height_m: float
    z_floor_m: Optional[float]
    current_height_above_floor_m: Optional[float]
    total_distance_m: float
    world_lines: int
    glasses_visible_lines: int
    rgb_visible_lines: int
    show_tile_grid: bool
    quads_gl: List[List[float]]
    grid_lines_gl: List[List[float]]
    lines_snapshot: List[SpatialLine]
    recent_events: List[SpatialEvent]
    motion_state: str = "PAUSE"
    v_comp_mps: float = 0.0
    az_rms: float = 0.0
    gaze_gate_enabled: bool = False
    gaze_down_active: bool = True
    gaze_opacity: float = 1.0
    down_gaze_enter_deg: float = 42.0
    anticipate_progress: float = 0.0
    step_spacing_m: float = 0.50
    line_length_m: float = 0.72
    thickness_cm: float = 3.5
    max_lines: int = 10
    retiring_lines: int = 0
    progressive_transition: bool = False
    near_proximity_enabled: bool = False
    first_visible_dist_m: Optional[float] = None
    first_visible_euclid_m: Optional[float] = None
    first_visible_oled_v_norm: Optional[float] = None
    oled_near_bound_m: Optional[float] = None
    wasted_near_m: Optional[float] = None
    wasted_near_oled_pct: Optional[float] = None
    down_gaze_exit_deg: float = 36.0
    near_min_dist_m: float = 0.12
    start_dist_m: float = 0.25
    effective_motion_hz: float = 0.0
    motion_biquad_fs_hz: float = 60.0
    motion_filter_rate_mode: str = "legacy_60hz"
    estimated_cadence_spm: Optional[float] = None
    heading_estimator: str = "legacy"
    tracker_health: str = "HEALTHY"
    tracker_health_reason: str = ""
    tracker_risk: float = 0.0
    floor_h_target_m: Optional[float] = None
    tracker_guard_on: bool = True


class SpatialFloorCore:
    """Núcleo espacial independiente de IA sobre Carina 6DoF en plano conocido."""

    def __init__(
        self,
        calib: AndaCalibrationConfig,
        auto_calibrate_on_lock: Optional[bool] = None,
        heading_mode: Optional[str] = None,
        show_tile_grid: bool = False,
        batch_projection: bool = False,
        compute_rgb_visibility: bool = True,
        optimize_geometry: bool = False,
    ) -> None:
        self.calib = calib
        self.cfg = calib.spatial_dev
        self.auto_calibrate_on_lock = (
            bool(self.cfg.auto_calibrate_on_lock)
            if auto_calibrate_on_lock is None
            else bool(auto_calibrate_on_lock)
        )
        if heading_mode is not None:
            self.cfg.heading_mode = str(heading_mode)
        self.show_tile_grid = bool(show_tile_grid)
        self.batch_projection = batch_projection or optimize_geometry
        self.optimize_geometry = optimize_geometry
        self.compute_rgb_visibility = bool(compute_rgb_visibility)

        self.pose_buffer = PoseBuffer(max_age_s=2.5, max_samples=360)
        self.motion_filter = RealtimeMotionFilter(
            move_window_s=self.cfg.move_window_s,
            move_min_disp_m=self.cfg.move_min_disp_m,
            move_min_speed_mps=self.cfg.move_min_speed_mps,
            neck_lever_arm_m=self.cfg.neck_lever_arm_m,
            handling_jerk_thresh=self.cfg.handling_jerk_thresh,
            biquad_fs_hz=self.cfg.motion_filter_fs_hz,
            rate_mode=self.cfg.motion_filter_rate_mode,
            heading_estimator=self.cfg.heading_estimator,
            heading_sway_amp_m=self.cfg.heading_sway_amp_m,
            heading_default_stride_s=self.cfg.heading_default_stride_s,
        )
        self.heading_tracker = SpatialHeadingTracker(self.cfg)

        self.eye_height_m: float = float(calib.gait.eye_height_m)
        self.z_floor_m: Optional[float] = None
        self.floor_calib_state: str = "UNSET"
        self.calib_origin_xy: Optional[np.ndarray] = None
        self.recenter_gen: int = 0

        self.track: Optional[SpatialTrack] = None
        self._next_track_id: int = 1
        self._next_line_id: int = 1
        self._retiring_lines: List[SpatialLine] = []
        self._track_transition_s: float = -10.0

        self._latest_pose_wall_s: float = 0.0
        self._last_pose_status: Optional[int] = None
        self._last_vis_state: Optional[bool] = None
        self._last_step_s: Optional[float] = None
        self._last_motion: Optional[MotionEstimate] = None

        self._last_shown: Tuple[int, float] = (-1, -1e9)  # (pista, último instante) con las líneas encendidas
        self._rephase_since: Optional[float] = None  # refase pendiente de que la cabeza termine de bajar
        self._last_pitch: Tuple[float, float] = (-1e9, 0.0)
        self._gaze_down_active: bool = not bool(self.cfg.down_gaze_enabled)
        self._gaze_opacity: float = 0.0 if self.cfg.down_gaze_enabled else 1.0

        self.latest_rgb_bgr: Optional[np.ndarray] = None
        self.latest_rgb_mono_ns: int = 0

        self.trail_xy: Deque[np.ndarray] = deque(maxlen=240)
        self.total_distance_m: float = 0.0
        self._last_trail_xy: Optional[np.ndarray] = None
        self._last_dist_xy: Optional[np.ndarray] = None

        self.events: Deque[SpatialEvent] = deque(maxlen=64)
        self._pending_log_events: Deque[SpatialEvent] = deque(maxlen=256)

        # Salud del tracker y recuperacion (calibracion del usuario conservada)
        self.health = TrackerHealthMonitor(TrackerHealthConfig(enabled=bool(self.cfg.tracker_health_enabled)))
        self.yaw_bridge = YawBridge()
        self._h_target_m: Optional[float] = None  # altura cabeza-suelo calibrada (se conserva tras perdidas)
        self._health_rep: Optional[HealthReport] = None
        self._pending_recovery: Optional[HealthReport] = None
        self._episode_lost: bool = False
        self._episode_logged: bool = False
        self._good_hist: Deque[Tuple[float, np.ndarray, float]] = deque(maxlen=40)
        self._good_last_push_t: float = -1e9
        self._post_recover_until_s: float = -1.0
        self._latest_pose_t_s: float = 0.0
        self.recovery_log: List[Dict[str, object]] = []

    def _log_event(self, now_s: float, kind: str, detail: str) -> None:
        ev = SpatialEvent(t_s=float(now_s), kind=kind, detail=detail)
        self.events.append(ev)
        self._pending_log_events.append(ev)

    def drain_logged_events(self) -> List[SpatialEvent]:
        """Devuelve y limpia los eventos generados desde el último drenaje."""
        items = list(self._pending_log_events)
        self._pending_log_events.clear()
        return items

    def _z_upright(self, pos_ros: np.ndarray, quat_ros_xyzw: np.ndarray) -> float:
        """Altura que tendrían los ojos con la persona erguida mirando al frente (sin compensación: la actual)."""
        z = float(pos_ros[2])
        if not self.cfg.posture_comp_enabled:
            return z
        x, y, zq, w = (float(v) for v in quat_ros_xyzw)
        p = max(-0.5, math.asin(max(-1.0, min(1.0, 2.0 * (w * y - zq * x)))))
        return z + float(self.cfg.posture_f_m) * math.sin(p) + float(self.cfg.posture_u_m) * (1.0 - math.cos(p))

    def upright_offset_m(self) -> Tuple[float, float]:
        """(corrección de postura actual, altura de ojos del suelo); para ``rebase_floor``."""
        s = self.pose_buffer.latest
        return (0.0 if s is None else self._z_upright(s.pos_ros, s.quat_ros_xyzw) - float(s.pos_ros[2])), self._floor_height()

    def rebase_floor(self, before: Tuple[float, float]) -> None:
        """Tras cambiar en marcha postura o escala: mueve la referencia lenta al nuevo criterio sin esperar su filtro."""
        dz, h = (b - a for a, b in zip(before, self.upright_offset_m()))
        if self.z_floor_m is None or (dz == 0.0 and h == 0.0):
            return
        if self._h_target_m is not None:
            self._h_target_m += h
        z_ref = self.health.z_ref
        if z_ref is not None:
            self.health.set_z_ref(float(z_ref) + dz)
        self.z_floor_m += dz - h

    def _floor_height(self) -> float:
        """Altura de ojos erguido en metros del motor."""
        return float(self.eye_height_m) * float(self.cfg.floor_vio_scale)

    def _recent_stable_pos_and_head(self, expected_gen: int) -> Optional[Tuple[np.ndarray, np.ndarray]]:
        latest = self.pose_buffer.latest
        if latest is None:
            return None
        min_ns = latest.mono_ns - 100_000_000  # solo últimos 100 ms para no mezclar posturas previas
        samples = [
            s
            for s in self.pose_buffer._samples
            if s.status == 0 and s.recenter_gen == expected_gen and s.mono_ns >= min_ns
        ]
        if not samples:
            return None
        tail = samples[-5:]
        pos_mean = np.mean([s.pos_ros for s in tail], axis=0)
        head_xy = head_forward_xy_from_quat(tail[-1].quat_ros_xyzw)
        return pos_mean, head_xy

    def _compute_track_phase(self, heading_xy: np.ndarray, margin_frac: Optional[float] = None) -> float:
        spacing = max(0.20, float(self.cfg.step_spacing_m))
        if not bool(self.cfg.near_proximity_enabled):
            return 0.5 * spacing
        d_min = max(0.05, float(self.cfg.near_min_dist_m))
        d_target = d_min
        latest = self.pose_buffer.latest
        if latest is not None and self.z_floor_m is not None:
            d_lo, _ = display_floor_near_bound_along_track(
                latest.pos_ros,
                latest.quat_ros_xyzw,
                float(self.z_floor_m),
                heading_xy,
                self.calib.display_optics,
                height=int(self.cfg.display_height_px),
                bottom_margin_frac=float(self.cfg.near_display_margin_frac if margin_frac is None else margin_frac),
            )
            if d_lo is not None and d_lo <= (float(self.cfg.max_range_m) - spacing):
                d_target = max(d_min, float(d_lo))
        return float(d_target % spacing)

    def _should_rephase(self, now_s: float) -> bool:
        """Solo con todo oculto y si esta pista no se ha visto o lleva un rato sin verse: la persona no puede notar un
        cambio de sitio de líneas que no estaba viendo."""
        if not (self.cfg.gaze_rephase_enabled and self.cfg.near_proximity_enabled) or self._gaze_opacity > 0.01:
            return False
        seen_track, seen_s = self._last_shown
        return (self.track is None or seen_track != self.track.track_id
                or (now_s - seen_s) >= float(self.cfg.gaze_rephase_min_hidden_s))

    def _gaze_still_lowering(self, pitch_deg: float, now_s: float, motion: MotionEstimate) -> bool:
        """Parado y con la cabeza todavía bajando: el borde visible aún no es el definitivo. Andando no se espera."""
        t0, p0 = self._last_pitch
        if motion.v_comp_mps >= 0.35 or not (1e-3 < now_s - t0 < 0.2):
            return False
        return (pitch_deg - p0) / (now_s - t0) > float(self.cfg.gaze_settle_rate_dps)

    def _rephase_track(self, latest: PoseSample, now_s: float, dt_step: Optional[float]) -> List[SpatialLine]:
        """Coloca la primera fila justo sobre el borde inferior visible ahora. No cambia rumbo, origen ni separación."""
        assert self.track is not None
        spacing = max(0.20, float(self.cfg.step_spacing_m))
        s_user, _ = self.track.world_to_local(latest.pos_ros[:2])
        new_phase = float((s_user + self._compute_track_phase(
            self.track.heading_xy, float(self.cfg.gaze_rephase_margin_frac))) % spacing)
        shift = (new_phase - self.track.phase_offset_m + 0.5 * spacing) % spacing - 0.5 * spacing
        self.track.phase_offset_m = new_phase
        self.track.lines_by_row.clear()
        self._retiring_lines.clear()
        self._track_transition_s = -10.0
        self._log_event(now_s, "GRID_REPHASE", f"shift={shift:+.2f}m")
        return self._update_track_rows(latest.pos_ros[:2], now_s, dt_step=dt_step)

    def _reset_track(self, origin_xy: np.ndarray, heading_xy: np.ndarray) -> None:
        phase = self._compute_track_phase(heading_xy)
        self.track = SpatialTrack.create(self._next_track_id, origin_xy, heading_xy, phase_offset_m=phase)
        self._next_track_id += 1
        self._retiring_lines.clear()
        self._track_transition_s = -10.0

    def _transition_track(self, origin_xy: np.ndarray, heading_xy: np.ndarray, now_s: float) -> None:
        """Cambia el rumbo de la pista conservando líneas previas en retirada progresiva sin girarlas."""
        if not self.cfg.progressive_transition or self.track is None:
            self._reset_track(origin_xy, heading_xy)
            return

        phase = self._compute_track_phase(heading_xy)
        new_track = SpatialTrack.create(self._next_track_id, origin_xy, heading_xy, phase_offset_m=phase)
        self._next_track_id += 1

        candidates: List[Tuple[float, SpatialLine]] = []
        behind_thr = float(self.cfg.behind_retire_m)
        near_dur = max(0.08, float(self.cfg.retire_fade_near_s))
        far_dur = max(0.08, float(self.cfg.retire_fade_far_s))

        existing_pool = list(self.track.lines_by_row.values()) + list(self._retiring_lines)
        for ln in existing_pool:
            if ln.local_opacity <= 0.02:
                continue
            s_new, u_new = new_track.world_to_local(ln.center_xy)
            s_self = float(np.dot(ln.center_xy - origin_xy, ln.normal_xy))
            d_user = float(np.linalg.norm(ln.center_xy - origin_xy))

            if s_new < behind_thr or s_self < behind_thr:
                dur = min(0.28, far_dur)
            elif d_user <= 1.80 and abs(u_new) <= 0.70 and s_new >= -0.10:
                dur = near_dur
            elif d_user > 2.50:
                dur = min(far_dur, 0.45)
            else:
                dur = far_dur

            if ln.is_retiring:
                ln.retire_duration_s = min(ln.retire_duration_s, dur)
            else:
                ln.is_retiring = True
                ln.retire_duration_s = dur

            score = (0.0 if (s_new >= behind_thr and s_self >= behind_thr) else 10.0) + d_user - 0.5 * ln.local_opacity
            candidates.append((score, ln))

        candidates.sort(key=lambda item: item[0])
        max_ret = max(0, int(self.cfg.retire_max_lines))
        self._retiring_lines = [item[1] for item in candidates[:max_ret]]
        self.track = new_track
        self._track_transition_s = float(now_s)

    def calibrate_standing(self, now_s: float, eye_height_m: Optional[float] = None) -> bool:
        """Calibra el plano del suelo usando la altura ocular de pie y alinea la pista actual."""
        if eye_height_m is not None:
            self.eye_height_m = float(np.clip(eye_height_m, 0.40, 2.60))
        latest = self.pose_buffer.latest
        if latest is None or latest.status != 0:
            self._log_event(now_s, "CALIB_FAILED", "6DoF no estable")
            return False

        avg = self._recent_stable_pos_and_head(latest.recenter_gen)
        pos_ref, head_xy = avg if avg is not None else (latest.pos_ros, head_forward_xy_from_quat(latest.quat_ros_xyzw))

        z_up = self._z_upright(pos_ref, latest.quat_ros_xyzw)
        self._h_target_m = self._floor_height()
        self.z_floor_m = z_up - self._h_target_m
        self.health.set_z_ref(z_up)
        self.floor_calib_state = "CALIBRATED_STANDING"
        self.calib_origin_xy = pos_ref[:2].copy()
        self.recenter_gen = int(latest.recenter_gen)
        self._reset_track(pos_ref[:2], head_xy)
        self.heading_tracker.reset(head_xy)
        self.motion_filter.reset()
        self.calib.gait.eye_height_m = self.eye_height_m
        self.calib.gait.eye_height_calibrated = True
        self._log_event(
            now_s,
            "FLOOR_CALIBRATED",
            f"standing H={self.eye_height_m:.2f}m z_floor={self.z_floor_m:+.3f}m",
        )
        return True

    def calibrate_floor_touch(self, now_s: float, touch_offset_m: Optional[float] = None) -> bool:
        """Calibra Z del suelo apoyando las gafas directamente sobre el pavimento."""
        latest = self.pose_buffer.latest
        if latest is None or latest.status != 0:
            self._log_event(now_s, "CALIB_FAILED", "6DoF no estable en toque de suelo")
            return False
        offset = float(self.cfg.touch_offset_m if touch_offset_m is None else touch_offset_m)
        avg = self._recent_stable_pos_and_head(latest.recenter_gen)
        pos_ref, head_xy = avg if avg is not None else (latest.pos_ros, head_forward_xy_from_quat(latest.quat_ros_xyzw))

        self.z_floor_m = float(pos_ref[2]) - offset
        self._h_target_m = None  # se fija en el primer paso sano de pie (ver _follow_floor)
        self.floor_calib_state = "CALIBRATED_TOUCH"
        self.calib_origin_xy = pos_ref[:2].copy()
        self.recenter_gen = int(latest.recenter_gen)
        self._reset_track(pos_ref[:2], head_xy)
        self.heading_tracker.reset(head_xy)
        self.motion_filter.reset()
        self.calib.gait.eye_height_calibrated = True
        self._log_event(
            now_s,
            "FLOOR_CALIBRATED_TOUCH",
            f"touch offset={offset:.2f}m z_floor={self.z_floor_m:+.3f}m",
        )
        return True

    def adjust_floor_height(self, delta_eye_height_m: float, now_s: float = 0.0) -> None:
        """Ajusta altura ocular (+ sube ojo / baja plano Z del suelo)."""
        new_h = float(np.clip(self.eye_height_m + float(delta_eye_height_m), 0.40, 2.60))
        delta = new_h - self.eye_height_m
        self.eye_height_m = new_h
        self.calib.gait.eye_height_m = new_h
        if self._h_target_m is not None:
            self._h_target_m += delta
        if self.z_floor_m is not None:
            self.z_floor_m -= delta
            if self.track is not None:
                for line in self.track.lines_by_row.values():
                    line.z_floor_m = float(self.z_floor_m)
            for line in self._retiring_lines:
                line.z_floor_m = float(self.z_floor_m)
        self._log_event(now_s, "HEIGHT_ADJUST", f"H={new_h:.2f}m")

    def toggle_heading_mode(self, now_s: float = 0.0) -> str:
        """Alterna entre rumbo alineado al movimiento y rumbo bloqueado en la pista."""
        self.cfg.heading_mode = "locked" if self.cfg.heading_mode == "move_aligned" else "move_aligned"
        self._log_event(now_s, "HEADING_MODE", self.cfg.heading_mode)
        return self.cfg.heading_mode

    def cycle_heading_mode(self, now_s: float = 0.0) -> str:
        """Rota entre move_aligned (Estable) -> hybrid_preview (Experimental) -> locked (Bloqueado)."""
        order = ("move_aligned", "hybrid_preview", "locked")
        cur = self.cfg.heading_mode if self.cfg.heading_mode in order else "move_aligned"
        nxt = order[(order.index(cur) + 1) % len(order)]
        self.cfg.heading_mode = nxt
        self.heading_tracker._reset_anticipation()
        self._log_event(now_s, "HEADING_MODE", nxt)
        return nxt

    def toggle_tracker_health(self, now_s: float = 0.0) -> bool:
        """Activa/desactiva la guarda de salud del tracker (para comparar en campo)."""
        on = not bool(self.cfg.tracker_health_enabled)
        self.cfg.tracker_health_enabled = on
        self.health.cfg.enabled = on
        self.health.reset()
        self._health_rep = None
        self._pending_recovery = None
        self._episode_lost = False
        self._episode_logged = False
        self._log_event(now_s, "TRACKER_HEALTH_GUARD", "ON" if on else "OFF")
        return on

    def set_heading_estimator(self, name: str, now_s: float = 0.0) -> str:
        """Cambia en caliente el estimador de rumbo (legacy | gait_cycle), independiente del modo de rumbo.

        No altera la logica de ninguno de los dos; solo reinicia el estado interno del estimador entrante para
        que no use historial acumulado mientras estaba inactivo. Las lineas ya ancladas al mundo no se tocan.
        """
        nxt = "gait_cycle" if str(name).strip().lower() == "gait_cycle" else "legacy"
        if nxt == self.cfg.heading_estimator and nxt == self.motion_filter.heading_estimator_mode:
            return nxt
        self.cfg.heading_estimator = nxt
        self.motion_filter.set_heading_estimator(nxt)
        self.heading_tracker._reset_cycle_dev()
        self._log_event(now_s, "HEADING_ESTIMATOR", nxt)
        return nxt

    def toggle_heading_estimator(self, now_s: float = 0.0) -> str:
        return self.set_heading_estimator("legacy" if self.cfg.heading_estimator == "gait_cycle" else "gait_cycle", now_s)

    def toggle_stable_hybrid(self, now_s: float = 0.0) -> str:
        """Alterna directamente entre modo Estable (move_aligned) e Híbrido (hybrid_preview)."""
        nxt = "move_aligned" if self.cfg.heading_mode == "hybrid_preview" else "hybrid_preview"
        self.cfg.heading_mode = nxt
        self.heading_tracker._reset_anticipation()
        self._log_event(now_s, "HEADING_MODE", nxt)
        return nxt

    def toggle_tile_grid(self, now_s: float = 0.0) -> bool:
        self.show_tile_grid = not self.show_tile_grid
        self._log_event(now_s, "TILE_GRID", "ON" if self.show_tile_grid else "OFF")
        return self.show_tile_grid

    def toggle_down_gaze(self, now_s: float = 0.0) -> bool:
        self.cfg.down_gaze_enabled = not bool(self.cfg.down_gaze_enabled)
        if not self.cfg.down_gaze_enabled:
            self._gaze_down_active = True
            self._gaze_opacity = 1.0
        else:
            self._gaze_down_active = False
            self._gaze_opacity = 0.0
        self._log_event(now_s, "DOWN_GAZE_GATE", "ON" if self.cfg.down_gaze_enabled else "OFF")
        return self.cfg.down_gaze_enabled

    def toggle_near_proximity(self, now_s: float = 0.0) -> bool:
        self.cfg.near_proximity_enabled = not bool(self.cfg.near_proximity_enabled)
        if self.track is not None:
            self.track.phase_offset_m = self._compute_track_phase(self.track.heading_xy)
            self.track.lines_by_row.clear()
        self._retiring_lines.clear()
        self._log_event(now_s, "NEAR_PROXIMITY", "ON" if self.cfg.near_proximity_enabled else "OFF")
        return bool(self.cfg.near_proximity_enabled)

    def set_min_dist_m(self, new_m: float, now_s: float = 0.0) -> float:
        if bool(self.cfg.near_proximity_enabled):
            val = round(float(np.clip(new_m, 0.06, 1.00)), 3)
            self.cfg.near_min_dist_m = val
        else:
            val = round(float(np.clip(new_m, 0.06, 1.20)), 3)
            self.cfg.start_dist_m = val
        if self.track is not None:
            self.track.phase_offset_m = self._compute_track_phase(self.track.heading_xy)
            self.track.lines_by_row.clear()
        self._retiring_lines.clear()
        self._log_event(now_s, "PARAM_MIN_DIST", f"{val:.2f}m")
        return val

    def toggle_motion_filter_mode(self, now_s: float = 0.0) -> str:
        """Alterna el filtro causal entre adaptación a frecuencia real ('adaptive') y 'legacy_60hz'."""
        nxt = "legacy_60hz" if self.motion_filter.rate_mode != "legacy_60hz" else "adaptive"
        self.cfg.motion_filter_rate_mode = nxt
        self.motion_filter.set_rate_mode(nxt, fs_hz=self.cfg.motion_filter_fs_hz)
        self._log_event(now_s, "MOTION_FILTER_MODE", f"{nxt} fs={self.motion_filter._biquad.fs:.1f}Hz")
        return nxt

    def set_line_spacing(self, new_m: float, now_s: float = 0.0) -> float:
        val = round(float(np.clip(new_m, 0.20, 1.20)), 3)
        self.cfg.step_spacing_m = val
        if self.track is not None:
            self.track.lines_by_row.clear()
            self.track.phase_offset_m = self._compute_track_phase(self.track.heading_xy)
        self._retiring_lines.clear()
        self._log_event(now_s, "PARAM_SPACING", f"{val:.2f}m")
        return val

    def set_line_length(self, new_m: float, now_s: float = 0.0) -> float:
        val = round(float(np.clip(new_m, 0.20, 1.60)), 3)
        self.cfg.line_length_m = val
        if self.track is not None:
            for ln in self.track.lines_by_row.values():
                ln.length_m = val
        self._log_event(now_s, "PARAM_WIDTH", f"{val:.2f}m")
        return val

    def set_line_thickness_cm(self, new_cm: float, now_s: float = 0.0) -> float:
        val = round(float(np.clip(new_cm, 0.5, 12.0)), 2)
        self.cfg.thickness_cm = val
        thick_m = val / 100.0
        if self.track is not None:
            for ln in self.track.lines_by_row.values():
                ln.thickness_m = thick_m
        self._log_event(now_s, "PARAM_THICKNESS", f"{val:.1f}cm")
        return val

    def set_max_lines(self, new_n: int, now_s: float = 0.0) -> int:
        val = int(np.clip(int(new_n), 3, 24))
        self.cfg.max_lines = val
        self._log_event(now_s, "PARAM_MAX_LINES", f"{val}")
        return val

    def set_down_gaze_enter_deg(self, new_deg: float, now_s: float = 0.0) -> float:
        gap = max(2.0, float(self.cfg.down_gaze_enter_deg) - float(self.cfg.down_gaze_exit_deg))
        val = round(float(np.clip(new_deg, 16.0, 75.0)), 1)
        self.cfg.down_gaze_enter_deg = val
        self.cfg.down_gaze_exit_deg = round(max(10.0, min(val - 2.0, val - gap)), 1)
        self._log_event(now_s, "PARAM_GAZE_DEG", f"{val:.0f}deg")
        return val

    def set_down_gaze_exit_deg(self, new_deg: float, now_s: float = 0.0) -> float:
        max_exit = max(10.0, float(self.cfg.down_gaze_enter_deg) - 2.0)
        val = round(float(np.clip(new_deg, 10.0, max_exit)), 1)
        self.cfg.down_gaze_exit_deg = val
        self._log_event(now_s, "PARAM_GAZE_EXIT_DEG", f"{val:.0f}deg")
        return val

    def ingest_imu_agg(
        self,
        acc_mean_imu_3: List[float],
        gyr_rms: float,
        jerk_max: float,
        n_samples: int,
        now_s: float,
        jerk_lp: Optional[float] = None,
    ) -> None:
        """``jerk_lp``: sacudida sin la vibración del altavoz (None si la app nativa no la manda: se usa la cruda)."""
        if self.cfg.vibration_filter_enabled and jerk_lp is not None:
            # En la escala de la cruda, para que el umbral y el historial valgan al conmutar en marcha.
            jerk_max = float(jerk_lp) * self.cfg.handling_jerk_thresh / self.cfg.handling_jerk_lp_thresh
        self.motion_filter.ingest_imu_agg(acc_mean_imu_3, gyr_rms, jerk_max, n_samples, now_s)

    def ingest_imu_sample(self, imu_6: List[float], now_s: float) -> None:
        self.motion_filter.ingest_imu_sample(imu_6, now_s)

    def ingest_rgb_frame(self, bgr: np.ndarray, capture_mono_ns: int) -> None:
        self.latest_rgb_bgr = bgr
        self.latest_rgb_mono_ns = int(capture_mono_ns)

    def reset_motion_after_pose_gap(self) -> None:
        """Reinicia la estimación de movimiento conservando el plano calibrado."""
        self.pose_buffer.clear()
        self.motion_filter.reset()
        self.heading_tracker.reset(self.heading_tracker.head_fwd_xy)
        self._last_motion = None
        self._last_dist_xy = None
        self._last_trail_xy = None

    def ingest_gl_pose(
        self,
        pose_gl_7: List[float],
        mono_ns: int,
        recenter_gen: int,
        status: int,
        now_s: float,
        imu_6: Optional[List[float]] = None,
    ) -> PoseSample:
        pos_ros, quat_ros = gl_pose_to_ros(pose_gl_7)
        sample = PoseSample(
            mono_ns=int(mono_ns),
            recenter_gen=int(recenter_gen),
            status=int(status),
            pos_ros=pos_ros,
            quat_ros_xyzw=quat_ros,
        )
        self.pose_buffer.push(sample)
        self._latest_pose_wall_s = float(now_s)

        if self._last_pose_status != int(status):
            if int(status) != 0 and self._last_pose_status == 0:
                self._log_event(now_s, "TRACKING_LOST", f"status={status} gen={recenter_gen}")
            elif int(status) == 0 and self._last_pose_status is not None and self._last_pose_status != 0:
                self._log_event(now_s, "TRACKING_RECOVERED", f"gen={recenter_gen}")
            self._last_pose_status = int(status)

        # Salud del tracker: tiempos en el dominio del reloj de la pose (inmune al batching del replay)
        t_pose = float(mono_ns) * 1e-9
        self._latest_pose_t_s = t_pose
        if imu_6 is not None and len(imu_6) >= 6:
            self.yaw_bridge.ingest(t_pose, imu_6)
        health_deferred = False
        if int(status) != 0:
            self._episode_lost = True
            self._health_rep = self.health.mark_lost(t_pose)
        else:
            m = self._last_motion
            quiet = bool(m is not None and m.imu_active and m.gyr_rms < 0.15 and m.az_rms < 0.08)
            was_state = self.health.state
            z_up = self._z_upright(pos_ros, quat_ros)
            self.health.cfg.recover_same_frame_s = float(self.cfg.health_recover_same_frame_s)   # se pueden cambiar en marcha
            self.health.cfg.recover_after_s = float(self.cfg.health_recover_after_s)
            rep = self.health.update(t_pose, pos_ros, int(recenter_gen), quiet, z_upright=z_up)
            self._health_rep = rep
            if rep.recovered:
                self._pending_recovery = rep
            # el cambio de marco dentro de un episodio degradado/perdido se resuelve al recuperarse
            health_deferred = bool(self.cfg.tracker_health_enabled) and (rep.state != "HEALTHY" or rep.recovered or was_state != "HEALTHY")
        if self._health_rep is not None and self._health_rep.state != "HEALTHY" and not self._episode_logged:
            self._episode_logged = True
            self._log_event(now_s, "TRACKER_DEGRADED", f"{self._health_rep.reason} risk={self._health_rep.risk:.2f}")

        if int(status) == 0:
            xy = pos_ros[:2].copy()
            if self._last_trail_xy is None:
                self._last_trail_xy = xy
                self.trail_xy.append(xy)
            else:
                step = float(np.linalg.norm(xy - self._last_trail_xy))
                if step >= 0.04:
                    self._last_trail_xy = xy
                    self.trail_xy.append(xy)

            gen_changed = (self.recenter_gen != 0 and int(recenter_gen) != self.recenter_gen)
            if gen_changed and health_deferred and self.z_floor_m is not None and self.track is not None:
                # Episodio degradado/perdido con cambio de marco: se re-ancla al recuperarse (rumbo por puente giroscopico).
                self.recenter_gen = int(recenter_gen)
                self._log_event(now_s, "FRAME_RESET_DEFERRED", f"gen={recenter_gen}")
            elif gen_changed:
                self.recenter_gen = int(recenter_gen)
                head_xy = head_forward_xy_from_quat(quat_ros)
                self.z_floor_m = z_up - (self._h_target_m if self._h_target_m is not None else self._floor_height())
                self.health.set_z_ref(z_up)
                self.yaw_bridge.reset()
                self._good_hist.clear()
                self.calib_origin_xy = xy.copy()
                self._reset_track(xy, head_xy)
                self.heading_tracker.reset(head_xy)
                self.motion_filter.reset()
                self._last_dist_xy = xy.copy()
                if self.floor_calib_state == "UNSET":
                    self.floor_calib_state = "PROVISIONAL"
                self._log_event(now_s, "RECENTER_RESET", f"gen={recenter_gen}")
            elif self.z_floor_m is None and self.auto_calibrate_on_lock:
                self.recenter_gen = int(recenter_gen)
                head_xy = head_forward_xy_from_quat(quat_ros)
                self._h_target_m = self._floor_height()
                self.z_floor_m = z_up - self._h_target_m
                self.health.set_z_ref(z_up)
                self.floor_calib_state = "PROVISIONAL"
                self.calib_origin_xy = xy.copy()
                self._reset_track(xy, head_xy)
                self.heading_tracker.reset(head_xy)
                self.motion_filter.reset()
                self._last_dist_xy = xy.copy()
                self._log_event(now_s, "FLOOR_PROVISIONAL", f"H={self.eye_height_m:.2f}m z_floor={self.z_floor_m:+.3f}m")

        return sample

    def _build_tile_grid_gl(self, pos_xy: np.ndarray) -> List[List[float]]:
        if not self.show_tile_grid or self.z_floor_m is None or self.track is None:
            return []
        step = max(0.25, float(self.cfg.tile_grid_spacing_m))
        s_cam, u_cam = self.track.world_to_local(pos_xy)
        s0 = math.floor((s_cam - 0.6) / step) * step
        s1 = math.ceil((s_cam + self.cfg.max_range_m + 0.6) / step) * step
        u0 = math.floor((u_cam - 1.8) / step) * step
        u1 = math.ceil((u_cam + 1.8) / step) * step
        z_fl = float(self.z_floor_m)

        segs: List[List[float]] = []
        s_val = s0
        while s_val <= s1 + 1e-6:
            pa = self.track.local_to_world(s_val, u0)
            pb = self.track.local_to_world(s_val, u1)
            ga = ros_point_to_gl((float(pa[0]), float(pa[1]), z_fl))
            gb = ros_point_to_gl((float(pb[0]), float(pb[1]), z_fl))
            segs.append([round(ga[0], 4), round(ga[1], 4), round(ga[2], 4), round(gb[0], 4), round(gb[1], 4), round(gb[2], 4)])
            s_val += step

        u_val = u0
        while u_val <= u1 + 1e-6:
            pa = self.track.local_to_world(s0, u_val)
            pb = self.track.local_to_world(s1, u_val)
            ga = ros_point_to_gl((float(pa[0]), float(pa[1]), z_fl))
            gb = ros_point_to_gl((float(pb[0]), float(pb[1]), z_fl))
            segs.append([round(ga[0], 4), round(ga[1], 4), round(ga[2], 4), round(gb[0], 4), round(gb[1], 4), round(gb[2], 4)])
            u_val += step
        return segs

    def _recenter_rows(self, s_user: float, u_user: float, dt: float) -> float:
        """Recentrado lateral: las filas se colocaban al girar y no volvían a seguir a la persona. Con zona muerta y velocidad
        limitada: rápido lejos, despacio junto a los pies. No cambia rumbo, separación ni fase. Devuelve el centro para filas nuevas."""
        cfg, tr = self.cfg, self.track
        assert tr is not None
        if tr.lane_user_u_m is None:
            tr.lane_user_u_m = tr.lane_u_m = u_user
        tr.lane_user_u_m += min(1.0, dt / max(0.05, float(cfg.lane_recenter_tau_s))) * (u_user - tr.lane_user_u_m)
        if abs(tr.lane_user_u_m - tr.lane_u_m) > float(cfg.lane_recenter_deadband_m):
            tr.lane_moving = True
        if not tr.lane_moving:
            return tr.lane_u_m
        tr.lane_u_m = tr.lane_user_u_m
        near, far = float(cfg.lane_recenter_near_mps), float(cfg.lane_recenter_far_mps)
        left = 0.0
        for ln in tr.lines_by_row.values():
            s_ln, u_ln = tr.world_to_local(ln.center_xy)
            err = tr.lane_u_m - u_ln
            step = dt * (near + (far - near) * min(1.0, max(0.0, (s_ln - s_user - 0.8) / 1.2)))
            move = max(-step, min(step, err))
            ln.center_xy = ln.center_xy + move * tr.tangent_xy
            left = max(left, abs(err - move))
        if left < 0.01:
            tr.lane_moving = False
        return tr.lane_u_m

    def _update_track_rows(
        self, pos_xy: np.ndarray, now_s: float, dt_step: Optional[float] = None
    ) -> List[SpatialLine]:
        assert self.track is not None and self.z_floor_m is not None
        spacing = max(0.20, float(self.cfg.step_spacing_m))
        s_user, u_user = self.track.world_to_local(pos_xy)

        # Retirar filas que ya quedaron atrás o muy lejos lateralmente
        for r_idx in list(self.track.lines_by_row.keys()):
            ln = self.track.lines_by_row[r_idx]
            s_ln, u_ln = self.track.world_to_local(ln.center_xy)
            if (s_ln - s_user) < self.cfg.behind_retire_m:
                del self.track.lines_by_row[r_idx]
                self._log_event(now_s, "LINE_RETIRED_PASSED", f"id={ln.line_id} row={r_idx}")
            elif abs(u_ln - u_user) > self.cfg.lateral_retire_m:
                del self.track.lines_by_row[r_idx]
                self._log_event(now_s, "LINE_RETIRED_LATERAL", f"id={ln.line_id} row={r_idx}")

        if self.cfg.lane_recenter_enabled:
            u_user = self._recenter_rows(s_user, u_user, float(dt_step) if (dt_step is not None and 0.0 < dt_step <= 0.5) else 0.0)

        near_on = bool(self.cfg.near_proximity_enabled)
        phase = float(self.track.phase_offset_m) if near_on else (0.5 * spacing)
        d_spawn_min = max(0.05, float(self.cfg.near_min_dist_m)) if near_on else float(self.cfg.start_dist_m)
        first_row = int(math.ceil((s_user + d_spawn_min - phase) / spacing - 1e-6))
        last_row = int(math.floor((s_user + self.cfg.max_range_m - phase) / spacing + 1e-6))
        thick_m = float(np.clip(self.cfg.thickness_cm, 0.5, 12.0)) / 100.0
        len_m = float(np.clip(self.cfg.line_length_m, 0.20, 2.00))
        z_fl = float(self.z_floor_m)

        # Conservar existentes dentro de rango (hasta behind_retire_m) y crear nuevas filas adelante
        for r_idx in list(self.track.lines_by_row.keys()):
            if r_idx > last_row:
                del self.track.lines_by_row[r_idx]

        progressive = bool(self.cfg.progressive_transition)
        if not progressive:
            active_count = len(self.track.lines_by_row)
            for r_idx in range(first_row, last_row + 1):
                s_k = phase + float(r_idx) * spacing
                if r_idx in self.track.lines_by_row:
                    ln = self.track.lines_by_row[r_idx]
                    ln.z_floor_m = z_fl
                    ln.dist_along_track_m = s_k - s_user
                    ln.local_opacity = 1.0
                    continue
                if active_count >= int(self.cfg.max_lines):
                    break
                center_xy = self.track.local_to_world(s_k, u_user)
                ln = SpatialLine(
                    line_id=self._next_line_id,
                    track_id=self.track.track_id,
                    row_index=r_idx,
                    center_xy=center_xy,
                    tangent_xy=self.track.tangent_xy.copy(),
                    normal_xy=self.track.heading_xy.copy(),
                    length_m=len_m,
                    thickness_m=thick_m,
                    z_floor_m=z_fl,
                    created_s=float(now_s),
                    opacity=1.0,
                    dist_along_track_m=s_k - s_user,
                )
                self._next_line_id += 1
                self.track.lines_by_row[r_idx] = ln
                active_count += 1
                self._log_event(now_s, "LINE_SPAWNED", f"id={ln.line_id} row={r_idx} d={s_k - s_user:.2f}m")
            return [self.track.lines_by_row[k] for k in sorted(self.track.lines_by_row)]

        dt_eff = float(dt_step) if (dt_step is not None and 0.0 < dt_step <= 0.5) else (1.0 / 60.0)
        fade_in_s = float(self.cfg.line_fade_in_s)
        in_turn_wave = (self._track_transition_s >= 0.0) and ((float(now_s) - self._track_transition_s) <= 0.35)
        is_initial_fill = (len(self.track.lines_by_row) == 0) and (not self._retiring_lines) and (self._track_transition_s < 0.0)
        behind_thr = float(self.cfg.behind_retire_m)

        d_lo_cur: Optional[float] = None
        if near_on and in_turn_wave:
            latest = self.pose_buffer.latest
            if latest is not None:
                d_lo_cur, _ = display_floor_near_bound_along_track(
                    latest.pos_ros,
                    latest.quat_ros_xyzw,
                    z_fl,
                    self.track.heading_xy,
                    self.calib.display_optics,
                    height=int(self.cfg.display_height_px),
                    bottom_margin_frac=0.0,
                )

        active_count = len(self.track.lines_by_row)
        spawn_order = 0
        for r_idx in range(first_row, last_row + 1):
            s_k = phase + float(r_idx) * spacing
            d_rel = s_k - s_user
            if r_idx in self.track.lines_by_row:
                ln = self.track.lines_by_row[r_idx]
                ln.z_floor_m = z_fl
                ln.dist_along_track_m = d_rel
            else:
                if active_count >= int(self.cfg.max_lines):
                    break
                center_xy = self.track.local_to_world(s_k, u_user)
                in_vis_range = (not near_on) or (d_lo_cur is None) or (d_rel >= d_lo_cur - 0.05)
                delay_s = float(spawn_order) * float(self.cfg.line_spawn_stagger_s) if (in_turn_wave and in_vis_range) else 0.0
                init_op = 1.0 if (is_initial_fill or fade_in_s <= 0.02) else 0.0
                ln = SpatialLine(
                    line_id=self._next_line_id,
                    track_id=self.track.track_id,
                    row_index=r_idx,
                    center_xy=center_xy,
                    tangent_xy=self.track.tangent_xy.copy(),
                    normal_xy=self.track.heading_xy.copy(),
                    length_m=len_m,
                    thickness_m=thick_m,
                    z_floor_m=z_fl,
                    created_s=float(now_s),
                    opacity=init_op,
                    dist_along_track_m=d_rel,
                    local_opacity=init_op,
                    is_retiring=False,
                    spawn_delay_s=delay_s,
                )
                self._next_line_id += 1
                self.track.lines_by_row[r_idx] = ln
                active_count += 1
                if in_vis_range:
                    spawn_order += 1
                self._log_event(now_s, "LINE_SPAWNED", f"id={ln.line_id} row={r_idx} d={d_rel:.2f}m")

            tail_cap = 1.0
            if d_rel < 0.05:
                tail_span = max(0.05, 0.05 - behind_thr)
                tail_cap = max(0.0, min(1.0, (d_rel - behind_thr) / tail_span))

            if (float(now_s) - ln.created_s) >= ln.spawn_delay_s:
                if fade_in_s > 0.02:
                    ln.local_opacity = min(tail_cap, ln.local_opacity + dt_eff / fade_in_s)
                else:
                    ln.local_opacity = tail_cap
            else:
                ln.local_opacity = 0.0

        # También avanzar opacidad de filas activas previas que quedaron entre behind_retire_m y d_spawn_min
        for r_idx, ln in self.track.lines_by_row.items():
            if r_idx < first_row:
                s_ln, _ = self.track.world_to_local(ln.center_xy)
                d_rel = s_ln - s_user
                ln.z_floor_m = z_fl
                ln.dist_along_track_m = d_rel
                tail_span = max(0.05, 0.05 - behind_thr)
                tail_cap = 1.0 if d_rel >= 0.05 else max(0.0, min(1.0, (d_rel - behind_thr) / tail_span))
                if (float(now_s) - ln.created_s) >= ln.spawn_delay_s:
                    if fade_in_s > 0.02:
                        ln.local_opacity = min(tail_cap, ln.local_opacity + dt_eff / fade_in_s)
                    else:
                        ln.local_opacity = tail_cap
                else:
                    ln.local_opacity = 0.0

        active_sorted = [self.track.lines_by_row[k] for k in sorted(self.track.lines_by_row)]
        active_segs = [
            ln.endpoints_xy()
            for ln in active_sorted
            if (self._retiring_lines or not self.optimize_geometry)
            and (ln.local_opacity > 0.05 or (float(now_s) - ln.created_s) >= (ln.spawn_delay_s - 0.12))
        ]
        overlap_dist = float(self.cfg.retire_overlap_dist_m)
        overlap_dur = max(0.06, float(self.cfg.retire_fade_overlap_s))
        active_bounds = [_segment_bounds(a, b) for a, b in active_segs] if self.optimize_geometry else []
        # La intersección exacta admite contacto dentro de un épsilon.
        overlap_limit = overlap_dist + _SEGMENT_INTERSECTION_EPS

        kept_retiring: List[SpatialLine] = []
        for rln in self._retiring_lines:
            rln.z_floor_m = z_fl
            s_self = float(np.dot(rln.center_xy - pos_xy, rln.normal_xy))
            rln.dist_along_track_m = s_self
            if s_self < behind_thr:
                rln.retire_duration_s = min(rln.retire_duration_s, 0.25)

            if active_segs:
                ra, rb = rln.endpoints_xy()
                if active_bounds:
                    min_x, max_x, min_y, max_y = _segment_bounds(ra, rb)
                for idx, (aa, ab) in enumerate(active_segs):
                    if active_bounds:
                        left, right, bottom, top = active_bounds[idx]
                        if max(left - max_x, min_x - right, bottom - max_y, min_y - top) > overlap_limit:
                            continue
                    if segment_2d_distance(ra, rb, aa, ab) <= overlap_dist:
                        rln.retire_duration_s = min(rln.retire_duration_s, overlap_dur)
                        break

            rln.local_opacity = max(0.0, rln.local_opacity - dt_eff / max(0.05, rln.retire_duration_s))
            if rln.local_opacity > 0.015:
                kept_retiring.append(rln)
            else:
                self._log_event(now_s, "LINE_RETIRED_FADED", f"id={rln.line_id} track={rln.track_id}")
        self._retiring_lines = kept_retiring

        visible_active = [ln for ln in active_sorted if ln.local_opacity > 0.015]
        return visible_active + self._retiring_lines

    def live_parameters(self) -> dict[str, str]:
        """Current controls shown by the development and desktop viewers."""
        min_d = (
            self.cfg.near_min_dist_m
            if self.cfg.near_proximity_enabled
            else self.cfg.start_dist_m
        )
        return {
            "spacing": f"{self.cfg.step_spacing_m:.2f}",
            "width": f"{self.cfg.line_length_m:.2f}",
            "thickness": f"{self.cfg.thickness_cm:.1f}",
            "max_lines": f"{self.cfg.max_lines}",
            "min_dist": f"{min_d:.2f}",
            "gaze_enter": f"{self.cfg.down_gaze_enter_deg:.0f}",
            "gaze_exit": f"{self.cfg.down_gaze_exit_deg:.0f}",
            "eye_height": f"{self.eye_height_m:.2f}",
            "pitch_offset": f"{self.calib.display_optics.pitch_offset_deg:+.1f}",
            "hfov": f"{self.calib.display_optics.hfov_deg:.1f}",
        }
    # ------------------------------------------------------------------ salud / recuperacion
    def _health_blocked(self) -> bool:
        return bool(self.cfg.tracker_health_enabled) and self._health_rep is not None and self._health_rep.state != "HEALTHY"

    def _follow_floor(self, latest: PoseSample) -> None:
        """El suelo sigue la referencia vertical lenta de la cabeza: una deriva vertical lenta del tracker no cambia
        el tamaño de las lineas. La altura cabeza-suelo calibrada (_h_target_m) se conserva."""
        if not self.cfg.floor_follow_enabled or self.z_floor_m is None:
            return
        z_ref = self.health.z_ref
        if z_ref is None:
            return
        if self._h_target_m is None:
            self._h_target_m = float(z_ref) - float(self.z_floor_m)
            return
        self.z_floor_m = float(z_ref) - float(self._h_target_m)

    def _apply_recovery(self, rep: HealthReport, latest: PoseSample, t_now: float) -> None:
        """Re-ancla suelo y rumbo tras un episodio degradado/perdido, sin recalibrar al usuario."""
        if self.z_floor_m is None or self.track is None:
            return  # aun no habia calibracion que proteger: sigue el flujo normal de adquisicion
        h = self._h_target_m if self._h_target_m is not None else self._floor_height()
        z_new = float(rep.z_ref) if rep.z_ref is not None else self._z_upright(latest.pos_ros, latest.quat_ros_xyzw)
        old_floor = float(self.z_floor_m)
        self.z_floor_m = z_new - float(h)
        xy = latest.pos_ros[:2].copy()
        head_xy = head_forward_xy_from_quat(latest.quat_ros_xyzw)
        t_pose = float(latest.mono_ns) * 1e-9

        # snapshot de rumbo anterior al episodio (con margen antes de que se detectara)
        cutoff = (rep.episode_start_t - 0.5) if rep.episode_start_t is not None else None
        snap = None
        for item in self._good_hist:
            if cutoff is None or item[0] <= cutoff:
                snap = item
        if snap is None and self._good_hist:
            snap = self._good_hist[0]

        # Regla de rumbo tras recuperar (medida sobre marcha fisica real, ver docs): el rumbo previo envejece rapido
        # (mediana 27/44/58 grados de error con huecos de 1.5/3/5 s) y la mirada es un prior mejor (15 grados).
        # Solo se conserva el rumbo previo si el hueco es corto y coincide con la mirada actual.
        how = "mirada (sin referencia previa)"
        heading = head_xy
        dpsi = None
        if snap is not None:
            gap_s = t_pose - snap[0]
            prev_heading: Optional[np.ndarray] = None
            if rep.frame_reset or self._episode_lost:
                dpsi = self.yaw_bridge.delta_deg(snap[0], t_pose)
                if dpsi is not None:
                    ang = math.radians(-(float(snap[2]) + float(dpsi)))
                    c, sn = math.cos(ang), math.sin(ang)
                    prev_heading = np.array([c * head_xy[0] - sn * head_xy[1], sn * head_xy[0] + c * head_xy[1]], dtype=np.float64)
                elif not rep.frame_reset:
                    prev_heading = snap[1].copy()  # marco continuo: el rumbo previo sigue valiendo sin puente
            else:
                prev_heading = snap[1].copy()
            if prev_heading is not None:
                disagree = abs(_signed_angle_deg(prev_heading, head_xy))
                if gap_s <= float(self.cfg.health_keep_heading_max_s) and disagree <= float(self.cfg.health_keep_heading_agree_deg):
                    heading = prev_heading
                    how = f"rumbo previo (hueco {gap_s:.1f}s, coincide con mirada a {disagree:.0f}deg)"
                else:
                    how = f"mirada (hueco {gap_s:.1f}s, rumbo previo a {disagree:.0f}deg)"
            else:
                how = "mirada (marco nuevo sin puente)"
        heading = _normalize_2d(heading)
        self.calib_origin_xy = xy.copy()
        self._reset_track(xy, heading)
        self.heading_tracker.reset(head_xy)
        self.motion_filter.reset_position_history()
        self._last_dist_xy = xy.copy()
        self._last_trail_xy = None
        self.trail_xy.clear()
        self._episode_lost = False
        self._episode_logged = False
        self._post_recover_until_s = float(t_now) + float(self.cfg.health_post_recover_hold_s)
        detail = (
            f"episodio={rep.episode_s:.1f}s marco={'nuevo' if rep.frame_reset else 'igual'} {how} "
            f"suelo {old_floor:+.2f}->{self.z_floor_m:+.2f} H={h:.2f}m"
        )
        self.recovery_log.append({"t": float(t_now), "episode_s": float(rep.episode_s), "frame_reset": bool(rep.frame_reset), "how": how, "dpsi_deg": dpsi})
        self._log_event(t_now, "TRACKER_RECOVERED", detail)

    def step(self, now_s: float, pose_stale_timeout_s: float = 0.45) -> SpatialStatus:
        """Actualiza estado espacial; anota la salud del tracker en el estado devuelto."""
        st = self._step_inner(now_s, pose_stale_timeout_s)
        rep = self._health_rep
        return dataclasses.replace(
            st,
            tracker_health="HEALTHY" if rep is None else rep.state,
            tracker_health_reason="" if rep is None else rep.reason,
            tracker_risk=0.0 if rep is None else float(rep.risk),
            floor_h_target_m=self._h_target_m,
            tracker_guard_on=bool(self.cfg.tracker_health_enabled),
        )

    def _step_inner(self, now_s: float, pose_stale_timeout_s: float = 0.45) -> SpatialStatus:
        """Actualiza estado espacial determinista a partir de la pose Carina 6DoF."""
        t_now = float(now_s)
        dt_step = (t_now - self._last_step_s) if (self._last_step_s is not None and t_now >= self._last_step_s) else None
        self._last_step_s = t_now

        latest = self.pose_buffer.latest
        pose_fresh = latest is not None and (t_now - self._latest_pose_wall_s) <= pose_stale_timeout_s

        if pose_fresh and latest is not None and latest.status == 0 and self._pending_recovery is not None:
            rep_rec, self._pending_recovery = self._pending_recovery, None
            if self._health_rep is not None and self._health_rep.state == "HEALTHY":
                self._apply_recovery(rep_rec, latest, t_now)
            self._episode_logged = False

        if not pose_fresh or latest is None or latest.status != 0 or self._health_blocked():
            reason = "POSE CADUCADA" if (latest is not None and latest.status == 0 and not pose_fresh) else "TRACKING PERDIDO"
            if latest is not None and latest.status == 0 and pose_fresh and self._health_rep is not None and self._health_blocked():
                reason = f"TRACKER DEGRADADO ({self._health_rep.reason})"
            pos_t = tuple(float(v) for v in latest.pos_ros) if latest is not None else (0.0, 0.0, 0.0)
            ypr_t = ros_quat_to_ypr_deg(latest.quat_ros_xyzw) if latest is not None else (0.0, 0.0, 0.0)
            head_yaw = math.degrees(math.atan2(float(self.heading_tracker.head_fwd_xy[1]), float(self.heading_tracker.head_fwd_xy[0])))
            track_yaw = (
                math.degrees(math.atan2(float(self.track.heading_xy[1]), float(self.track.heading_xy[0])))
                if self.track is not None
                else head_yaw
            )
            move_yaw = (
                math.degrees(math.atan2(float(self.heading_tracker.move_dir_xy[1]), float(self.heading_tracker.move_dir_xy[0])))
                if self.heading_tracker.move_dir_xy is not None
                else None
            )
            return SpatialStatus(
                state_code="TRACKING_LOST",
                visibility_reason=reason,
                floor_calib_state=self.floor_calib_state,
                heading_mode=self.cfg.heading_mode,
                heading_estimator=self.cfg.heading_estimator,
                recenter_gen=self.recenter_gen,
                pose_status=latest.status if latest is not None else 1,
                pos_ros=pos_t,
                ypr_deg=ypr_t,
                head_yaw_deg=head_yaw,
                move_heading_deg=move_yaw,
                track_heading_deg=track_yaw,
                head_vs_move_deg=self.heading_tracker.head_vs_move_deg,
                head_vs_track_deg=self.heading_tracker.head_vs_track_deg,
                is_moving=False,
                speed_mps=0.0,
                eye_height_m=self.eye_height_m,
                z_floor_m=self.z_floor_m,
                current_height_above_floor_m=(float(pos_t[2]) - float(self.z_floor_m)) if self.z_floor_m is not None else None,
                total_distance_m=self.total_distance_m,
                world_lines=0,
                glasses_visible_lines=0,
                rgb_visible_lines=0,
                show_tile_grid=self.show_tile_grid,
                quads_gl=[],
                grid_lines_gl=[],
                lines_snapshot=[],
                recent_events=list(self.events)[-6:],
                motion_state="PAUSE",
                v_comp_mps=0.0,
                az_rms=0.0,
                gaze_gate_enabled=bool(self.cfg.down_gaze_enabled),
                gaze_down_active=self._gaze_down_active,
                gaze_opacity=self._gaze_opacity,
                down_gaze_enter_deg=float(self.cfg.down_gaze_enter_deg),
                anticipate_progress=0.0,
                step_spacing_m=float(self.cfg.step_spacing_m),
                line_length_m=float(self.cfg.line_length_m),
                thickness_cm=float(self.cfg.thickness_cm),
                max_lines=int(self.cfg.max_lines),
                progressive_transition=bool(self.cfg.progressive_transition),
                near_proximity_enabled=bool(self.cfg.near_proximity_enabled),
                down_gaze_exit_deg=float(self.cfg.down_gaze_exit_deg),
                near_min_dist_m=float(self.cfg.near_min_dist_m),
                start_dist_m=float(self.cfg.start_dist_m),
                effective_motion_hz=float(self._last_motion.effective_hz) if self._last_motion is not None else 0.0,
                motion_biquad_fs_hz=float(self.motion_filter._biquad.fs),
                motion_filter_rate_mode=self.motion_filter.rate_mode,
            )

        ypr = ros_quat_to_ypr_deg(latest.quat_ros_xyzw)
        head_xy = head_forward_xy_from_quat(latest.quat_ros_xyzw)
        head_yaw = math.degrees(math.atan2(float(head_xy[1]), float(head_xy[0])))

        if self.z_floor_m is None or self.track is None:
            return SpatialStatus(
                state_code="WAIT_FLOOR_CALIB",
                visibility_reason="SIN CALIBRAR SUELO (pulsa C de pie o T en suelo)",
                floor_calib_state=self.floor_calib_state,
                heading_mode=self.cfg.heading_mode,
                heading_estimator=self.cfg.heading_estimator,
                recenter_gen=self.recenter_gen or int(latest.recenter_gen),
                pose_status=latest.status,
                pos_ros=tuple(float(v) for v in latest.pos_ros),
                ypr_deg=ypr,
                head_yaw_deg=head_yaw,
                move_heading_deg=None,
                track_heading_deg=head_yaw,
                head_vs_move_deg=None,
                head_vs_track_deg=0.0,
                is_moving=False,
                speed_mps=0.0,
                eye_height_m=self.eye_height_m,
                z_floor_m=None,
                current_height_above_floor_m=None,
                total_distance_m=self.total_distance_m,
                world_lines=0,
                glasses_visible_lines=0,
                rgb_visible_lines=0,
                show_tile_grid=self.show_tile_grid,
                quads_gl=[],
                grid_lines_gl=[],
                lines_snapshot=[],
                recent_events=list(self.events)[-6:],
                motion_state="PAUSE",
                v_comp_mps=0.0,
                az_rms=0.0,
                gaze_gate_enabled=bool(self.cfg.down_gaze_enabled),
                gaze_down_active=self._gaze_down_active,
                gaze_opacity=self._gaze_opacity,
                down_gaze_enter_deg=float(self.cfg.down_gaze_enter_deg),
                anticipate_progress=0.0,
                step_spacing_m=float(self.cfg.step_spacing_m),
                line_length_m=float(self.cfg.line_length_m),
                thickness_cm=float(self.cfg.thickness_cm),
                max_lines=int(self.cfg.max_lines),
                progressive_transition=bool(self.cfg.progressive_transition),
                near_proximity_enabled=bool(self.cfg.near_proximity_enabled),
                down_gaze_exit_deg=float(self.cfg.down_gaze_exit_deg),
                near_min_dist_m=float(self.cfg.near_min_dist_m),
                start_dist_m=float(self.cfg.start_dist_m),
                effective_motion_hz=float(self._last_motion.effective_hz) if self._last_motion is not None else 0.0,
                motion_biquad_fs_hz=float(self.motion_filter._biquad.fs),
                motion_filter_rate_mode=self.motion_filter.rate_mode,
            )

        motion = self.motion_filter.update(latest.pos_ros[:2], latest.quat_ros_xyzw, head_xy, t_now)
        self._last_motion = motion
        self._follow_floor(latest)

        # Acumular distancia caminada únicamente durante marcha real (inmune a arcos de cuello)
        if self._last_dist_xy is None:
            self._last_dist_xy = latest.pos_ros[:2].copy()
        else:
            d_step = float(np.linalg.norm(latest.pos_ros[:2] - self._last_dist_xy))
            if motion.is_walking or (not motion.imu_active and motion.v_comp_mps >= 0.08):
                if d_step >= 0.01:
                    self.total_distance_m += d_step
                    self._last_dist_xy = latest.pos_ros[:2].copy()
            elif not motion.is_handling:
                self._last_dist_xy = latest.pos_ros[:2].copy()

        pitch_deg = float(ypr[1])
        new_track_heading = self.heading_tracker.update(
            latest.pos_ros[:2],
            latest.quat_ros_xyzw,
            self.track.heading_xy,
            t_now,
            motion=motion,
            pitch_deg=pitch_deg,
        )
        if new_track_heading is not None and t_now < self._post_recover_until_s:
            new_track_heading = None  # tras recuperarse se conserva el rumbo heredado hasta tener evidencia nueva
        if new_track_heading is not None:
            self.heading_tracker.note_realigned(t_now)
            if self.heading_tracker.last_realign_reason == "TURN":
                self.motion_filter.forget_path()  # lo andado antes del giro devolvería la pista al rumbo viejo
            self._transition_track(latest.pos_ros[:2], new_track_heading, t_now)
            ev_kind = (
                "TRACK_ANTICIPATED_GAZE"
                if self.heading_tracker.last_realign_reason == "GAZE"
                else "TRACK_REALIGNED_TO_MOVE"
            )
            self._log_event(
                t_now,
                ev_kind,
                f"track={self.track.track_id} hdg={math.degrees(math.atan2(new_track_heading[1], new_track_heading[0])):+.1f}deg"
                + (
                    f" {self.heading_tracker.last_realign_info}"
                    if (ev_kind == "TRACK_REALIGNED_TO_MOVE" and self.heading_tracker.last_realign_info)
                    else ""
                ),
            )

        t_pose_now = float(latest.mono_ns) * 1e-9
        if t_pose_now - self._good_last_push_t >= 0.1 or t_pose_now < self._good_last_push_t:
            self._good_last_push_t = t_pose_now
            self._good_hist.append((t_pose_now, self.track.heading_xy.copy(), float(self.heading_tracker.head_vs_track_deg)))

        lines = self._update_track_rows(latest.pos_ros[:2], t_now, dt_step=dt_step)

        # Compuerta de mirada hacia abajo con histéresis y rampa de opacidad
        if self.cfg.down_gaze_enabled:
            if not self._gaze_down_active and pitch_deg >= float(self.cfg.down_gaze_enter_deg):
                self._gaze_down_active = True
                self._log_event(t_now, "GAZE_DOWN_ENTER", f"pitch={pitch_deg:+.1f}deg")
                self._rephase_since = t_now if self._should_rephase(t_now) else None
            elif self._gaze_down_active and pitch_deg <= float(self.cfg.down_gaze_exit_deg):
                self._gaze_down_active = False
                self._rephase_since = None
                self._log_event(t_now, "GAZE_DOWN_EXIT", f"pitch={pitch_deg:+.1f}deg")
            if self._rephase_since is not None and (
                not self._gaze_still_lowering(pitch_deg, t_now, motion)
                or t_now - self._rephase_since >= float(self.cfg.gaze_settle_max_s)
            ):
                self._rephase_since = None
                lines = self._rephase_track(latest, t_now, dt_step)

            target_op = 1.0 if (self._gaze_down_active and self._rephase_since is None) else 0.0
            self._last_pitch = (t_now, pitch_deg)
            fade_s = float(self.cfg.down_gaze_fade_s)
            if fade_s <= 0.0 or dt_step is None or dt_step > 0.5:
                self._gaze_opacity = target_op
            else:
                max_step = dt_step / max(0.02, fade_s)
                if self._gaze_opacity < target_op:
                    self._gaze_opacity = min(target_op, self._gaze_opacity + max_step)
                elif self._gaze_opacity > target_op:
                    self._gaze_opacity = max(target_op, self._gaze_opacity - max_step)
        else:
            self._gaze_down_active = True
            self._gaze_opacity = 1.0

        gaze_hidden = bool(self.cfg.down_gaze_enabled) and (self._gaze_opacity <= 0.01)
        if not gaze_hidden:
            self._last_shown = (self.track.track_id, t_now)

        cam_tf = display_camera_transform_gl(latest.pos_ros, latest.quat_ros_xyzw, self.calib.display_optics)
        corners: Optional[np.ndarray] = None
        if self.optimize_geometry and gaze_hidden and not self.compute_rgb_visibility:
            glasses_vis = rgb_vis = 0
            for ln in lines:
                ln.opacity = 0.0
                ln.in_glasses_fov = ln.in_rgb_fov = False
        elif self.batch_projection:
            glasses_vis = rgb_vis = 0
            if lines:
                corners = np.stack([ln.corners_world() for ln in lines])
                in_display, in_rgb = batch_floor_visibility(
                    corners,
                    latest.pos_ros,
                    latest.quat_ros_xyzw,
                    self.calib,
                    compute_rgb=self.compute_rgb_visibility,
                    cam_transform=cam_tf,
                    display_height=int(self.cfg.display_height_px),
                )
                for ln, display_visible, rgb_visible in zip(lines, in_display, in_rgb):
                    ln.opacity = 0.0 if gaze_hidden else float(self._gaze_opacity * ln.local_opacity)
                    ln.in_glasses_fov = bool(display_visible) and ln.opacity > 0.015
                    ln.in_rgb_fov = bool(rgb_visible)
                    glasses_vis += int(ln.in_glasses_fov)
                    rgb_vis += int(ln.in_rgb_fov)
        else:
            # Evaluar visibilidad real en FOV gafas y opcionalmente en cámara RGB
            glasses_vis = 0
            rgb_vis = 0
            if self.compute_rgb_visibility:
                K_rgb, D_rgb = self.calib.rgb_camera.intrinsics_for_size(640, 360)
                t_gr = self.calib.rgb_extrinsic.translation_m
                r_gr = self.calib.rgb_extrinsic.rotation_matrix()
                for ln in lines:
                    ln.opacity = 0.0 if gaze_hidden else float(self._gaze_opacity * ln.local_opacity)
                    pts_w = ln.corners_world()
                    in_disp = quad_visible_in_display(
                        pts_w, latest.pos_ros, latest.quat_ros_xyzw, self.calib.display_optics,
                        height=int(self.cfg.display_height_px), cam_transform=cam_tf
                    )
                    ln.in_glasses_fov = bool(in_disp) and (not gaze_hidden) and (ln.opacity > 0.015)
                    ln.in_rgb_fov = quad_visible_in_rgb(
                        pts_w, latest.pos_ros, latest.quat_ros_xyzw, t_gr, r_gr, K_rgb, D_rgb, 640, 360
                    )
                    if ln.in_glasses_fov:
                        glasses_vis += 1
                    if ln.in_rgb_fov:
                        rgb_vis += 1
            else:
                for ln in lines:
                    ln.opacity = 0.0 if gaze_hidden else float(self._gaze_opacity * ln.local_opacity)
                    pts_w = ln.corners_world()
                    in_disp = quad_visible_in_display(
                        pts_w, latest.pos_ros, latest.quat_ros_xyzw, self.calib.display_optics,
                        height=int(self.cfg.display_height_px), cam_transform=cam_tf
                    )
                    ln.in_glasses_fov = bool(in_disp) and (not gaze_hidden) and (ln.opacity > 0.015)
                    ln.in_rgb_fov = False
                    if ln.in_glasses_fov:
                        glasses_vis += 1

        if self._last_vis_state is not None and (glasses_vis > 0) != self._last_vis_state:
            if glasses_vis > 0:
                self._log_event(t_now, "LINES_IN_GLASSES_FOV", f"vis={glasses_vis}/{len(lines)}")
            else:
                self._log_event(t_now, "LINES_OUT_OF_GLASSES_FOV", f"pitch={pitch_deg:+.1f} d_yaw={self.heading_tracker.head_vs_track_deg:+.1f}")
        self._last_vis_state = glasses_vis > 0

        if gaze_hidden:
            state_code = "ACTIVE_GAZE_HIDDEN"
            vis_reason = f"OCULTO MIRADA AL FRENTE (pitch={pitch_deg:+.1f} < {self.cfg.down_gaze_enter_deg:.0f} deg)"
            quads_gl: List[List[float]] = []
        elif glasses_vis > 0:
            state_code = "ACTIVE_VISIBLE"
            vis_reason = "OK (en campo visual gafas)"
        else:
            state_code = "ACTIVE_OUT_OF_FOV"
            if pitch_deg < 15.0:
                vis_reason = f"MIRANDO ARRIBA (pitch={pitch_deg:+.1f} deg)"
            elif abs(self.heading_tracker.head_vs_track_deg) > 22.0:
                vis_reason = f"MIRANDO A UN LADO (desvio={self.heading_tracker.head_vs_track_deg:+.1f} deg)"
            else:
                vis_reason = f"FUERA DE FOV GAFAS (pitch={pitch_deg:+.1f} deg)"

        if not gaze_hidden:
            if self.optimize_geometry and corners is not None:
                quads_gl = [ln.to_gl_quad(c[:, :2]) for ln, c in zip(lines, corners)]
            else:
                quads_gl = [ln.to_gl_quad() for ln in lines]

        oled_near_bound_m, _ = display_floor_near_bound_along_track(
            latest.pos_ros,
            latest.quat_ros_xyzw,
            float(self.z_floor_m),
            self.track.heading_xy,
            self.calib.display_optics,
            height=int(self.cfg.display_height_px),
            bottom_margin_frac=0.0,
            cam_transform=cam_tf,
        )
        first_visible_dist_m: Optional[float] = None
        first_visible_euclid_m: Optional[float] = None
        first_visible_oled_v_norm: Optional[float] = None
        wasted_near_m: Optional[float] = None
        wasted_near_oled_pct: Optional[float] = None

        active_vis = [
            ln
            for ln in lines
            if (not ln.is_retiring) and ln.in_glasses_fov and (not gaze_hidden) and ln.opacity > 0.05
        ]
        if active_vis:
            pts_ctr = np.array(
                [[float(ln.center_xy[0]), float(ln.center_xy[1]), float(ln.z_floor_m)] for ln in active_vis],
                dtype=np.float64,
            )
            uv_disp, front_disp = project_world_points_to_display(
                pts_ctr,
                latest.pos_ros,
                latest.quat_ros_xyzw,
                self.calib.display_optics,
                width=1920,
                height=int(self.cfg.display_height_px),
                cam_transform=cam_tf,
            )
            valid_idx = [i for i in range(len(active_vis)) if front_disp[i] and np.isfinite(uv_disp[i, 1])]
            if valid_idx:
                best_i = min(valid_idx, key=lambda i: uv_disp[i, 1])
                first_ln = active_vis[best_i]
                v_norm = float(np.clip(uv_disp[best_i, 1] / float(self.cfg.display_height_px), 0.0, 1.0))
                first_visible_oled_v_norm = v_norm
                wasted_near_oled_pct = 100.0 * v_norm
            else:
                first_ln = min(active_vis, key=lambda ln: ln.dist_along_track_m)
            first_visible_dist_m = float(first_ln.dist_along_track_m)
            first_visible_euclid_m = float(np.linalg.norm(first_ln.center_xy - latest.pos_ros[:2]))
            if oled_near_bound_m is not None:
                eff_near = max(float(self.cfg.near_min_dist_m), float(oled_near_bound_m))
                wasted_near_m = max(0.0, first_visible_dist_m - eff_near)

        grid_lines_gl = self._build_tile_grid_gl(latest.pos_ros[:2])
        track_yaw = math.degrees(math.atan2(float(self.track.heading_xy[1]), float(self.track.heading_xy[0])))
        move_yaw = (
            math.degrees(math.atan2(float(self.heading_tracker.move_dir_xy[1]), float(self.heading_tracker.move_dir_xy[0])))
            if self.heading_tracker.move_dir_xy is not None
            else None
        )

        return SpatialStatus(
            state_code=state_code,
            visibility_reason=vis_reason,
            floor_calib_state=self.floor_calib_state,
            heading_mode=self.cfg.heading_mode,
                heading_estimator=self.cfg.heading_estimator,
            recenter_gen=self.recenter_gen,
            pose_status=latest.status,
            pos_ros=tuple(float(v) for v in latest.pos_ros),
            ypr_deg=ypr,
            head_yaw_deg=head_yaw,
            move_heading_deg=move_yaw,
            track_heading_deg=track_yaw,
            head_vs_move_deg=self.heading_tracker.head_vs_move_deg,
            head_vs_track_deg=self.heading_tracker.head_vs_track_deg,
            is_moving=self.heading_tracker.is_moving,
            speed_mps=self.heading_tracker.speed_mps,
            eye_height_m=self.eye_height_m,
            z_floor_m=self.z_floor_m,
            current_height_above_floor_m=float(latest.pos_ros[2]) - float(self.z_floor_m),
            total_distance_m=self.total_distance_m,
            world_lines=len(lines),
            glasses_visible_lines=glasses_vis,
            rgb_visible_lines=rgb_vis,
            show_tile_grid=self.show_tile_grid,
            quads_gl=quads_gl,
            grid_lines_gl=grid_lines_gl,
            lines_snapshot=list(lines),
            recent_events=list(self.events)[-6:],
            motion_state=motion.state,
            v_comp_mps=motion.v_comp_mps,
            az_rms=motion.az_rms,
            gaze_gate_enabled=bool(self.cfg.down_gaze_enabled),
            gaze_down_active=self._gaze_down_active,
            gaze_opacity=self._gaze_opacity,
            down_gaze_enter_deg=float(self.cfg.down_gaze_enter_deg),
            anticipate_progress=self.heading_tracker.anticipate_progress,
            step_spacing_m=float(self.cfg.step_spacing_m),
            line_length_m=float(self.cfg.line_length_m),
            thickness_cm=float(self.cfg.thickness_cm),
            max_lines=int(self.cfg.max_lines),
            retiring_lines=len(self._retiring_lines),
            progressive_transition=bool(self.cfg.progressive_transition),
            near_proximity_enabled=bool(self.cfg.near_proximity_enabled),
            first_visible_dist_m=first_visible_dist_m,
            first_visible_euclid_m=first_visible_euclid_m,
            first_visible_oled_v_norm=first_visible_oled_v_norm,
            oled_near_bound_m=oled_near_bound_m,
            wasted_near_m=wasted_near_m,
            wasted_near_oled_pct=wasted_near_oled_pct,
            down_gaze_exit_deg=float(self.cfg.down_gaze_exit_deg),
            near_min_dist_m=float(self.cfg.near_min_dist_m),
            start_dist_m=float(self.cfg.start_dist_m),
            effective_motion_hz=float(motion.effective_hz),
            motion_biquad_fs_hz=float(motion.biquad_fs_hz),
            motion_filter_rate_mode=motion.rate_mode,
            estimated_cadence_spm=motion.estimated_cadence_spm,
        )

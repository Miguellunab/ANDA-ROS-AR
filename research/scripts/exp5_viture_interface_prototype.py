"""Experimento 5: Prototipo de interfaz genérica PoseProvider e integración VITURE (ANDA-ROS-AR).

Demuestra:
1. Contrato agnóstico PoseProvider / PoseSample (posición, orientación, timestamps ROS +
   monotónico, validez, confianza, epoch_id para reinicio de origen, pérdida/recuperación).
2. Exactitud matemática (< 1e-12) entre OpenCV, ROS REP-103 y OpenGL.
3. Implementación operativa ArucoPoseProvider y stub documentado ViturePoseProviderStub.
4. Reutilización de la misma geometría 3D (5 líneas) en:
   - Video-See-Through monocular (OpenCV webcam)
   - Optical-See-Through estereoscópico (ojo izq/der IPD=64 mm, FOV 52° diag, 16:10,
     fondo negro aditivo) con medición de paralaje estéreo.
"""

from __future__ import annotations

import json
import math
import time
from abc import ABC, abstractmethod
from dataclasses import dataclass
from enum import Enum
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from aruco_compat import (
    OneEuroFilterSE3,
    R_CV_FROM_GL,
    R_CV_FROM_ROS,
    R_GL_FROM_CV,
    R_GL_FROM_ROS,
    R_ROS_FROM_CV,
    R_ROS_FROM_GL,
    clip_polygon_near_plane,
    create_aruco_detector,
    create_detector_parameters,
    detect_markers_compat,
    get_dictionary,
    invert_se3,
    marker_object_points,
    quat_xyzw_to_rotmat,
    render_synthetic_distorted_scene,
    rotmat_to_quat_xyzw,
    rvec_tvec_to_T,
    subdivide_polygon_edges,
)
from exp1_pose_estimation import D_DEFAULT, K_DEFAULT, MARKER_SIZE, select_ippe_disambiguated
from exp2_line_anchoring import build_world_lines, draw_projected_lines, make_camera_pose_world, project_lines_clipped

OUT_DIR = Path("/home/miguel/Documentos/anda-aruco-research/outputs")
OUT_DIR.mkdir(parents=True, exist_ok=True)


class TrackingState(str, Enum):
    UNINITIALIZED = "uninitialized"
    TRACKING = "tracking"
    DEGRADED = "degraded"
    LOST = "lost"
    RELOCALIZED = "relocalized"


@dataclass(frozen=True)
class PoseSample:
    """Pose en convención ROS REP-103: T_world_sensor (+X frente, +Y izq, +Z arriba)."""

    stamp_ns: int
    monotonic_ns: int
    frame_world: str
    frame_sensor: str
    position_m: Tuple[float, float, float]
    orientation_xyzw: Tuple[float, float, float, float]
    state: TrackingState
    confidence: float
    reproj_error_px: Optional[float]
    source: str
    epoch_id: int

    def to_matrix(self) -> np.ndarray:
        T = np.eye(4, dtype=np.float64)
        T[:3, :3] = quat_xyzw_to_rotmat(np.asarray(self.orientation_xyzw))
        T[:3, 3] = np.asarray(self.position_m, dtype=np.float64)
        return T


class PoseProvider(ABC):
    """Interfaz agnóstica al proveedor de 6DoF (ArUco hoy, VITURE Luma Ultra mañana)."""

    @abstractmethod
    def get_latest_pose(self) -> Optional[PoseSample]:
        ...

    @abstractmethod
    def reset_origin(self) -> int:
        """Reinicia el marco de referencia de usuario/sesión e incrementa epoch_id."""
        ...

    @abstractmethod
    def is_valid(self) -> bool:
        ...

    @abstractmethod
    def get_extrinsics(self) -> Dict[str, np.ndarray]:
        """Devuelve transformaciones estáticas relevantes (ej. T_head_left_eye, T_head_right_eye)."""
        ...


class ArucoPoseProvider(PoseProvider):
    """Proveedor de pose 6DoF basado en marcador ArUco plano + IPPE_SQUARE + 1-Euro SE(3)."""

    def __init__(
        self,
        K: np.ndarray,
        D: np.ndarray,
        marker_size_m: float = 0.15,
        marker_id: int = 0,
        dict_id: int = cv2.aruco.DICT_4X4_50,
    ):
        self.K = np.asarray(K, dtype=np.float64)
        self.D = np.asarray(D, dtype=np.float64)
        self.marker_size_m = marker_size_m
        self.marker_id = marker_id
        self.obj_pts = marker_object_points(marker_size_m)
        dictionary = get_dictionary(dict_id)
        params = create_detector_parameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector = create_aruco_detector(dictionary, params)
        self.filter_se3 = OneEuroFilterSE3()

        self._epoch_id = 0
        self._T_world_origin = np.eye(4, dtype=np.float64)
        self._T_world_cam_cv_prev: Optional[np.ndarray] = None
        self._last_sample: Optional[PoseSample] = None
        self._last_valid_mono_ns: int = 0
        self._lost_timeout_ns: int = 200_000_000  # 200 ms

    def process_frame(self, gray_or_bgr: np.ndarray, stamp_ns: int, monotonic_ns: int) -> PoseSample:
        gray = cv2.cvtColor(gray_or_bgr, cv2.COLOR_BGR2GRAY) if gray_or_bgr.ndim == 3 else gray_or_bgr
        corners, ids, _ = detect_markers_compat(gray, self.detector)

        if ids is None or self.marker_id not in ids.ravel():
            if self._last_sample is not None and (monotonic_ns - self._last_valid_mono_ns) <= self._lost_timeout_ns:
                state = TrackingState.DEGRADED
                conf = max(0.0, 1.0 - (monotonic_ns - self._last_valid_mono_ns) / self._lost_timeout_ns)
                pos = self._last_sample.position_m
                ori = self._last_sample.orientation_xyzw
            else:
                state = TrackingState.LOST
                conf = 0.0
                pos = (0.0, 0.0, 0.0)
                ori = (0.0, 0.0, 0.0, 1.0)
            self._last_sample = PoseSample(
                stamp_ns=stamp_ns,
                monotonic_ns=monotonic_ns,
                frame_world="odom",
                frame_sensor="camera_link",
                position_m=pos,
                orientation_xyzw=ori,
                state=state,
                confidence=round(conf, 3),
                reproj_error_px=None,
                source="aruco_ippe_square",
                epoch_id=self._epoch_id,
            )
            return self._last_sample

        idx = int(np.where(ids.ravel() == self.marker_id)[0][0])
        img_pts = corners[idx].reshape(4, 2).astype(np.float64)
        _, rvecs, tvecs, reproj = cv2.solvePnPGeneric(
            self.obj_pts, img_pts, self.K, self.D, flags=cv2.SOLVEPNP_IPPE_SQUARE
        )
        T_cam_marker_cv, chosen = select_ippe_disambiguated(
            rvecs,
            tvecs,
            reproj,
            T_prev=invert_se3(self._T_world_cam_cv_prev) if self._T_world_cam_cv_prev is not None else None,
        )
        rep_px = float(reproj.ravel()[chosen])
        T_world_cam_cv = invert_se3(T_cam_marker_cv)

        # Filtro 1-Euro en SE(3)
        T_filt_cv = self.filter_se3.update(T_world_cam_cv, monotonic_ns * 1e-9)
        was_lost = self._last_sample is not None and self._last_sample.state == TrackingState.LOST
        self._T_world_cam_cv_prev = T_filt_cv
        self._last_valid_mono_ns = monotonic_ns

        # Convertir de marco mundo ArUco (Z arriba, Y frente) + óptico CV a REP-103:
        # En el mundo marcador: X_m = der, Y_m = frente, Z_m = arriba.
        # Para expresar el sensor en REP-103 (+X frente, +Y izq, +Z arriba):
        # primero convertimos los ejes del vector de orientación óptica CV -> link REP-103:
        # R_world_link = R_world_cv @ R_CV_FROM_ROS
        T_world_link_abs = np.eye(4, dtype=np.float64)
        T_world_link_abs[:3, :3] = T_filt_cv[:3, :3] @ R_CV_FROM_ROS
        T_world_link_abs[:3, 3] = T_filt_cv[:3, 3]

        # Aplicar origen de sesión (para reset_origin)
        T_odom_link = invert_se3(self._T_world_origin) @ T_world_link_abs
        q_xyzw = rotmat_to_quat_xyzw(T_odom_link[:3, :3])
        state = TrackingState.RELOCALIZED if was_lost else TrackingState.TRACKING
        conf = max(0.0, min(1.0, 1.0 - rep_px / 3.0))

        self._last_sample = PoseSample(
            stamp_ns=stamp_ns,
            monotonic_ns=monotonic_ns,
            frame_world="odom",
            frame_sensor="camera_link",
            position_m=tuple(float(x) for x in T_odom_link[:3, 3]),
            orientation_xyzw=tuple(float(x) for x in q_xyzw),
            state=state,
            confidence=round(conf, 3),
            reproj_error_px=round(rep_px, 4),
            source="aruco_ippe_square",
            epoch_id=self._epoch_id,
        )
        return self._last_sample

    def get_latest_pose(self) -> Optional[PoseSample]:
        return self._last_sample

    def reset_origin(self) -> int:
        if self._T_world_cam_cv_prev is not None:
            T_abs = np.eye(4, dtype=np.float64)
            T_abs[:3, :3] = self._T_world_cam_cv_prev[:3, :3] @ R_CV_FROM_ROS
            T_abs[:3, 3] = self._T_world_cam_cv_prev[:3, 3]
            self._T_world_origin = T_abs
        self.filter_se3.reset()
        self._epoch_id += 1
        return self._epoch_id

    def is_valid(self) -> bool:
        return self._last_sample is not None and self._last_sample.state in (
            TrackingState.TRACKING,
            TrackingState.RELOCALIZED,
            TrackingState.DEGRADED,
        )

    def get_extrinsics(self) -> Dict[str, np.ndarray]:
        T_link_opt = np.eye(4, dtype=np.float64)
        T_link_opt[:3, :3] = R_ROS_FROM_CV
        return {"T_camera_link_to_optical": T_link_opt}


class ViturePoseProviderStub(PoseProvider):
    """Adaptador esquemático para VITURE Luma Ultra (pendiente de verificación en SDK/hardware).

    Muestra la conversión exacta desde una pose en convención OpenGL (+X der, +Y arriba, -Z frente)
    hacia el contrato ROS REP-103 (+X frente, +Y izq, +Z arriba) de PoseSample.
    """

    def __init__(self, ipd_m: float = 0.064):
        self.ipd_m = ipd_m
        self._epoch_id = 0
        self._T_origin_gl = np.eye(4, dtype=np.float64)
        self._last_sample: Optional[PoseSample] = None

    def ingest_carina_gl_pose(
        self,
        pos_gl: np.ndarray,
        quat_gl_xyzw: np.ndarray,
        sdk_tracking_ok: bool,
        stamp_ns: int,
        monotonic_ns: int,
    ) -> PoseSample:
        """Convierte pose cruda del SDK (convención OpenGL) a PoseSample en ROS REP-103."""
        T_gl_abs = np.eye(4, dtype=np.float64)
        T_gl_abs[:3, :3] = quat_xyzw_to_rotmat(quat_gl_xyzw)
        T_gl_abs[:3, 3] = np.asarray(pos_gl, dtype=np.float64)

        T_gl_rel = invert_se3(self._T_origin_gl) @ T_gl_abs
        # Cambio de base por similitud: T_ros = C * T_gl * C^-1, donde C = R_ROS_FROM_GL
        T_ros = np.eye(4, dtype=np.float64)
        T_ros[:3, :3] = R_ROS_FROM_GL @ T_gl_rel[:3, :3] @ R_GL_FROM_ROS
        T_ros[:3, 3] = R_ROS_FROM_GL @ T_gl_rel[:3, 3]

        q_ros = rotmat_to_quat_xyzw(T_ros[:3, :3])
        self._last_sample = PoseSample(
            stamp_ns=stamp_ns,
            monotonic_ns=monotonic_ns,
            frame_world="odom",
            frame_sensor="glasses_link",
            position_m=tuple(float(x) for x in T_ros[:3, 3]),
            orientation_xyzw=tuple(float(x) for x in q_ros),
            state=TrackingState.TRACKING if sdk_tracking_ok else TrackingState.LOST,
            confidence=1.0 if sdk_tracking_ok else 0.0,
            reproj_error_px=None,
            source="viture_luma_ultra_carina_stub",
            epoch_id=self._epoch_id,
        )
        return self._last_sample

    def get_latest_pose(self) -> Optional[PoseSample]:
        return self._last_sample

    def reset_origin(self) -> int:
        # En el SDK real corresponde a recentrar yaw/posición o emitir /anda/reinicio_seguimiento
        self._epoch_id += 1
        return self._epoch_id

    def is_valid(self) -> bool:
        return self._last_sample is not None and self._last_sample.state == TrackingState.TRACKING

    def get_extrinsics(self) -> Dict[str, np.ndarray]:
        half_ipd = self.ipd_m / 2.0
        T_left = np.eye(4, dtype=np.float64)
        T_left[1, 3] = +half_ipd  # +Y es izquierda en REP-103
        T_right = np.eye(4, dtype=np.float64)
        T_right[1, 3] = -half_ipd
        return {
            "T_glasses_link_to_left_eye_link": T_left,
            "T_glasses_link_to_right_eye_link": T_right,
        }


def verify_coordinate_conventions() -> Dict:
    """Verifica a precisión < 1e-12 todas las conversiones OpenCV <-> ROS <-> OpenGL."""
    # Punto de prueba en OpenCV óptico: 0.30m derecha, -0.15m arriba (Y=-0.15), 2.0m al frente
    p_cv = np.array([0.30, -0.15, 2.00], dtype=np.float64)
    p_ros = R_ROS_FROM_CV @ p_cv
    p_gl = R_GL_FROM_CV @ p_cv

    assert np.allclose(p_ros, [2.00, -0.30, 0.15], atol=1e-12)
    assert np.allclose(p_gl, [0.30, 0.15, -2.00], atol=1e-12)
    assert np.allclose(R_ROS_FROM_GL @ p_gl, p_ros, atol=1e-12)
    assert np.allclose(R_CV_FROM_ROS @ p_ros, p_cv, atol=1e-12)
    assert np.allclose(R_CV_FROM_GL @ p_gl, p_cv, atol=1e-12)

    # Verificar preservación de composición SE(3) bajo cambio de base por similitud
    R_test = Rotation.from_euler("xyz", [12.0, -25.0, 40.0], degrees=True).as_matrix()
    T_cv = np.eye(4)
    T_cv[:3, :3] = R_test
    T_cv[:3, 3] = np.array([0.2, -0.1, 1.4])
    C = np.eye(4)
    C[:3, :3] = R_ROS_FROM_CV
    T_ros = C @ T_cv @ invert_se3(C)
    T_cv_back = invert_se3(C) @ T_ros @ C
    roundtrip_err = float(np.max(np.abs(T_cv - T_cv_back)))
    assert roundtrip_err < 1e-12

    return {
        "p_cv": p_cv.tolist(),
        "p_ros_rep103": p_ros.tolist(),
        "p_opengl": p_gl.tolist(),
        "se3_similarity_roundtrip_max_err": roundtrip_err,
    }


def render_stereoscopic_ost(world_lines: List[np.ndarray]) -> Dict:
    """Reutiliza exactamente world_lines para renderizar en OST estereoscópico (VITURE 16:10, 52° diag)."""
    # Especificación de visor usada en anda_sim (docs/integracion-gafas.md & proyeccion.py):
    # 1920x1200 por ojo (16:10), diagonal FOV = 52 deg. Escalamos preview a 640x400 por ojo.
    eye_w, eye_h = 640, 400
    diag_rad = math.radians(52.0)
    aspect = eye_w / eye_h  # 1.6
    # tan(diag/2) = hypot(tan(hfov/2), tan(vfov/2)), con tan(hfov/2) = aspect * tan(vfov/2)
    tan_half_v = math.tan(diag_rad / 2.0) / math.hypot(aspect, 1.0)
    fy = (eye_h / 2.0) / tan_half_v
    fx = fy  # píxeles cuadrados
    K_eye = np.array([[fx, 0.0, eye_w / 2.0], [0.0, fy, eye_h / 2.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    D_eye = np.zeros(5, dtype=np.float64)  # proyección óptica ideal OST (distorsión real a medir en HW)

    ipd = 0.064
    head_pos = np.array([0.0, -0.75, 1.55])
    look_at = np.array([0.0, 1.15, 0.0])
    T_world_head_cv, _ = make_camera_pose_world(head_pos, look_at)
    right_vec = T_world_head_cv[:3, 0]

    eye_images = []
    eye_centers_uv = {}
    for side, sign in [("left", -0.5), ("right", +0.5)]:
        T_world_eye = T_world_head_cv.copy()
        T_world_eye[:3, 3] = head_pos + sign * ipd * right_vec
        T_eye_world = invert_se3(T_world_eye)
        polys = project_lines_clipped(world_lines, T_eye_world, K_eye, D_eye, z_near=0.05, subdivide=4)
        # Fondo negro puro para pantalla MicroOLED Optical-See-Through aditiva (negro = transparente)
        black = np.zeros((eye_h, eye_w, 3), dtype=np.uint8)
        vis = draw_projected_lines(black, polys, alpha=1.0, color_bgr=(0, 255, 80))
        cv2.putText(vis, f"OST {side.upper()} (aditivo, IPD=64mm)", (14, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 255, 200), 1)
        eye_images.append(vis)
        eye_centers_uv[side] = [np.round(p.mean(axis=0), 2).tolist() for p in polys]

    sbs = np.hstack(eye_images)
    sbs_path = OUT_DIR / "exp5_ost_stereo_sbs.png"
    cv2.imwrite(str(sbs_path), sbs)

    parallax_px = [
        round(abs(eye_centers_uv["left"][i][0] - eye_centers_uv["right"][i][0]), 2)
        for i in range(len(world_lines))
    ]
    return {
        "eye_resolution_preview": [eye_w, eye_h],
        "fx_fy_px": round(fx, 2),
        "ipd_m": ipd,
        "stereo_parallax_line1_to_line5_px": parallax_px,
        "sbs_preview_path": str(sbs_path),
    }


def main() -> None:
    conv = verify_coordinate_conventions()
    world_lines = build_world_lines()
    stereo = render_stereoscopic_ost(world_lines)

    # Demostración de flujo completo de ArucoPoseProvider + reset_origin + pérdida + VitureStub
    provider = ArucoPoseProvider(K_DEFAULT, D_DEFAULT, marker_size_m=MARKER_SIZE)
    T_w_c, T_c_w = make_camera_pose_world(np.array([0.0, -0.80, 1.25]), np.array([0.0, 0.75, 0.0]))
    img, _ = render_synthetic_distorted_scene(640, 480, K_DEFAULT, D_DEFAULT, T_c_w, marker_size=MARKER_SIZE, marker_id=0)

    s0 = provider.process_frame(img, stamp_ns=1_000_000_000, monotonic_ns=1_000_000_000)
    new_epoch = provider.reset_origin()
    s1 = provider.process_frame(img, stamp_ns=1_033_333_333, monotonic_ns=1_033_333_333)
    # Frame sin marcador (pérdida > 200ms)
    blank = np.full((480, 640, 3), 180, dtype=np.uint8)
    s2 = provider.process_frame(blank, stamp_ns=1_300_000_000, monotonic_ns=1_300_000_000)
    # Recuperación
    s3 = provider.process_frame(img, stamp_ns=1_333_333_333, monotonic_ns=1_333_333_333)

    viture_stub = ViturePoseProviderStub(ipd_m=0.064)
    sv = viture_stub.ingest_carina_gl_pose(
        pos_gl=np.array([0.1, 1.55, -0.5]),
        quat_gl_xyzw=np.array([0.0, 0.0, 0.0, 1.0]),
        sdk_tracking_ok=True,
        stamp_ns=2_000_000_000,
        monotonic_ns=2_000_000_000,
    )

    payload = {
        "coordinate_conventions": conv,
        "stereoscopic_ost_demo": stereo,
        "aruco_provider_lifecycle": {
            "initial": {"state": s0.state.value, "epoch": s0.epoch_id, "pos": np.round(s0.position_m, 4).tolist()},
            "after_reset_origin": {"state": s1.state.value, "epoch": new_epoch, "pos_rel": np.round(s1.position_m, 4).tolist()},
            "after_loss_267ms": {"state": s2.state.value, "confidence": s2.confidence},
            "after_recovery": {"state": s3.state.value, "confidence": s3.confidence},
        },
        "viture_stub_sample": {
            "state": sv.state.value,
            "frame_sensor": sv.frame_sensor,
            "pos_ros_rep103": list(sv.position_m),
            "quat_ros_rep103": list(sv.orientation_xyzw),
        },
    }
    out_path = OUT_DIR / "exp5_results.json"
    out_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    print(f"[exp5] Guardado {out_path}")
    print("[exp5] Paralaje estéreo L1..L5 (px):", stereo["stereo_parallax_line1_to_line5_px"])
    print("[exp5] Ciclo de vida ArUcoProvider:", payload["aruco_provider_lifecycle"])
    print("[exp5] VitureStub pos ROS:", payload["viture_stub_sample"]["pos_ros_rep103"])


if __name__ == "__main__":
    main()

"""Puente geométrico y semántico entre nav_msgs/OccupancyGrid y anda_ar_algorithm."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Dict, Optional

from nav_msgs.msg import OccupancyGrid
import numpy as np

from anda_ar_algorithm import Celda, Linea, Pose
from anda_ar_lines.corredor_plano import LineaMundo


class OccupancyGridAdapter:
    """Adapta `OccupancyGrid` (0.05 m) al protocolo `MapaEntorno` de `anda_ar_algorithm`."""

    def __init__(
        self,
        grid_2d: np.ndarray,
        resolution_m: float,
        origin_x: float,
        origin_y: float,
        origin_yaw_rad: float = 0.0,
        occupied_threshold: int = 65,
    ) -> None:
        arr = np.asarray(grid_2d, dtype=np.int8)
        if arr.ndim != 2:
            arr = np.empty((0, 0), dtype=np.int8)
        self.grid_2d = arr
        self.rows, self.cols = arr.shape
        self.resolution_m = max(1e-4, float(resolution_m))
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)
        self.origin_yaw_rad = float(origin_yaw_rad)
        self.occupied_threshold = int(occupied_threshold)

        self._free_mask = self.grid_2d == 0
        self._occ_mask = self.grid_2d >= self.occupied_threshold
        self._has_rotation = abs(self.origin_yaw_rad) > 1e-9
        self._cos_neg = math.cos(-self.origin_yaw_rad)
        self._sin_neg = math.sin(-self.origin_yaw_rad)

    @classmethod
    def from_ros_msg(
        cls,
        msg: OccupancyGrid,
        occupied_threshold: int = 65,
    ) -> OccupancyGridAdapter:
        """Construye un adaptador inmutable a partir de un mensaje `OccupancyGrid`."""
        width = int(msg.info.width)
        height = int(msg.info.height)
        res = float(msg.info.resolution)
        ox = float(msg.info.origin.position.x)
        oy = float(msg.info.origin.position.y)

        q = msg.info.origin.orientation
        qx, qy, qz, qw = float(q.x), float(q.y), float(q.z), float(q.w)
        q_norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
        if q_norm > 1e-9:
            qx, qy, qz, qw = qx / q_norm, qy / q_norm, qz / q_norm, qw / q_norm
            yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
        else:
            yaw = 0.0

        if width <= 0 or height <= 0 or res <= 0.0 or len(msg.data) != width * height:
            return cls(
                grid_2d=np.empty((0, 0), dtype=np.int8),
                resolution_m=res if res > 0.0 else 0.05,
                origin_x=ox,
                origin_y=oy,
                origin_yaw_rad=yaw,
                occupied_threshold=occupied_threshold,
            )

        grid_2d = np.asarray(msg.data, dtype=np.int8).reshape((height, width))
        return cls(
            grid_2d=grid_2d,
            resolution_m=res,
            origin_x=ox,
            origin_y=oy,
            origin_yaw_rad=yaw,
            occupied_threshold=occupied_threshold,
        )

    def clasificar(
        self,
        centros_xy: np.ndarray,
        avance_xy: np.ndarray,
        largo_m: float,
        ancho_m: float,
    ) -> np.ndarray:
        """Clasifica rectángulos rotados en XY evaluando todas las subceldas de ocupación.

        Reglas estrictas:
        - `Celda.OCUPADA` (100): si cualquier muestra cae en celda `>= occupied_threshold` (90/95/100).
        - `Celda.LIBRE` (0): si todas las muestras están dentro del mapa y en celdas `0` (libre confirmado).
        - `Celda.DESCONOCIDA` (-1): si alguna muestra cae en desconocido (-1), ocluido (50),
          incierto o fuera de los límites del mapa.
        """
        largo = float(largo_m)
        ancho = float(ancho_m)
        if largo <= 0.0 or ancho <= 0.0:
            raise ValueError("largo_m y ancho_m deben ser positivos.")

        centros = np.asarray(centros_xy, dtype=np.float64)
        if centros.ndim == 0 or centros.shape[-1] != 2:
            raise ValueError(f"Se esperaba centros_xy con última dimensión 2, recibido {centros.shape}.")
        out_shape = centros.shape[:-1]

        if self.rows == 0 or self.cols == 0:
            return np.full(out_shape, int(Celda.DESCONOCIDA), dtype=np.int8)

        adv = np.asarray(avance_xy, dtype=np.float64).reshape(-1)[:2]
        norm = float(np.linalg.norm(adv))
        if norm <= 1e-9 or not np.all(np.isfinite(adv)):
            raise ValueError("avance_xy debe ser un vector 2D no nulo y finito.")
        fwd = adv / norm
        lat = np.array([-fwd[1], fwd[0]], dtype=np.float64)

        step = self.resolution_m * 0.65
        eps = min(1e-4, 0.01 * min(largo, ancho, self.resolution_m))
        n_l = max(2, int(math.ceil(largo / step)) + 1)
        n_w = max(2, int(math.ceil(ancho / step)) + 1)

        u = np.linspace(-0.5 * largo + eps, 0.5 * largo - eps, n_l)
        v = np.linspace(-0.5 * ancho + eps, 0.5 * ancho - eps, n_w)
        uu, vv = np.meshgrid(u, v, indexing="ij")
        offsets = uu.ravel()[:, None] * fwd[None, :] + vv.ravel()[:, None] * lat[None, :]

        flat_centers = centros.reshape(-1, 2)
        if len(flat_centers) == 0:
            return np.empty(out_shape, dtype=np.int8)

        pts = flat_centers[:, None, :] + offsets[None, :, :]
        dx = pts[..., 0] - self.origin_x
        dy = pts[..., 1] - self.origin_y
        if self._has_rotation:
            mx = self._cos_neg * dx - self._sin_neg * dy
            my = self._sin_neg * dx + self._cos_neg * dy
        else:
            mx = dx
            my = dy

        ix = np.floor(mx / self.resolution_m).astype(np.int64)
        iy = np.floor(my / self.resolution_m).astype(np.int64)
        in_bounds = (ix >= 0) & (ix < self.cols) & (iy >= 0) & (iy < self.rows)

        ix_c = np.clip(ix, 0, self.cols - 1)
        iy_c = np.clip(iy, 0, self.rows - 1)

        any_occ = np.any(in_bounds & self._occ_mask[iy_c, ix_c], axis=1)
        all_free = np.all(in_bounds & self._free_mask[iy_c, ix_c], axis=1)

        res = np.full(len(flat_centers), int(Celda.DESCONOCIDA), dtype=np.int8)
        res[all_free] = int(Celda.LIBRE)
        res[any_occ] = int(Celda.OCUPADA)
        return res.reshape(out_shape)

    def state_summary(self) -> Dict[str, float | int]:
        """Devuelve conteos por estado del `OccupancyGrid` y área libre confirmada."""
        if self.rows == 0 or self.cols == 0:
            return {
                "free": 0,
                "occluded": 0,
                "obstacle": 0,
                "wall": 0,
                "person": 0,
                "unknown": 0,
                "free_area_m2": 0.0,
            }
        g = self.grid_2d
        free_cnt = int(np.count_nonzero(g == 0))
        occ_cnt = int(np.count_nonzero((g > 0) & (g < self.occupied_threshold)))
        obs_cnt = int(np.count_nonzero((g >= self.occupied_threshold) & (g < 95)))
        wall_cnt = int(np.count_nonzero(g == 95))
        per_cnt = int(np.count_nonzero(g >= 100))
        unk_cnt = int(np.count_nonzero(g < 0))
        area = round(free_cnt * (self.resolution_m * self.resolution_m), 4)
        return {
            "free": free_cnt,
            "occluded": occ_cnt,
            "obstacle": obs_cnt,
            "wall": wall_cnt,
            "person": per_cnt,
            "unknown": unk_cnt,
            "free_area_m2": area,
        }


@dataclass(frozen=True)
class FlatSurfaceAdapter:
    """Superficie plana a altura constante `Z = ground_plane_z` compatible con `Superficie`."""

    ground_plane_z: float = 0.0

    def altura(self, xy: np.ndarray) -> np.ndarray:
        """Devuelve la cota Z del plano del suelo con la forma `xy.shape[:-1]`."""
        pts = np.asarray(xy, dtype=np.float64)
        return np.full(pts.shape[:-1], float(self.ground_plane_z), dtype=np.float64)


def extract_camera_pose(
    T_world_cam: np.ndarray,
    frame_id: str,
    stamp_s: float,
    valid: bool = True,
) -> Pose:
    """Convierte `T_world_cam` (4x4 SE(3)) en `anda_ar_algorithm.Pose`.

    Cuando la cámara mira casi verticalmente al suelo (`||fwd[:2]|| < 0.15`), usa
    la proyección horizontal del eje superior de la imagen (`-R[:, 1]`) para evitar
    giros erráticos de rumbo, manteniendo coherencia con `camera_forward_xy`.
    """
    T = np.asarray(T_world_cam, dtype=np.float64)
    pos = (float(T[0, 3]), float(T[1, 3]), float(T[2, 3]))
    R = T[:3, :3]
    fwd = R[:, 2].copy()
    horiz_norm = float(math.hypot(fwd[0], fwd[1]))
    if horiz_norm < 0.15:
        up_cam_xy = -R[:2, 1]
        up_norm = float(math.hypot(up_cam_xy[0], up_cam_xy[1]))
        if up_norm > 1e-6:
            fwd[0] = float(up_cam_xy[0] / up_norm)
            fwd[1] = float(up_cam_xy[1] / up_norm)
    frente = (float(fwd[0]), float(fwd[1]), float(fwd[2]))
    return Pose(marco=str(frame_id), sello_s=float(stamp_s), posicion=pos, frente=frente, valida=bool(valid))


def linea_to_linea_mundo(linea: Linea) -> Optional[LineaMundo]:
    """Convierte `anda_ar_algorithm.Linea` a `LineaMundo` rectangular para proyección 3D."""
    p0 = np.asarray(linea.extremos[0], dtype=np.float64).reshape(3)
    p1 = np.asarray(linea.extremos[1], dtype=np.float64).reshape(3)
    if not (np.all(np.isfinite(p0)) and np.all(np.isfinite(p1))):
        return None
    seg_xy = p1[:2] - p0[:2]
    seg_len = float(np.linalg.norm(seg_xy))
    if seg_len < 1e-6:
        return None
    lat_unit = seg_xy / seg_len
    perp = np.array([-lat_unit[1], lat_unit[0], 0.0], dtype=np.float64)
    half_g = 0.5 * float(linea.grosor_m)
    esquinas = np.array(
        [
            p0 - half_g * perp,
            p1 - half_g * perp,
            p1 + half_g * perp,
            p0 + half_g * perp,
        ],
        dtype=np.float64,
    )
    return LineaMundo(
        id=int(linea.id),
        inicio=p0,
        fin=p1,
        grosor_m=float(linea.grosor_m),
        esquinas_mundo=esquinas,
        opacidad=float(linea.opacidad),
    )

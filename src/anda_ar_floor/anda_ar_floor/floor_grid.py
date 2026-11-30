"""Rejilla métrica local anclada en el marco del mundo para las regiones de suelo observadas."""

from __future__ import annotations

from collections import deque
import math
from typing import Deque, Optional, Tuple

import numpy as np


class MetricFloorGrid:
    """Acumulador métrico 2D de suelo observado vs. regiones desconocidas en `world_frame`."""

    def __init__(
        self,
        width_m: float = 6.0,
        height_m: float = 6.0,
        resolution_m: float = 0.05,
        origin_x: float = -3.0,
        origin_y: float = -2.0,
        min_confirm_hits: int = 2,
        min_pixels_per_cell: int = 1,
        max_cell_hits: int = 20,
        max_trail_points: int = 200,
    ) -> None:
        if resolution_m <= 0.0:
            raise ValueError("resolution_m debe ser positivo.")
        if width_m <= 0.0 or height_m <= 0.0:
            raise ValueError("width_m y height_m deben ser positivos.")

        self.resolution_m = float(resolution_m)
        self.cols = max(1, int(round(float(width_m) / self.resolution_m)))
        self.rows = max(1, int(round(float(height_m) / self.resolution_m)))
        self.width_m = self.cols * self.resolution_m
        self.height_m = self.rows * self.resolution_m
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)
        self.min_confirm_hits = max(1, int(min_confirm_hits))
        self.min_pixels_per_cell = max(1, int(min_pixels_per_cell))
        self.max_cell_hits = max(self.min_confirm_hits, int(max_cell_hits))
        self.cell_area_m2 = self.resolution_m * self.resolution_m

        self.hit_counts = np.zeros((self.rows, self.cols), dtype=np.uint16)
        self.last_seen_mask = np.zeros((self.rows, self.cols), dtype=bool)
        self.camera_trail: Deque[Tuple[float, float]] = deque(maxlen=max(1, int(max_trail_points)))

    def reset(self) -> None:
        """Reinicia toda la rejilla a estado desconocido y borra la trayectoria."""
        self.hit_counts.fill(0)
        self.last_seen_mask.fill(False)
        self.camera_trail.clear()

    def clear_last_seen(self) -> None:
        """Limpia la huella instantánea del último fotograma manteniendo el mapa acumulado."""
        self.last_seen_mask.fill(False)

    def record_camera_position(self, x_m: float, y_m: float, min_step_m: float = 0.02) -> None:
        """Agrega la posición de la cámara a la trayectoria si se desplazó al menos `min_step_m`."""
        pt = (float(x_m), float(y_m))
        if not self.camera_trail:
            self.camera_trail.append(pt)
            return
        last_x, last_y = self.camera_trail[-1]
        if math.hypot(pt[0] - last_x, pt[1] - last_y) >= float(min_step_m):
            self.camera_trail.append(pt)

    def update(self, points_xyz: np.ndarray) -> Tuple[int, int]:
        """Rasteriza puntos 3D del suelo en celdas métricas y actualiza confirmaciones."""
        self.last_seen_mask.fill(False)
        if points_xyz is None or len(points_xyz) == 0:
            return 0, 0

        pts = np.asarray(points_xyz, dtype=np.float64)
        ix = np.floor((pts[:, 0] - self.origin_x) / self.resolution_m).astype(np.int64)
        iy = np.floor((pts[:, 1] - self.origin_y) / self.resolution_m).astype(np.int64)
        in_bounds = (ix >= 0) & (ix < self.cols) & (iy >= 0) & (iy < self.rows)
        in_bounds_count = int(np.count_nonzero(in_bounds))
        if in_bounds_count == 0:
            return 0, 0

        lin = iy[in_bounds] * self.cols + ix[in_bounds]
        counts = np.bincount(lin, minlength=self.rows * self.cols).reshape(self.rows, self.cols)
        observed = counts >= self.min_pixels_per_cell
        observed_count = int(np.count_nonzero(observed))
        if observed_count == 0:
            return in_bounds_count, 0

        self.last_seen_mask = observed
        updated = self.hit_counts[observed].astype(np.int32) + 1
        self.hit_counts[observed] = np.minimum(updated, self.max_cell_hits).astype(np.uint16)
        return in_bounds_count, observed_count

    def confirmed_floor_mask(self) -> np.ndarray:
        """Máscara booleana (rows, cols) de celdas de suelo confirmadas."""
        return self.hit_counts >= self.min_confirm_hits

    def confirmed_cell_count(self) -> int:
        return int(np.count_nonzero(self.hit_counts >= self.min_confirm_hits))

    def current_cell_count(self) -> int:
        return int(np.count_nonzero(self.last_seen_mask))

    def confirmed_area_m2(self) -> float:
        return self.confirmed_cell_count() * self.cell_area_m2

    def current_area_m2(self) -> float:
        return self.current_cell_count() * self.cell_area_m2

    def unknown_ratio(self) -> float:
        total = self.rows * self.cols
        return float(total - self.confirmed_cell_count()) / float(total)

    def to_occupancy_grid_data(self) -> list[int]:
        """Exporta `OccupancyGrid.data` (`-1` desconocido, `0` suelo observado confirmado)."""
        occ = np.full((self.rows, self.cols), -1, dtype=np.int8)
        occ[self.confirmed_floor_mask()] = 0
        return occ.ravel().tolist()

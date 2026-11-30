"""Rejilla métrica dinámica de ocupación, obstáculos, oclusión e incertidumbre."""

from __future__ import annotations

from collections import deque
import math
from typing import Deque, Dict, Optional, Tuple

import numpy as np

from anda_ar_occupancy.observations import (
    CLASS_OBSTACLE,
    CLASS_PERSON,
    CLASS_WALL,
    OccupancyObservation,
    STATE_FREE,
    STATE_OBSTACLE_CONTACT,
    STATE_OCCLUDED,
    STATE_PERSON_CONTACT,
    STATE_TO_OCCUPANCY_LUT,
    STATE_UNKNOWN,
    STATE_WALL_CONTACT,
)


class DynamicOccupancyGrid:
    """Mapa métrico 2D con evidencia temporal, oclusión explícita y recuperación dinámica."""

    def __init__(
        self,
        width_m: float = 6.0,
        height_m: float = 6.0,
        resolution_m: float = 0.05,
        origin_x: float = -3.0,
        origin_y: float = -2.0,
        min_pixels_per_cell: int = 1,
        max_evidence: float = 6.0,
        min_free_confirm: float = 2.0,
        min_obstacle_confirm: float = 2.0,
        min_person_confirm: float = 2.0,
        min_wall_confirm: float = 2.0,
        floor_hit_weight: float = 1.0,
        obstacle_hit_weight: float = 1.25,
        person_hit_weight: float = 1.5,
        wall_hit_weight: float = 1.0,
        min_occlude_hits: int = 2,
        occlude_free_penalty: float = 4.5,
        min_unknown_degrade_hits: int = 3,
        unknown_free_penalty: float = 2.0,
        floor_clear_person_penalty: float = 2.5,
        floor_clear_obstacle_penalty: float = 2.0,
        floor_clear_wall_penalty: float = 1.0,
        person_ttl_s: float = 6.0,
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
        self.cell_area_m2 = self.resolution_m * self.resolution_m

        self.min_pixels_per_cell = max(1, int(min_pixels_per_cell))
        self.max_evidence = max(1.0, float(max_evidence))
        self.min_free_confirm = max(0.5, float(min_free_confirm))
        self.min_obstacle_confirm = max(0.5, float(min_obstacle_confirm))
        self.min_person_confirm = max(0.5, float(min_person_confirm))
        self.min_wall_confirm = max(0.5, float(min_wall_confirm))

        self.floor_hit_weight = max(0.1, float(floor_hit_weight))
        self.obstacle_hit_weight = max(0.1, float(obstacle_hit_weight))
        self.person_hit_weight = max(0.1, float(person_hit_weight))
        self.wall_hit_weight = max(0.1, float(wall_hit_weight))

        self.min_occlude_hits = max(1, int(min_occlude_hits))
        self.occlude_free_penalty = max(0.0, float(occlude_free_penalty))
        self.min_unknown_degrade_hits = max(1, int(min_unknown_degrade_hits))
        self.unknown_free_penalty = max(0.0, float(unknown_free_penalty))

        self.floor_clear_person_penalty = max(0.0, float(floor_clear_person_penalty))
        self.floor_clear_obstacle_penalty = max(0.0, float(floor_clear_obstacle_penalty))
        self.floor_clear_wall_penalty = max(0.0, float(floor_clear_wall_penalty))
        self.person_ttl_s = max(0.5, float(person_ttl_s))

        xs = self.origin_x + (np.arange(self.cols, dtype=np.float64) + 0.5) * self.resolution_m
        ys = self.origin_y + (np.arange(self.rows, dtype=np.float64) + 0.5) * self.resolution_m
        gx, gy = np.meshgrid(xs, ys)
        self.cell_centers_xy = np.stack([gx, gy], axis=2)

        self.free_evidence = np.zeros((self.rows, self.cols), dtype=np.float32)
        self.obstacle_evidence = np.zeros((self.rows, self.cols), dtype=np.float32)
        self.person_evidence = np.zeros((self.rows, self.cols), dtype=np.float32)
        self.wall_evidence = np.zeros((self.rows, self.cols), dtype=np.float32)
        self.occluded_hits = np.zeros((self.rows, self.cols), dtype=np.uint16)
        self.unknown_hits = np.zeros((self.rows, self.cols), dtype=np.uint16)
        self.ever_floor = np.zeros((self.rows, self.cols), dtype=bool)
        self.state_grid = np.full((self.rows, self.cols), STATE_UNKNOWN, dtype=np.uint8)
        self.last_person_mono = np.full((self.rows, self.cols), -1.0, dtype=np.float64)

        self.last_floor_mask = np.zeros((self.rows, self.cols), dtype=bool)
        self.last_contact_class = np.zeros((self.rows, self.cols), dtype=np.uint8)
        self.last_occluded_mask = np.zeros((self.rows, self.cols), dtype=bool)

        self.camera_trail: Deque[Tuple[float, float]] = deque(maxlen=max(1, int(max_trail_points)))
        self.floor_invalidated_total: int = 0
        self.floor_recovered_total: int = 0
        self.person_expired_total: int = 0

    def reset(self) -> None:
        """Reinicia toda la rejilla a estado desconocido y borra contadores y trayectoria."""
        self.free_evidence.fill(0.0)
        self.obstacle_evidence.fill(0.0)
        self.person_evidence.fill(0.0)
        self.wall_evidence.fill(0.0)
        self.occluded_hits.fill(0)
        self.unknown_hits.fill(0)
        self.ever_floor.fill(False)
        self.state_grid.fill(STATE_UNKNOWN)
        self.last_person_mono.fill(-1.0)
        self.clear_last_seen()
        self.camera_trail.clear()
        self.floor_invalidated_total = 0
        self.floor_recovered_total = 0
        self.person_expired_total = 0

    def clear_last_seen(self) -> None:
        """Limpia la huella instantánea del último fotograma manteniendo el mapa acumulado."""
        self.last_floor_mask.fill(False)
        self.last_contact_class.fill(0)
        self.last_occluded_mask.fill(False)

    def record_camera_position(self, x_m: float, y_m: float, min_step_m: float = 0.02) -> None:
        """Agrega la posición de la cámara a la trayectoria si se desplazó al menos `min_step_m`."""
        pt = (float(x_m), float(y_m))
        if not self.camera_trail:
            self.camera_trail.append(pt)
            return
        last_x, last_y = self.camera_trail[-1]
        if math.hypot(pt[0] - last_x, pt[1] - last_y) >= float(min_step_m):
            self.camera_trail.append(pt)

    def active_cells_mask(self) -> np.ndarray:
        """Celdas con estado previo o evidencia distinta de desconocido total."""
        return (
            (self.state_grid != STATE_UNKNOWN)
            | (self.free_evidence > 0.0)
            | (self.obstacle_evidence > 0.0)
            | (self.person_evidence > 0.0)
            | (self.wall_evidence > 0.0)
            | self.ever_floor
        )

    def _rasterize_points(self, points_xyz: Optional[np.ndarray], min_hits: int = 1) -> np.ndarray:
        mask = np.zeros((self.rows, self.cols), dtype=bool)
        if points_xyz is None or len(points_xyz) == 0:
            return mask
        pts = np.asarray(points_xyz, dtype=np.float64)
        ix = np.floor((pts[:, 0] - self.origin_x) / self.resolution_m).astype(np.int64)
        iy = np.floor((pts[:, 1] - self.origin_y) / self.resolution_m).astype(np.int64)
        in_bounds = (ix >= 0) & (ix < self.cols) & (iy >= 0) & (iy < self.rows)
        if not np.any(in_bounds):
            return mask
        lin = iy[in_bounds] * self.cols + ix[in_bounds]
        counts = np.bincount(lin, minlength=self.rows * self.cols).reshape(self.rows, self.cols)
        return counts >= max(1, int(min_hits))

    def _expire_persons_only(self, now_mono: float) -> bool:
        """Caduca evidencia de personas antiguas sin liberar automáticamente las celdas."""
        active_per = (self.person_evidence > 0.0) & (self.last_person_mono >= 0.0)
        if not np.any(active_per):
            return False
        expired = active_per & ((float(now_mono) - self.last_person_mono) > self.person_ttl_s)
        if not np.any(expired):
            return False
        self.person_evidence[expired] = 0.0
        self.last_person_mono[expired] = -1.0
        self.person_expired_total += int(np.count_nonzero(expired))
        return True

    def decay_dynamic_contacts(self, now_mono: float) -> bool:
        """Aplica TTL temporal sobre personas; devuelve True si cambió el mapa."""
        prev_state = self.state_grid.copy()
        if not self._expire_persons_only(now_mono):
            return False
        self._recompute_states(prev_state)
        return not np.array_equal(prev_state, self.state_grid)

    def _recompute_states(self, prev_state: np.ndarray) -> None:
        prev_ever_floor = self.ever_floor.copy()

        has_per = (self.person_evidence >= self.min_person_confirm) & (self.person_evidence > self.free_evidence)
        has_obs = (self.obstacle_evidence >= self.min_obstacle_confirm) & (self.obstacle_evidence > self.free_evidence)
        has_wall = (self.wall_evidence >= self.min_wall_confirm) & (self.wall_evidence > self.free_evidence)

        new_state = np.full((self.rows, self.cols), STATE_UNKNOWN, dtype=np.uint8)

        # Prioridad de seguridad en contactos: persona > obstáculo > pared.
        contact_mask = has_per | has_obs | has_wall
        if np.any(contact_mask):
            # Cuando compiten varios tipos de contacto en la misma celda, gana el de mayor evidencia
            # con desempate estricto PERSON > OBSTACLE > WALL.
            per_score = np.where(has_per, self.person_evidence, -1.0)
            obs_score = np.where(has_obs, self.obstacle_evidence, -1.0)
            wall_score = np.where(has_wall, self.wall_evidence, -1.0)

            win_wall = has_wall & (wall_score > obs_score) & (wall_score > per_score)
            win_obs = has_obs & (obs_score >= wall_score) & (obs_score > per_score)
            win_per = has_per & (per_score >= obs_score) & (per_score >= wall_score)

            new_state[win_wall] = STATE_WALL_CONTACT
            new_state[win_obs] = STATE_OBSTACLE_CONTACT
            new_state[win_per] = STATE_PERSON_CONTACT

        non_contact = ~contact_mask
        is_free = (
            non_contact
            & (self.free_evidence >= self.min_free_confirm)
            & (self.occluded_hits < self.min_occlude_hits)
        )
        new_state[is_free] = STATE_FREE
        self.ever_floor[is_free] = True

        was_dyn = (
            (prev_state == STATE_FREE)
            | (prev_state == STATE_OCCLUDED)
            | (prev_state == STATE_PERSON_CONTACT)
            | (prev_state == STATE_OBSTACLE_CONTACT)
        )
        is_occluded = (
            non_contact
            & (~is_free)
            & self.ever_floor
            & (
                (self.occluded_hits >= self.min_occlude_hits)
                | (self.unknown_hits >= self.min_unknown_degrade_hits)
                | was_dyn
            )
        )
        new_state[is_occluded] = STATE_OCCLUDED

        self.state_grid = new_state
        self.floor_invalidated_total += int(
            np.count_nonzero((prev_state == STATE_FREE) & (new_state != STATE_FREE))
        )
        self.floor_recovered_total += int(
            np.count_nonzero((prev_state != STATE_FREE) & (new_state == STATE_FREE) & prev_ever_floor)
        )

    def update(self, obs: OccupancyObservation) -> Dict[str, int]:
        """Integra una observación métrica unificada actualizando estados dinámicamente."""
        self.clear_last_seen()
        prev_state = self.state_grid.copy()

        floor_pts_mask = self._rasterize_points(obs.floor_points_xyz, min_hits=self.min_pixels_per_cell)
        wall_obs = self._rasterize_points(obs.wall_contact_xyz, min_hits=1)
        obstacle_obs = self._rasterize_points(obs.obstacle_contact_xyz, min_hits=1)
        person_obs = self._rasterize_points(obs.person_contact_xyz, min_hits=1)
        depth_occ_obs = self._rasterize_points(obs.depth_occupied_xyz, min_hits=1)
        depth_free_obs = self._rasterize_points(obs.depth_free_xyz, min_hits=1)

        any_contact = wall_obs | obstacle_obs | person_obs | depth_occ_obs
        vis_floor = (
            np.asarray(obs.visible_floor_mask, dtype=bool)
            if obs.visible_floor_mask is not None
            else np.zeros((self.rows, self.cols), dtype=bool)
        )
        occ_class = (
            np.asarray(obs.occluded_class_grid, dtype=np.uint8)
            if obs.occluded_class_grid is not None
            else np.zeros((self.rows, self.cols), dtype=np.uint8)
        )
        vis_unk = (
            np.asarray(obs.visible_unknown_mask, dtype=bool)
            if obs.visible_unknown_mask is not None
            else np.zeros((self.rows, self.cols), dtype=bool)
        )

        # Suelo observado en el fotograma actual (priorizando seguridad si hubo contacto).
        floor_obs = (floor_pts_mask | depth_free_obs | vis_floor) & (~any_contact)
        occ_only = (occ_class > 0) & (~any_contact)
        unk_only = vis_unk & (~any_contact) & (~occ_only) & (~floor_obs)
        clean_floor = floor_obs & (~occ_only)

        # 1) Contactos en suelo (persona, obstáculo, pared y profundidad futura).
        if np.any(person_obs):
            self.person_evidence[person_obs] = np.minimum(
                self.max_evidence, self.person_evidence[person_obs] + self.person_hit_weight
            )
            self.last_person_mono[person_obs] = float(obs.arrival_mono)
            updated_occ = self.occluded_hits[person_obs].astype(np.int32) + 1
            self.occluded_hits[person_obs] = np.minimum(updated_occ, 1000).astype(np.uint16)
            self.unknown_hits[person_obs] = 0

        occ_static_obs = obstacle_obs | depth_occ_obs
        if np.any(occ_static_obs):
            weight = np.where(depth_occ_obs, max(2.0, self.obstacle_hit_weight), self.obstacle_hit_weight)
            self.obstacle_evidence[occ_static_obs] = np.minimum(
                self.max_evidence, self.obstacle_evidence[occ_static_obs] + weight[occ_static_obs]
            )
            updated_occ = self.occluded_hits[occ_static_obs].astype(np.int32) + 1
            self.occluded_hits[occ_static_obs] = np.minimum(updated_occ, 1000).astype(np.uint16)
            self.unknown_hits[occ_static_obs] = 0

        if np.any(wall_obs):
            self.wall_evidence[wall_obs] = np.minimum(
                self.max_evidence, self.wall_evidence[wall_obs] + self.wall_hit_weight
            )
            updated_occ = self.occluded_hits[wall_obs].astype(np.int32) + 1
            self.occluded_hits[wall_obs] = np.minimum(updated_occ, 1000).astype(np.uint16)
            self.unknown_hits[wall_obs] = 0

        # 2) Oclusión visual sin contacto directo: degrada suelo libre, sin inventar obstáculo métrico.
        if np.any(occ_only):
            updated_occ = self.occluded_hits[occ_only].astype(np.int32) + 1
            self.occluded_hits[occ_only] = np.minimum(updated_occ, 1000).astype(np.uint16)
            self.unknown_hits[occ_only] = 0

        # Penalizar evidencia libre solo cuando la oclusión/contacto se sostiene >= min_occlude_hits
        # (inmunidad frente a ruido aislado de 1 fotograma).
        confirmed_occ = (any_contact | occ_only) & (self.occluded_hits >= self.min_occlude_hits)
        if np.any(confirmed_occ):
            self.free_evidence[confirmed_occ] = np.maximum(
                0.0, self.free_evidence[confirmed_occ] - self.occlude_free_penalty
            )

        # 3) Baja confianza (unknown) dentro del FOV: degrada la certeza de suelo libre si persiste.
        if np.any(unk_only):
            updated_unk = self.unknown_hits[unk_only].astype(np.int32) + 1
            self.unknown_hits[unk_only] = np.minimum(updated_unk, 1000).astype(np.uint16)
            degrade_unk = unk_only & (self.unknown_hits >= self.min_unknown_degrade_hits)
            if np.any(degrade_unk):
                self.free_evidence[degrade_unk] = np.maximum(
                    0.0, self.free_evidence[degrade_unk] - self.unknown_free_penalty
                )

        # 4) Suelo despejado observado: confirma suelo libre y permite recuperación dinámica.
        if np.any(clean_floor):
            self.occluded_hits[clean_floor] = 0
            self.unknown_hits[clean_floor] = 0
            self.free_evidence[clean_floor] = np.minimum(
                self.max_evidence, self.free_evidence[clean_floor] + self.floor_hit_weight
            )
            self.person_evidence[clean_floor] = np.maximum(
                0.0, self.person_evidence[clean_floor] - self.floor_clear_person_penalty
            )
            self.obstacle_evidence[clean_floor] = np.maximum(
                0.0, self.obstacle_evidence[clean_floor] - self.floor_clear_obstacle_penalty
            )
            self.wall_evidence[clean_floor] = np.maximum(
                0.0, self.wall_evidence[clean_floor] - self.floor_clear_wall_penalty
            )

        self._expire_persons_only(obs.arrival_mono)
        self._recompute_states(prev_state)

        self.last_floor_mask = clean_floor
        self.last_occluded_mask = occ_only
        self.last_contact_class[wall_obs] = CLASS_WALL
        self.last_contact_class[obstacle_obs | depth_occ_obs] = CLASS_OBSTACLE
        self.last_contact_class[person_obs] = CLASS_PERSON

        return {
            "floor_cells_frame": int(np.count_nonzero(clean_floor)),
            "occluded_cells_frame": int(np.count_nonzero(occ_only)),
            "wall_cells_frame": int(np.count_nonzero(wall_obs)),
            "obstacle_cells_frame": int(np.count_nonzero(obstacle_obs | depth_occ_obs)),
            "person_cells_frame": int(np.count_nonzero(person_obs)),
        }

    def state_counts(self) -> Dict[int, int]:
        """Devuelve el número de celdas en cada estado STATE_*."""
        counts = np.bincount(self.state_grid.ravel(), minlength=6)
        return {idx: int(counts[idx]) for idx in range(6)}

    def area_by_state_m2(self) -> Dict[int, float]:
        """Devuelve el área métrica en m² para cada estado STATE_*."""
        counts = self.state_counts()
        return {idx: round(cnt * self.cell_area_m2, 4) for idx, cnt in counts.items()}

    def unknown_ratio(self) -> float:
        total = self.rows * self.cols
        unknown_cnt = int(np.count_nonzero(self.state_grid == STATE_UNKNOWN))
        return float(unknown_cnt) / float(total)

    def to_occupancy_grid_data(self) -> list[int]:
        """Exporta `OccupancyGrid.data` con valores {-1, 0, 50, 90, 95, 100}."""
        occ = STATE_TO_OCCUPANCY_LUT[self.state_grid]
        return occ.ravel().tolist()

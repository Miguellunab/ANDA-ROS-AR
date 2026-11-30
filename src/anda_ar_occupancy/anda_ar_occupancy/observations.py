"""Contratos de observación y estados de ocupación desacoplados del sensor para ANDA."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Optional

import numpy as np

# IDs de entrada en /anda/semantic_mask (compatibles con anda_ar_perception.taxonomy).
CLASS_UNKNOWN = 0
CLASS_FLOOR = 1
CLASS_WALL = 2
CLASS_OBSTACLE = 3
CLASS_PERSON = 4

# Estados internos de celda en DynamicOccupancyGrid.
STATE_UNKNOWN = 0
STATE_FREE = 1
STATE_OCCLUDED = 2
STATE_OBSTACLE_CONTACT = 3
STATE_WALL_CONTACT = 4
STATE_PERSON_CONTACT = 5

ALL_CELL_STATES = (
    STATE_UNKNOWN,
    STATE_FREE,
    STATE_OCCLUDED,
    STATE_OBSTACLE_CONTACT,
    STATE_WALL_CONTACT,
    STATE_PERSON_CONTACT,
)

STATE_KEYS: Dict[int, str] = {
    STATE_UNKNOWN: "unknown",
    STATE_FREE: "free",
    STATE_OCCLUDED: "occluded",
    STATE_OBSTACLE_CONTACT: "obstacle_contact",
    STATE_WALL_CONTACT: "wall_contact",
    STATE_PERSON_CONTACT: "person_contact",
}

# Codificación estándar nav_msgs/OccupancyGrid (int8):
# -1: desconocido (jamás suelo libre)
#  0: suelo libre confirmado y vigente
# 50: ocluido/incierto (antiguo suelo ahora tapado o degradado; no disponible)
# 90: contacto en suelo de mueble/obstáculo
# 95: contacto en suelo de pared
# 100: contacto en suelo de persona (obstáculo dinámico)
STATE_TO_OCCUPANCY_VALUE: Dict[int, int] = {
    STATE_UNKNOWN: -1,
    STATE_FREE: 0,
    STATE_OCCLUDED: 50,
    STATE_OBSTACLE_CONTACT: 90,
    STATE_WALL_CONTACT: 95,
    STATE_PERSON_CONTACT: 100,
}

# Tabla vectorial indexada por STATE_* (0..5) -> valor OccupancyGrid int8.
STATE_TO_OCCUPANCY_LUT = np.array(
    [
        STATE_TO_OCCUPANCY_VALUE[STATE_UNKNOWN],
        STATE_TO_OCCUPANCY_VALUE[STATE_FREE],
        STATE_TO_OCCUPANCY_VALUE[STATE_OCCLUDED],
        STATE_TO_OCCUPANCY_VALUE[STATE_OBSTACLE_CONTACT],
        STATE_TO_OCCUPANCY_VALUE[STATE_WALL_CONTACT],
        STATE_TO_OCCUPANCY_VALUE[STATE_PERSON_CONTACT],
    ],
    dtype=np.int8,
)


@dataclass(frozen=True)
class OccupancyObservation:
    """Observación métrica unificada de ocupación en world_frame.

    Diseñada para recibir observaciones monoculares (suelo plano + contactos
    en suelo + visibilidad/oclusión por reproyección) y ampliar en fases futuras
    con puntos 3D de profundidad real (`depth_occupied_xyz`, `depth_free_xyz`)
    sin modificar `DynamicOccupancyGrid`.
    """

    stamp_ns: int
    arrival_mono: float
    source: str = "monocular_semantic"
    floor_points_xyz: np.ndarray = None  # type: ignore[assignment]
    wall_contact_xyz: np.ndarray = None  # type: ignore[assignment]
    obstacle_contact_xyz: np.ndarray = None  # type: ignore[assignment]
    person_contact_xyz: np.ndarray = None  # type: ignore[assignment]
    visible_floor_mask: Optional[np.ndarray] = None
    occluded_class_grid: Optional[np.ndarray] = None
    visible_unknown_mask: Optional[np.ndarray] = None
    depth_occupied_xyz: Optional[np.ndarray] = None
    depth_free_xyz: Optional[np.ndarray] = None

    def __post_init__(self) -> None:
        empty = np.empty((0, 3), dtype=np.float32)
        if self.floor_points_xyz is None:
            object.__setattr__(self, "floor_points_xyz", empty)
        if self.wall_contact_xyz is None:
            object.__setattr__(self, "wall_contact_xyz", empty)
        if self.obstacle_contact_xyz is None:
            object.__setattr__(self, "obstacle_contact_xyz", empty)
        if self.person_contact_xyz is None:
            object.__setattr__(self, "person_contact_xyz", empty)

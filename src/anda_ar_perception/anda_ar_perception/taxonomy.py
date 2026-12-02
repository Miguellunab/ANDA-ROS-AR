"""Taxonomía semántica de 5 clases de ANDA a partir de las 150 clases de ADE20K."""

from __future__ import annotations

import numpy as np

CLASS_UNKNOWN = 0
CLASS_FLOOR = 1
CLASS_WALL = 2
CLASS_OBSTACLE = 3
CLASS_PERSON = 4

NUM_ANDA_CLASSES = 5
NUM_ADE20K_CLASSES = 150

CLASS_KEYS = (
    "unknown",
    "floor",
    "wall",
    "obstacle",
    "person",
)

CLASS_LABELS_ES = (
    "Desconocido",
    "Suelo",
    "Pared",
    "Mueble/Obstaculo",
    "Persona",
)

# Colores RGB exactos solicitados para la visualización:
# Gris (0), Verde (1), Azul (2), Rojo (3), Amarillo (4).
CLASS_COLORS_RGB = np.array(
    [
        [128, 128, 128],
        [40, 210, 80],
        [50, 120, 240],
        [230, 55, 55],
        [245, 215, 40],
    ],
    dtype=np.uint8,
)

CLASS_COLORS_BGR = CLASS_COLORS_RGB[:, ::-1].copy()

# IDs de ADE20K (0..149) por superclase ANDA.
# Las escaleras/peldaños (53, 59, 96, 121) se clasifican como obstáculo (riesgo de caída), no suelo plano.
ADE20K_UNKNOWN_IDS = frozenset({
    2,    # sky
    5,    # ceiling
    16,   # mountain
    21,   # water
    26,   # sea
    60,   # river
    68,   # hill
    82,   # light
    85,   # chandelier
    109,  # swimming pool
    113,  # waterfall
    128,  # lake
    134,  # sconce
    149,  # flag
})

ADE20K_FLOOR_IDS = frozenset({
    3,    # floor
    6,    # road
    9,    # grass
    11,   # sidewalk
    13,   # earth
    28,   # rug
    29,   # field
    46,   # sand
    52,   # path
    54,   # runway
    91,   # dirt track
    94,   # land
})

ADE20K_WALL_IDS = frozenset({
    0,    # wall
    1,    # building
    8,    # windowpane
    14,   # door
    18,   # curtain
    22,   # painting
    25,   # house
    27,   # mirror
    48,   # skyscraper
    58,   # screen door
    63,   # blind
    79,   # hovel
    100,  # poster
    144,  # bulletin board
    145,  # shower
    148,  # clock
})

ADE20K_PERSON_IDS = frozenset({
    12,   # person
})

# Subconjuntos de riesgo para veto previo a la aceptación de suelo transitable
ADE20K_WATER_IDS = frozenset({
    21,   # water
    26,   # sea
    60,   # river
    109,  # swimming pool
    113,  # waterfall
    128,  # lake
})

ADE20K_ELEVATED_SURFACE_IDS = frozenset({
    15,   # table
    33,   # desk
    45,   # counter
    56,   # workbench
    64,   # coffee table
    70,   # countertop
    77,   # pool table
})

ADE20K_WATER_INDEX = np.array(sorted(ADE20K_WATER_IDS), dtype=np.int64)
ADE20K_ELEVATED_SURFACE_INDEX = np.array(sorted(ADE20K_ELEVATED_SURFACE_IDS), dtype=np.int64)
ADE20K_SAND_ID = 46
ADE20K_SAND_EARTH_INDEX = np.array([13, 46], dtype=np.int64)      # earth, sand
ADE20K_ROCK_MOUNTAIN_INDEX = np.array([16, 34], dtype=np.int64)  # mountain, rock


def build_ade20k_to_anda_lut() -> np.ndarray:
    """Construye la tabla de búsqueda (150,) mapeando todas las clases ADE20K (0..149) a 0..4."""
    overlaps = (
        (ADE20K_UNKNOWN_IDS & ADE20K_FLOOR_IDS)
        | (ADE20K_UNKNOWN_IDS & ADE20K_WALL_IDS)
        | (ADE20K_UNKNOWN_IDS & ADE20K_PERSON_IDS)
        | (ADE20K_FLOOR_IDS & ADE20K_WALL_IDS)
        | (ADE20K_FLOOR_IDS & ADE20K_PERSON_IDS)
        | (ADE20K_WALL_IDS & ADE20K_PERSON_IDS)
    )
    if overlaps:
        raise ValueError(f"Solapamiento en taxonomía ADE20K->ANDA: {sorted(overlaps)}")

    lut = np.full(NUM_ADE20K_CLASSES, CLASS_OBSTACLE, dtype=np.uint8)
    for idx in ADE20K_UNKNOWN_IDS:
        lut[idx] = CLASS_UNKNOWN
    for idx in ADE20K_FLOOR_IDS:
        lut[idx] = CLASS_FLOOR
    for idx in ADE20K_WALL_IDS:
        lut[idx] = CLASS_WALL
    for idx in ADE20K_PERSON_IDS:
        lut[idx] = CLASS_PERSON
    return lut


ADE20K_TO_ANDA_LUT = build_ade20k_to_anda_lut()


def build_superclass_matrix(lut: np.ndarray = ADE20K_TO_ANDA_LUT) -> np.ndarray:
    """Matriz binaria (5, 150) float32 para sumar probabilidades ADE20K por superclase ANDA."""
    mat = np.zeros((NUM_ANDA_CLASSES, NUM_ADE20K_CLASSES), dtype=np.float32)
    for ade_id, anda_id in enumerate(lut):
        mat[int(anda_id), ade_id] = 1.0
    return mat


SUPERCLASS_MATRIX = build_superclass_matrix()

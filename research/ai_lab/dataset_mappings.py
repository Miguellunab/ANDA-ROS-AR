"""Mapeos de taxonomía de datasets públicos (ADE20K, SUNRGBD-37, COCO-Stuff) hacia las 5 clases de ANDA."""

from __future__ import annotations

from pathlib import Path
import sys

import numpy as np

# Reutilizar la taxonomía exacta de producción sin duplicar definiciones.
_PERCEPTION_PKG_ROOT = Path(__file__).resolve().parents[2] / "src" / "anda_ar_perception"
if str(_PERCEPTION_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PERCEPTION_PKG_ROOT))

from anda_ar_perception.taxonomy import (  # noqa: E402
    ADE20K_TO_ANDA_LUT,
    CLASS_COLORS_BGR,
    CLASS_COLORS_RGB,
    CLASS_FLOOR,
    CLASS_KEYS,
    CLASS_LABELS_ES,
    CLASS_OBSTACLE,
    CLASS_PERSON,
    CLASS_UNKNOWN,
    CLASS_WALL,
    NUM_ADE20K_CLASSES,
    NUM_ANDA_CLASSES,
    SUPERCLASS_MATRIX,
)

IGNORE_LABEL = 255

# Clases 0-based en ADE20K correspondientes a escaleras / peldaños / escalera mecánica
ADE20K_STAIR_IDS_0BASED = frozenset({53, 59, 96, 121})

# ---------------------------------------------------------------------------
# SUN RGB-D (NYUv2 37 clases; pixel 0 = unlabeled/ignore, 1..37 = categorías)
# ---------------------------------------------------------------------------
SUNRGBD37_NAMES = (
    "unlabeled",      # 0
    "wall",           # 1
    "floor",          # 2
    "cabinet",        # 3
    "bed",            # 4
    "chair",          # 5
    "sofa",           # 6
    "table",          # 7
    "door",           # 8
    "window",         # 9
    "bookshelf",      # 10
    "picture",        # 11
    "counter",        # 12
    "blinds",         # 13
    "desk",           # 14
    "shelves",        # 15
    "curtain",        # 16
    "dresser",        # 17
    "pillow",         # 18
    "mirror",         # 19
    "floor_mat",      # 20
    "clothes",        # 21
    "ceiling",        # 22
    "books",          # 23
    "fridge",         # 24
    "tv",             # 25
    "paper",          # 26
    "towel",          # 27
    "shower_curtain", # 28
    "box",            # 29
    "whiteboard",     # 30
    "person",         # 31
    "night_stand",    # 32
    "toilet",         # 33
    "sink",           # 34
    "lamp",           # 35
    "bathtub",        # 36
    "bag",            # 37
)

SUNRGBD_FLOOR_IDS = frozenset({2, 20})
SUNRGBD_WALL_IDS = frozenset({1, 8, 9, 11, 13, 16, 19, 30})
SUNRGBD_PERSON_IDS = frozenset({31})
SUNRGBD_UNKNOWN_IDS = frozenset({22, 35})


def build_sunrgbd37_to_anda_lut() -> np.ndarray:
    """LUT (256,) uint8: 0 -> 255 (ignore), 1..37 -> 0..4, otros -> 255."""
    overlaps = (
        (SUNRGBD_FLOOR_IDS & SUNRGBD_WALL_IDS)
        | (SUNRGBD_FLOOR_IDS & SUNRGBD_PERSON_IDS)
        | (SUNRGBD_FLOOR_IDS & SUNRGBD_UNKNOWN_IDS)
        | (SUNRGBD_WALL_IDS & SUNRGBD_PERSON_IDS)
        | (SUNRGBD_WALL_IDS & SUNRGBD_UNKNOWN_IDS)
        | (SUNRGBD_PERSON_IDS & SUNRGBD_UNKNOWN_IDS)
    )
    if overlaps:
        raise ValueError(f"Solapamiento en SUNRGBD LUT: {sorted(overlaps)}")

    lut = np.full(256, IGNORE_LABEL, dtype=np.uint8)
    for idx in range(1, 38):
        lut[idx] = CLASS_OBSTACLE
    for idx in SUNRGBD_FLOOR_IDS:
        lut[idx] = CLASS_FLOOR
    for idx in SUNRGBD_WALL_IDS:
        lut[idx] = CLASS_WALL
    for idx in SUNRGBD_PERSON_IDS:
        lut[idx] = CLASS_PERSON
    for idx in SUNRGBD_UNKNOWN_IDS:
        lut[idx] = CLASS_UNKNOWN
    return lut


SUNRGBD37_TO_ANDA_LUT = build_sunrgbd37_to_anda_lut()

# ---------------------------------------------------------------------------
# COCO-Stuff 164K (labels 0..182, 0 o 255 = unlabeled/ignore)
# Basado en nightrome/cocostuff labels.txt (0: unlabeled, 1: person, ..., 182: wood)
# ---------------------------------------------------------------------------
COCOSTUFF_FLOOR_IDS = frozenset({
    101,  # carpet
    111,  # dirt
    114,  # floor-marble
    115,  # floor-other
    116,  # floor-stone
    117,  # floor-tile
    118,  # floor-wood
    124,  # grass
    125,  # gravel
    126,  # ground-other
    131,  # mat (equivalent to rug/floor_mat)
    134,  # moss
    136,  # mud
    140,  # pavement
    144,  # platform
    145,  # playingfield
    149,  # road
    152,  # rug
    154,  # sand
    159,  # snow
})

COCOSTUFF_WALL_IDS = frozenset({
    66,   # mirror
    68,   # window
    71,   # door
    85,   # clock
    96,   # building-other
    109,  # curtain
    112,  # door-stuff
    128,  # house
    133,  # mirror-stuff
    158,  # skyscraper
    171,  # wall-brick
    172,  # wall-concrete
    173,  # wall-other
    174,  # wall-panel
    175,  # wall-stone
    176,  # wall-tile
    177,  # wall-wood
    180,  # window-blind
    181,  # window-other
})

COCOSTUFF_PERSON_IDS = frozenset({1})

COCOSTUFF_UNKNOWN_IDS = frozenset({
    102,  # ceiling-other
    103,  # ceiling-tile
    106,  # clouds
    120,  # fog
    127,  # hill
    130,  # light
    135,  # mountain
    148,  # river
    151,  # roof
    155,  # sea
    157,  # sky-other
    178,  # water-other
    179,  # waterdrops
})


def build_cocostuff_to_anda_lut() -> np.ndarray:
    """LUT (256,) uint8: 0 y 255 -> 255 (ignore), 1..182 -> 0..4."""
    overlaps = (
        (COCOSTUFF_FLOOR_IDS & COCOSTUFF_WALL_IDS)
        | (COCOSTUFF_FLOOR_IDS & COCOSTUFF_PERSON_IDS)
        | (COCOSTUFF_FLOOR_IDS & COCOSTUFF_UNKNOWN_IDS)
        | (COCOSTUFF_WALL_IDS & COCOSTUFF_PERSON_IDS)
        | (COCOSTUFF_WALL_IDS & COCOSTUFF_UNKNOWN_IDS)
        | (COCOSTUFF_PERSON_IDS & COCOSTUFF_UNKNOWN_IDS)
    )
    if overlaps:
        raise ValueError(f"Solapamiento en COCO-Stuff LUT: {sorted(overlaps)}")

    lut = np.full(256, IGNORE_LABEL, dtype=np.uint8)
    for idx in range(1, 183):
        lut[idx] = CLASS_OBSTACLE
    for idx in COCOSTUFF_FLOOR_IDS:
        lut[idx] = CLASS_FLOOR
    for idx in COCOSTUFF_WALL_IDS:
        lut[idx] = CLASS_WALL
    for idx in COCOSTUFF_PERSON_IDS:
        lut[idx] = CLASS_PERSON
    for idx in COCOSTUFF_UNKNOWN_IDS:
        lut[idx] = CLASS_UNKNOWN
    return lut


COCOSTUFF_TO_ANDA_LUT = build_cocostuff_to_anda_lut()


def map_ade20k_raw_to_anda(raw_mask: np.ndarray) -> np.ndarray:
    """Convierte máscara ADE20K (0=ignore, 1..150=clases 1-indexadas) a 0..4 + 255(ignore)."""
    out = np.full(raw_mask.shape, IGNORE_LABEL, dtype=np.uint8)
    valid = (raw_mask >= 1) & (raw_mask <= NUM_ADE20K_CLASSES)
    out[valid] = ADE20K_TO_ANDA_LUT[raw_mask[valid] - 1]
    return out


def map_sunrgbd_raw_to_anda(raw_mask: np.ndarray) -> np.ndarray:
    """Convierte máscara SUNRGBD-37 (0=ignore, 1..37) a 0..4 + 255(ignore)."""
    return SUNRGBD37_TO_ANDA_LUT[raw_mask]


def map_cocostuff_raw_to_anda(raw_mask: np.ndarray) -> np.ndarray:
    """Convierte máscara COCO-Stuff (0/255=ignore, 1..182) a 0..4 + 255(ignore)."""
    return COCOSTUFF_TO_ANDA_LUT[raw_mask]


def collapse_anda_mask(mask: np.ndarray, num_classes: int) -> np.ndarray:
    """Colapsa máscara ANDA 5-clases (0..4, 255=ignore) a 4, 3 o 2 clases.

    - 5: 0=unknown, 1=floor, 2=wall, 3=obstacle, 4=person
    - 4: 0=unknown, 1=floor, 2=static_nonfloor(wall+obstacle), 3=person
    - 3: 0=unknown, 1=floor, 2=hazard(wall+obstacle+person)
    - 2: 0=non_floor(wall+obstacle+person; unknown->ignore), 1=floor
    """
    if num_classes == 5:
        return mask
    out = np.full(mask.shape, IGNORE_LABEL, dtype=np.uint8)
    if num_classes == 4:
        out[mask == CLASS_UNKNOWN] = 0
        out[mask == CLASS_FLOOR] = 1
        out[(mask == CLASS_WALL) | (mask == CLASS_OBSTACLE)] = 2
        out[mask == CLASS_PERSON] = 3
        return out
    if num_classes == 3:
        out[mask == CLASS_UNKNOWN] = 0
        out[mask == CLASS_FLOOR] = 1
        out[(mask == CLASS_WALL) | (mask == CLASS_OBSTACLE) | (mask == CLASS_PERSON)] = 2
        return out
    if num_classes == 2:
        out[(mask == CLASS_WALL) | (mask == CLASS_OBSTACLE) | (mask == CLASS_PERSON)] = 0
        out[mask == CLASS_FLOOR] = 1
        return out
    raise ValueError(f"num_classes no soportado: {num_classes}")


def collapse_superclass_probs(probs_5: np.ndarray, num_classes: int) -> np.ndarray:
    """Agrega probabilidades [5, H, W] hacia 4 o 3 o 2 clases."""
    if num_classes == 5:
        return probs_5
    if num_classes == 4:
        return np.stack(
            [
                probs_5[CLASS_UNKNOWN],
                probs_5[CLASS_FLOOR],
                probs_5[CLASS_WALL] + probs_5[CLASS_OBSTACLE],
                probs_5[CLASS_PERSON],
            ],
            axis=0,
        )
    if num_classes == 3:
        return np.stack(
            [
                probs_5[CLASS_UNKNOWN],
                probs_5[CLASS_FLOOR],
                probs_5[CLASS_WALL] + probs_5[CLASS_OBSTACLE] + probs_5[CLASS_PERSON],
            ],
            axis=0,
        )
    if num_classes == 2:
        # Excluyendo unknown o tratándolo como no-suelo conservadoramente:
        return np.stack(
            [
                probs_5[CLASS_UNKNOWN] + probs_5[CLASS_WALL] + probs_5[CLASS_OBSTACLE] + probs_5[CLASS_PERSON],
                probs_5[CLASS_FLOOR],
            ],
            axis=0,
        )
    raise ValueError(f"num_classes no soportado: {num_classes}")


def build_reduced_superclass_matrix(num_classes: int) -> np.ndarray:
    """Construye matriz binaria (num_classes, 150) para cirugía de cabeza de 150->K clases."""
    if num_classes == 5:
        return SUPERCLASS_MATRIX.copy()
    mat = np.zeros((num_classes, NUM_ADE20K_CLASSES), dtype=np.float32)
    for ade_id in range(NUM_ADE20K_CLASSES):
        c5 = int(ADE20K_TO_ANDA_LUT[ade_id])
        if num_classes == 4:
            target = {0: 0, 1: 1, 2: 2, 3: 2, 4: 3}[c5]
        elif num_classes == 3:
            target = {0: 0, 1: 1, 2: 2, 3: 2, 4: 2}[c5]
        elif num_classes == 2:
            target = 1 if c5 == CLASS_FLOOR else 0
        else:
            raise ValueError(f"num_classes no soportado: {num_classes}")
        mat[target, ade_id] = 1.0
    return mat

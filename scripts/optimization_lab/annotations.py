"""Anotaciones externas en segundos del clip y polígonos normalizados."""

import math
from pathlib import Path
from tempfile import NamedTemporaryFile

from optimization_lab.common import CATALOG, read_json, write_json

CLASSES = {"ignore": 255, "floor": 1, "wall": 2, "obstacle": 3, "person": 4}


def annotation_path(case):
    local = case / "annotations.json"
    if local.exists():
        return local
    bundled = CATALOG / "annotations" / f"{case.name}.json"
    if bundled.exists():
        meta = read_json(case / "case.json")
        expected = read_json(CATALOG / "catalog.json")[case.name]
        if meta.get("source_sha256") == expected["sha256"] and meta.get("start_s") == expected["start_s"]:
            return bundled
    return None


def read_annotations(case):
    path = annotation_path(case)
    return read_json(path) if path else {"events": [], "masks": []}


def add_event(case, start, end, kind, note):
    manifest = read_json(case / "bag" / "dataset.json")
    duration = (manifest["last_source_ns"] - manifest["first_source_ns"]) / 1e9
    end = start if end is None else end
    if not math.isfinite(start) or not math.isfinite(end) or not 0 <= start <= end <= duration or not note.strip():
        raise ValueError(f"Anotación inválida. Intervalo del clip: 0 a {duration:.3f} s.")
    document = read_annotations(case)
    document["events"].append({"start_s": start, "end_s": end, "kind": kind, "note": note.strip()})
    with NamedTemporaryFile(dir=case, suffix=".json", delete=False) as handle:
        pending = Path(handle.name)
    try:
        write_json(pending, document)
        pending.replace(case / "annotations.json")
    finally:
        pending.unlink(missing_ok=True)


def validate_masks(entries):
    prior = -1
    for entry in entries:
        start, end = entry["start_s"], entry["end_s"]
        if not (math.isfinite(start) and math.isfinite(end) and 0 <= start <= end and start > prior):
            raise ValueError("Los intervalos de máscaras deben estar ordenados y no solaparse.")
        prior = end
        if entry.get("background", "ignore") not in CLASSES:
            raise ValueError("Clase de fondo inválida.")
        for polygon in entry["polygons"]:
            points = polygon["points"]
            if polygon["class"] not in CLASSES or len(points) < 3 or any(
                len(point) != 2 or not all(0 <= value <= 1 for value in point) for point in points
            ):
                raise ValueError("Polígono inválido. Usa tres o más parejas [x,y] normalizadas.")


def raster_mask(entries, seconds, size):
    import cv2
    import numpy as np

    for entry in entries:
        if entry["start_s"] <= seconds <= entry["end_s"]:
            height, width = size
            mask = np.full(size, CLASSES[entry.get("background", "ignore")], dtype=np.uint8)
            for polygon in entry["polygons"]:
                points = np.asarray(polygon["points"]) * [width - 1, height - 1]
                cv2.fillPoly(mask, [np.rint(points).astype(np.int32)], CLASSES[polygon["class"]])
            return mask
    return None

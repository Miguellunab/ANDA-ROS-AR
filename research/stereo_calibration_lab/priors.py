"""Read-only discovery and loading of validated per-unit camera intrinsics."""
from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import numpy as np

from .calibrate import CAMERAS, View

GRID_COLUMNS = 4
GRID_ROWS = 3
EDGE_NAMES = ("izquierdo", "derecho", "superior", "inferior")
WEAK_EDGE_GAP = 0.18


def _coverage_from_poses(poses_path: Path, camera: str) -> tuple[list[list[bool]], list[float] | None, list[str]]:
    mask = np.zeros((GRID_ROWS, GRID_COLUMNS), dtype=bool)
    if not poses_path.is_file():
        return mask.tolist(), None, []
    try:
        records = json.loads(poses_path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return mask.tolist(), None, []
    points = []
    for record in records:
        if record.get("partition") != "train":
            continue
        view = record.get("views", {}).get(camera)
        if not view:
            continue
        size = np.asarray(view["size"], dtype=np.float64)
        xy = np.asarray(view["xy"], dtype=np.float64)
        if xy.size == 0 or np.any(size <= 0):
            continue
        norm = xy / size
        points.append(norm)
        grid = np.clip((norm * [GRID_COLUMNS, GRID_ROWS]).astype(int), [0, 0], [GRID_COLUMNS - 1, GRID_ROWS - 1])
        mask[grid[:, 1], grid[:, 0]] = True
    if not points:
        return mask.tolist(), None, []
    stacked = np.vstack(points)
    min_x, min_y = stacked.min(axis=0)
    max_x, max_y = stacked.max(axis=0)
    gaps = [float(min_x), float(1.0 - max_x), float(min_y), float(1.0 - max_y)]
    weak_edges = [name for name, gap in zip(EDGE_NAMES, gaps) if gap > WEAK_EDGE_GAP]
    bounds = [float(min_x), float(max_x), float(min_y), float(max_y)]
    return mask.tolist(), bounds, weak_edges


def _session_serial(session_dir: Path) -> str | None:
    identity = session_dir / "unidad.json"
    if not identity.is_file():
        return None
    try:
        return json.loads(identity.read_text(encoding="utf-8")).get("device_sn_sha256")
    except (OSError, ValueError):
        return None


def optics_dict_from_prior(prior_entry: dict[str, Any]) -> dict[str, Any]:
    """Convert a serialized prior entry into the numpy structure expected by calibrate.py."""
    model = str(prior_entry["model"])
    K = np.asarray(prior_entry["K"], dtype=np.float64)
    D = np.asarray(prior_entry["D"], dtype=np.float64)
    if model == "fisheye":
        D = D.reshape(4, 1)
    else:
        D = D.reshape(-1)
    return {
        "model": model,
        "K": K,
        "D": D,
        "size_px": tuple(int(v) for v in prior_entry["size_px"]),
        "train_rms_px": float(prior_entry["train_rms_px"]),
        "held_out_p95_px": float(prior_entry["held_out_p95_px"]),
    }


def discover_unit_priors(
    runs_root: Path,
    unit: str,
    *,
    pattern: str = "compacto",
    square_mm: float = 25.0,
    device_sn_sha256: str | None = None,
) -> dict[str, dict[str, Any]]:
    """Find the newest validated intrinsics for each camera of a physical unit without modifying files."""
    unit = unit.strip()
    if not unit or not runs_root.is_dir():
        return {}
    candidates = sorted(
        runs_root.glob("*/intentos/*/rig.json"),
        key=lambda path: (path.parent.name, path.parents[2].name),
        reverse=True,
    )
    priors: dict[str, dict[str, Any]] = {}
    for rig_path in candidates:
        if len(priors) == len(CAMERAS):
            break
        try:
            result = json.loads(rig_path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
        if not result.get("passes_quality_checks"):
            continue
        session = result.get("session", {})
        if session.get("unit") != unit or session.get("pattern") != pattern:
            continue
        try:
            prior_square = float(session.get("square_mm", 0.0))
        except (TypeError, ValueError):
            continue
        if abs(prior_square - float(square_mm)) > 0.05:
            continue
        session_dir = rig_path.parents[2]
        serial = _session_serial(session_dir)
        if device_sn_sha256 and serial and serial != device_sn_sha256:
            continue
        optics_map = result.get("optics", {})
        diagnostics = result.get("diagnostics", {})
        poses_path = rig_path.parent / "poses.json"
        poses_rel = poses_path.relative_to(runs_root).as_posix() if poses_path.is_file() else None
        for camera in CAMERAS:
            if camera in priors or camera not in optics_map:
                continue
            opt = optics_map[camera]
            diag = diagnostics.get(camera, {})
            if diag.get("source") == "prior_preserved":
                continue
            if device_sn_sha256 is None and priors:
                known_serial = next((e.get("device_sn_sha256") for e in priors.values() if e.get("device_sn_sha256")), None)
                if known_serial and serial and serial != known_serial:
                    continue
            mask, bounds, weak_edges = _coverage_from_poses(poses_path, camera)
            priors[camera] = {
                "camera": camera,
                "unit": unit,
                "device_sn_sha256": serial,
                "session": session_dir.name,
                "attempt": rig_path.parent.name,
                "rig_relpath": rig_path.relative_to(runs_root).as_posix(),
                "poses_relpath": poses_rel,
                "model": opt["model"],
                "K": opt["K"],
                "D": opt["D"],
                "size_px": [int(v) for v in opt["size_px"]],
                "train_rms_px": float(opt["train_rms_px"]),
                "held_out_p95_px": float(opt["held_out_p95_px"]),
                "train_holds": int(diag.get("train_holds", 0)),
                "validation_holds": int(diag.get("validation_holds", 0)),
                "observed_span_fraction_xy": [float(v) for v in diag.get("observed_span_fraction_xy", [])],
                "coverage_mask": mask,
                "xy_bounds": bounds,
                "weak_edges": weak_edges,
                "source_type": diag.get("source", "calibrated"),
            }
    return priors


def load_prior_poses(runs_root: Path, prior_entry: dict[str, Any], camera: str) -> list[dict[str, Any]]:
    """Load verified poses for one camera from a prior attempt's immutable poses.json."""
    rel = prior_entry.get("poses_relpath")
    if not rel:
        return []
    path = runs_root / rel
    if not path.is_file():
        return []
    records = json.loads(path.read_text(encoding="utf-8"))
    out: list[dict[str, Any]] = []
    for record in records:
        view = record.get("views", {}).get(camera)
        if not view:
            continue
        partition = record.get("partition")
        if partition not in ("train", "tune", "test"):
            continue
        out.append({
            "id": record.get("id"),
            "partition": partition,
            "view": View(
                np.asarray(view["ids"], dtype=np.int32),
                np.asarray(view["xy"], dtype=np.float32),
                tuple(int(v) for v in view["size"]),
            ),
            "descriptor": np.asarray(view["descriptor"], dtype=np.float32),
        })
    return out


def verify_priors_match_serial(priors: dict[str, dict[str, Any]], serial: str | None) -> None:
    """Raise if a live device serial conflicts with any loaded prior unit identity."""
    if not serial or not priors:
        return
    for camera, entry in priors.items():
        prior_serial = entry.get("device_sn_sha256")
        if prior_serial and prior_serial != serial:
            raise ValueError(
                f"Los intrínsecos previos de {camera} pertenecen a otra unidad física "
                f"(ID {prior_serial[:8]} ≠ {serial[:8]})."
            )

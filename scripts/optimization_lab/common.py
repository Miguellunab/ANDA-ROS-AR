"""Rutas, identificadores y procedencia compartidos por el host y ROS."""

import hashlib
import json
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[2]
WORK = ROOT / ".optimization-lab"
CASES = WORK / "cases"
RUNS = WORK / "runs"
CATALOG = ROOT / "research/optimization_lab"
SPLITS = ("tune", "holdout", "negative", "diagnostic")
NS = 1_000_000_000


def identifier(value):
    if not re.fullmatch(r"[a-z0-9][a-z0-9_-]*", value):
        raise ValueError(f"Identificador inválido: {value}")
    return value


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def write_json(path, obj):
    path.write_text(json.dumps(obj, indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")


def sha256(path):
    with path.open("rb") as file:
        return hashlib.file_digest(file, "sha256").hexdigest()


def fingerprint(obj):
    return hashlib.sha256(json.dumps(obj, sort_keys=True, separators=(",", ":")).encode()).hexdigest()

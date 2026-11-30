#!/usr/bin/env python3
"""Descargador reproducible de pesos ONNX para ANDA-ROS-AR (sin dependencias externas)."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import sys
import urllib.request


DEFAULT_MANIFEST = Path(__file__).resolve().parent.parent / "models" / "manifest.json"


def compute_sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        while chunk := f.read(1024 * 1024):
            h.update(chunk)
    return h.hexdigest()


def download_file(url: str, dest: Path) -> None:
    dest.parent.mkdir(parents=True, exist_ok=True)
    tmp = dest.with_name(dest.name + ".tmp")
    req = urllib.request.Request(url, headers={"User-Agent": "anda-ros-ar-downloader/1.0"})
    try:
        with urllib.request.urlopen(req, timeout=120) as resp, tmp.open("wb") as out:
            total = resp.headers.get("Content-Length")
            total_bytes = int(total) if total and total.isdigit() else 0
            downloaded = 0
            last_pct = -1
            while chunk := resp.read(256 * 1024):
                out.write(chunk)
                downloaded += len(chunk)
                if total_bytes > 0:
                    pct = int(downloaded * 100 / total_bytes)
                    if pct >= last_pct + 10 or downloaded == total_bytes:
                        last_pct = pct
                        print(f"  {dest.name}: {pct}% ({downloaded / 1e6:.2f}/{total_bytes / 1e6:.2f} MB)")
        tmp.replace(dest)
    except Exception:
        if tmp.exists():
            tmp.unlink()
        raise


def ensure_variant(models_dir: Path, entry: dict, force: bool) -> dict:
    dest = models_dir / entry["filename"]
    expected_sha = (entry.get("sha256") or "").strip().lower()

    if dest.exists() and not force:
        actual_sha = compute_sha256(dest)
        if expected_sha and actual_sha == expected_sha:
            print(f"[OK] {dest.name} ya existe y SHA-256 coincide ({actual_sha[:16]}...).")
            return {"path": dest, "sha256": actual_sha, "size_bytes": dest.stat().st_size}
        if not expected_sha:
            print(f"[OK] {dest.name} ya existe (sin SHA-256 fijado aún: {actual_sha[:16]}...).")
            return {"path": dest, "sha256": actual_sha, "size_bytes": dest.stat().st_size}
        print(f"[WARN] {dest.name} tiene SHA-256 distinto; redescargando...")

    print(f"[INFO] Descargando {entry['filename']} desde {entry['url']} ...")
    download_file(entry["url"], dest)
    actual_sha = compute_sha256(dest)
    if expected_sha and actual_sha != expected_sha:
        dest.unlink(missing_ok=True)
        raise RuntimeError(
            f"SHA-256 inválido para {dest.name}: esperado {expected_sha}, obtenido {actual_sha}"
        )
    size_bytes = dest.stat().st_size
    print(f"[OK] {dest.name} descargado ({size_bytes} bytes, sha256={actual_sha}).")
    return {"path": dest, "sha256": actual_sha, "size_bytes": size_bytes}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Descarga pesos ONNX para anda_ar_perception.")
    parser.add_argument(
        "variant",
        nargs="?",
        default=None,
        choices=("fp32", "int8", "all"),
        help="Variante a descargar (por defecto la definida en manifest.json).",
    )
    parser.add_argument("--manifest", type=Path, default=DEFAULT_MANIFEST)
    parser.add_argument("--force", action="store_true", help="Forzar descarga aunque exista el archivo.")
    args = parser.parse_args(argv)

    manifest = json.loads(args.manifest.read_text(encoding="utf-8"))
    models_dir = args.manifest.parent
    variant = args.variant or manifest.get("default_variant", "int8")
    targets = list(manifest["models"].keys()) if variant == "all" else [variant]

    for key in targets:
        if key not in manifest["models"]:
            print(f"Variante desconocida: {key}", file=sys.stderr)
            return 2
        ensure_variant(models_dir, manifest["models"][key], args.force)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

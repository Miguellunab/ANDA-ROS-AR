"""Nombres de sesión de ANDA LAB y subida verificada a Google Drive con rclone.

  python -m anda_ar_v03.lab_upload nueva SESIONES --participante P01 --prueba "marcha 10 m" ...
  python -m anda_ar_v03.lab_upload subir SESIONES --destino REMOTO:CARPETA --recibos DIR

Una sesión solo se borra de la placa cuando ``rclone check`` confirma que todos sus archivos están en el destino
con el mismo tamaño y MD5. Ante cualquier fallo se conserva entera y se puede reintentar.
"""

from __future__ import annotations

import argparse
import datetime as dt
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import unicodedata
from typing import Callable, List, Optional

from anda_ar_v03.lab_replay import report

SESSION_FILE = "sesion.json"
# Temporales de la sesión: tubería del motor y caché de la app.
SKIP = ("tap.fifo", "status.json.tmp", "cache/**")
NET = ["--contimeout", "15s", "--timeout", "90s", "--retries", "2", "--low-level-retries", "4"]
Runner = Callable[[List[str]], int]


def slug(text: str, fallback: str) -> str:
    plain = unicodedata.normalize("NFKD", text).encode("ascii", "ignore").decode()
    return re.sub(r"[^A-Za-z0-9]+", "-", plain).strip("-")[:40] or fallback


def session_name(when: dt.datetime, participant: str, test: str) -> str:
    return f"{when:%Y-%m-%d_%H-%M-%S}_{slug(participant, 'sin-participante')}_{slug(test, 'marcha')}"


def new_session(runs: Path, participant: str, test: str, configs: List[Path], extra: dict,
                when: Optional[dt.datetime] = None) -> Path:
    """Crea la carpeta con los datos de la toma y una copia de la configuración usada."""
    when = when or dt.datetime.now().astimezone()
    run = Path(runs) / session_name(when, participant, test)
    run.mkdir(parents=True)
    (run / "config").mkdir()
    for src in configs:
        if src.is_file():
            shutil.copy2(src, run / "config" / src.name)
    data = {"nombre": run.name, "participante": participant, "prueba": test,
            "inicio": when.isoformat(timespec="seconds"), **extra}
    (run / SESSION_FILE).write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return run


def _files(run: Path) -> List[Path]:
    return sorted(p for p in run.rglob("*") if p.is_file() and not p.is_symlink()
                  and p.relative_to(run).parts[0] != "cache" and p.name not in SKIP)


def manifest(run: Path) -> int:
    """SHA256SUMS de la sesión, para poder comprobar una copia descargada de Drive (sha256sum -c)."""
    lines = []
    for path in _files(run):
        if path.name == "SHA256SUMS" and path.parent == run:
            continue
        digest = hashlib.sha256()
        with path.open("rb") as fp:
            for block in iter(lambda: fp.read(1 << 20), b""):
                digest.update(block)
        lines.append(f"{digest.hexdigest()}  ./{path.relative_to(run).as_posix()}\n")
    (run / "SHA256SUMS").write_text("".join(lines), encoding="utf-8")
    return len(lines) + 1


def _rclone(args: List[str]) -> int:
    try:
        return subprocess.run(["rclone", *args], check=False).returncode
    except OSError as exc:
        print(f"No se pudo ejecutar rclone: {exc}", flush=True)
        return 127


def upload_session(run: Path, dest: str, receipts: Path, runner: Runner = _rclone) -> bool:
    """Sube, verifica y solo entonces libera la placa. Devuelve False si la sesión se conserva."""
    target = f"{dest.rstrip('/')}/{run.name}"
    if not (run / "informe.txt").is_file():  # sesión cortada sin 'stop'
        (run / "informe.txt").write_text(report(run) + "\n", encoding="utf-8")
    count = manifest(run)
    size = sum(p.stat().st_size for p in _files(run))
    filters = [arg for pattern in SKIP for arg in ("--exclude", pattern)]
    print(f"Subiendo {run.name}: {count} archivos, {size / (1 << 20):.0f} MB -> {target}", flush=True)
    for step in (["copy", str(run), target, "--checksum", "--transfers", "2", "--stats", "10s",
                  "--stats-one-line",
                  "--stats-log-level", "NOTICE"],
                 ["check", str(run), target, "--one-way"]):
        code = runner(step + filters + NET)
        if code:
            what = "subir" if step[0] == "copy" else "verificar"
            print(f"No se pudo {what} {run.name} (rclone {code}). Se conserva en la placa.", flush=True)
            return False
    receipts.mkdir(parents=True, exist_ok=True)
    done = receipts / run.name
    done.mkdir(exist_ok=True)
    for name in (SESSION_FILE, "informe.txt", "SHA256SUMS"):
        if (run / name).is_file():
            shutil.copy2(run / name, done / name)
    (done / "subida.json").write_text(json.dumps(
        {"destino": target, "archivos": count, "bytes": size,
         "verificado": dt.datetime.now().astimezone().isoformat(timespec="seconds")}, indent=2) + "\n",
        encoding="utf-8")
    shutil.rmtree(run)
    print(f"Verificada en Drive y borrada de la placa: {run.name}", flush=True)
    return True


def upload_pending(runs: Path, dest: str, receipts: Path, runner: Runner = _rclone) -> int:
    """Sube todas las sesiones locales. Devuelve cuántas quedan pendientes."""
    runs = Path(runs)
    runs.mkdir(parents=True, exist_ok=True)
    with (runs.parent / ".subida.lock").open("w") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            print("Ya hay una subida en marcha.", flush=True)
            return 1
        pending = sorted(d for d in runs.iterdir() if d.is_dir() and not d.is_symlink())
        if not pending:
            print("No hay sesiones pendientes de subir.", flush=True)
        left = 0
        for run in pending:
            try:
                ok = upload_session(run, dest, Path(receipts), runner)
            except OSError as exc:
                print(f"{run.name}: {exc}. Se conserva en la placa.", flush=True)
                ok = False
            left += not ok
        if left:
            print(f"Pendientes: {left}. Con internet, reintenta: anda-lab subir", flush=True)
        return left


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    sub = ap.add_subparsers(dest="mode", required=True)
    new = sub.add_parser("nueva")
    new.add_argument("runs", type=Path)
    new.add_argument("--participante", default="")
    new.add_argument("--prueba", default="")
    new.add_argument("--config", type=Path, action="append", default=[])
    new.add_argument("--dato", action="append", default=[], help="clave=valor para sesion.json")
    up = sub.add_parser("subir")
    up.add_argument("runs", type=Path)
    up.add_argument("--destino", required=True)
    up.add_argument("--recibos", type=Path, required=True)
    args = ap.parse_args(argv)
    if args.mode == "nueva":
        extra = dict(item.split("=", 1) for item in args.dato)
        print(new_session(args.runs, args.participante, args.prueba, args.config, extra))
        return 0
    if ":" not in args.destino and not os.path.isabs(args.destino):
        ap.error("--destino debe ser REMOTO:carpeta")
    return 1 if upload_pending(args.runs, args.destino, args.recibos) else 0


if __name__ == "__main__":
    raise SystemExit(main())

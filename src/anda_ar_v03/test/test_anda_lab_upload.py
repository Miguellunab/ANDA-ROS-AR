"""ANDA LAB: nombres de sesión y subida verificada (rclone simulado sobre carpetas locales)."""

import datetime as dt
import hashlib
import json
import os
from pathlib import Path
import shutil

from anda_ar_v03.lab_upload import new_session, session_name, upload_pending

WHEN = dt.datetime(2026, 12, 17, 9, 5, 7)


def fake_rclone(fail=None, corrupt=False):
    def run(args):
        verb, src, dst = args[0], Path(args[1]), Path(args[2])
        if verb == fail:
            return 1
        files = [p for p in src.rglob("*") if p.is_file()]
        for p in files:
            out = dst / p.relative_to(src)
            if verb == "copy":
                out.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(p, out)
                if corrupt:
                    out.write_bytes(b"x")
            elif not out.is_file() or out.read_bytes() != p.read_bytes():
                return 1
        return 0
    return run


def make(tmp_path):
    cfg = tmp_path / "estimator_config.yaml"
    cfg.write_text("a: 1\n")
    run = new_session(tmp_path / "sesiones", "P01 José", "marcha 10 m", [cfg], {"ojos_m": "1.6"}, WHEN)
    (run / "sensores_1.bin").write_bytes(os.urandom(2048))
    (run / "core_1").mkdir()
    (run / "core_1" / "events.jsonl").write_text('{"type":"LAB_ARMED"}\n')
    return run


def test_name_is_readable_and_safe():
    assert session_name(WHEN, "P01 José", "marcha/10 m") == "2026-12-17_09-05-07_P01-Jose_marcha-10-m"
    assert session_name(WHEN, "", "../..") == "2026-12-17_09-05-07_sin-participante_marcha"


def test_verified_session_is_freed_and_leaves_receipt(tmp_path):
    run = make(tmp_path)
    data = (run / "sensores_1.bin").read_bytes()
    assert upload_pending(tmp_path / "sesiones", str(tmp_path / "drive"), tmp_path / "subidas", fake_rclone()) == 0
    assert not run.exists()
    remote = tmp_path / "drive" / run.name
    assert (remote / "sensores_1.bin").read_bytes() == data
    assert (remote / "config" / "estimator_config.yaml").is_file()
    assert json.loads((remote / "sesion.json").read_text())["participante"] == "P01 José"
    for line in (remote / "SHA256SUMS").read_text().splitlines():
        digest, rel = line.split("  ")
        assert hashlib.sha256((remote / rel).read_bytes()).hexdigest() == digest
    receipt = tmp_path / "subidas" / run.name
    assert (receipt / "informe.txt").is_file() and (receipt / "subida.json").is_file()


def test_offline_or_corrupt_upload_keeps_session_and_retry_works(tmp_path):
    run = make(tmp_path)
    args = (tmp_path / "sesiones", str(tmp_path / "drive"), tmp_path / "subidas")
    for runner in (fake_rclone(fail="copy"), fake_rclone(fail="check"), fake_rclone(corrupt=True)):
        assert upload_pending(*args, runner) == 1
        assert (run / "sensores_1.bin").stat().st_size == 2048
    assert upload_pending(*args, fake_rclone()) == 0
    assert not run.exists()

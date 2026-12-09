"""Run the asynchronous writer, validator and lossless export with synthetic inputs."""

from contextlib import closing
import json
import os
from pathlib import Path
import sqlite3
import subprocess
import tempfile
import time

HERE = Path(__file__).resolve().parent
CLI = HERE.parents[2] / "scripts/anda-recorder"
RUNTIME = Path("/Volumes/HumanDev/ANDA/recorder-runtime")


def run(*args, code=0):
    result = subprocess.run(args, text=True, capture_output=True)
    assert result.returncode == code, result.stderr + result.stdout
    return result.stdout


def check_live_writer(binary, root):
    root.mkdir()
    db = root / "session.sqlite3"
    with subprocess.Popen([binary, db, "live"]) as process:
        deadline = time.monotonic() + 2.5
        while process.poll() is None and time.monotonic() < deadline:
            try:
                with closing(sqlite3.connect(f"{db.as_uri()}?mode=ro", uri=True)) as reader:
                    rows = reader.execute("SELECT count(*) FROM events WHERE stream=2").fetchone()[0]
                    if rows > 0:
                        assert reader.execute("PRAGMA journal_mode").fetchone()[0] == "wal"
                        assert reader.execute("SELECT value FROM metadata WHERE key='state'").fetchone()[0] == "open"
                        break
            except sqlite3.OperationalError:
                pass
            time.sleep(.04)
        else:
            raise AssertionError("El lector no recibió cuadros mientras seguía activo el escritor")
        assert process.wait(timeout=8) == 0
    report = json.loads(run(CLI, "inspect", root, "--deep", "--json"))
    assert report["valid"] and report["streams"]["stereo"]["received"] == 75


def main():
    assert os.path.ismount("/Volumes/HumanDev"), "Monta HumanDev para ejecutar esta prueba"
    RUNTIME.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=RUNTIME) as temporary:
        root = Path(temporary)
        binary = root / "fixture"
        run("clang++", "-std=c++17", "-Wall", "-Wextra", "-O2",
            HERE / "store_fixture.cpp", "-lsqlite3", "-o", binary)
        sessions = {name: root / name for name in ("quality", "unfinished", "load")}
        for name, path in sessions.items():
            path.mkdir()
            run(binary, path / "session.sqlite3", name)
        quality = sessions["quality"]
        report = json.loads(run(CLI, "inspect", quality, "--deep", "--json"))
        streams = report["streams"]
        assert report["valid"] and report["warnings"]
        assert streams["rgb"]["queue_dropped"] == 1
        assert streams["stereo"]["pair0"] == 2 and streams["stereo"]["pair1"] == 1
        assert streams["imu"]["written"] == 4 and streams["imu"]["invalid"] == 1
        assert streams["pose_predicted"]["query_errors"] == 1
        run(CLI, "inspect", quality, "--strict", code=1)
        run(CLI, "inspect", sessions["unfinished"], code=1)

        output = root / "export"
        run(CLI, "replay", quality, "--export", output)
        assert (output / "rgb/00000001.jpg").read_bytes() == b"\xff\xd8\xff\xd9"
        for i, name in enumerate(("left0", "right0", "left1", "right1")):
            file = output / f"stereo/00000001_{name}.pgm"
            assert file.read_bytes() == b"P5\n2 2\n255\n" + bytes([50 + i]) * 4
        assert not (output / "stereo/00000002_right1.pgm").exists()
        events = [json.loads(line) for line in (output / "events.jsonl").read_text().splitlines()]
        assert [e["host_ns"] for e in events] == sorted(e["host_ns"] for e in events)
        assert next(e for e in events if e["stream"] == "imu")["values"][1] == -9.5

        check_live_writer(binary, root / "live")
        load = sessions["load"]
        report = json.loads(run(CLI, "inspect", load, "--strict", "--json"))
        assert report["streams"]["stereo"]["pair1"] == 75
        assert report["streams"]["imu"]["written"] == 1500
        print(f"Captura sintética verificada: 75 tandas estéreo, 75 RGB, 1500 IMU, "
              f"{(load / 'session.sqlite3').stat().st_size / 1e6:.1f} MB sin descartes de cola.")


if __name__ == "__main__":
    main()

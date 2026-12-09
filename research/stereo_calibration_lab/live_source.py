"""Read live or recorded previews through the ANDA multisensor reader."""
from contextlib import closing
import json
import os
from pathlib import Path
import shutil
import signal
import sqlite3
import subprocess
import sys
import time

import cv2 as cv

from research.multisensor_benchmark.loader import MultisensorSession
from .acquisition import CAMERAS, write_json
from .results import datetime_slug

REPO = Path(__file__).resolve().parents[2]
ANDA = Path("/Volumes/HumanDev/ANDA")
RUNS = ANDA / "Calibraciones"
MIN_FREE = 5 * 1024**3


def free_space():
    if shutil.disk_usage(RUNS).free < MIN_FREE:
        raise ValueError("Quedan menos de 5 GiB libres en HumanDev. Libera espacio para continuar.")


def verify_unit(root, serial):
    identity = root / "unidad.json"
    if identity.exists():
        if json.loads(identity.read_text())["device_sn_sha256"] != serial:
            raise ValueError("La unidad USB no coincide con la registrada. Conecta la unidad de esta sesión.")
    elif serial:
        write_json(identity, {"device_sn_sha256": serial})


def show_frames(reader, acquisition, replay, stop, paused, publish, process=None):
    after, display, statuses = {}, {}, {}
    started = last_frame = time.monotonic()
    last_seen = {}
    if acquisition:
        verify_unit(acquisition.root, reader.metadata.get("device_sn_sha256"))
    next_space_check = started
    pending_since = None
    source = reader.session_dir.relative_to(acquisition.root).as_posix() if acquisition else None
    vision = acquisition if acquisition else replay
    recorded = replay is not None
    while not stop.is_set() and (process is None or process.poll() is None):
        now = time.monotonic()
        cutoff = reader.start_host_ns + int((now-started)*1e9) if recorded else None
        if recorded and cutoff > reader.end_host_ns:
            break
        if acquisition and now >= next_space_check:
            free_space()
            next_space_check = now+5
        frames = reader.latest_calibration_frames(after, cutoff)
        stable = {}
        if frames:
            last_frame = now
            for name, (image, frame) in frames.items():
                last_seen[name] = now
                view, sample, hint = vision.screen(name, image, frame)
                expected = acquisition.sizes.get(name) if acquisition else None
                if expected and (image.shape[1], image.shape[0]) != expected:
                    hint = f"Recupera el modo {expected[0]} × {expected[1]} px"
                elif sample:
                    stable[name] = sample
                if image.ndim == 2:
                    image = cv.cvtColor(image, cv.COLOR_GRAY2BGR)
                if view is not None:
                    points, ids = view.xy.astype("float32"), view.ids.astype("int32")
                    cv.aruco.drawDetectedCornersCharuco(image, points.reshape(-1, 1, 2),
                                                       ids.reshape(-1, 1), (83, 253, 151))
                display[name] = image
                statuses[name] = hint
            for name in CAMERAS:
                if now-last_seen.get(name, started) > 1.2:
                    display.pop(name, None)
                    statuses[name] = "Sin fotogramas"
                    vision.history[name].clear()
            waiting = any(len(vision.history[name]) >= 2 and name in frames and name not in stable
                          for name in CAMERAS)
            if stable:
                pending_since = now if pending_since is None else pending_since
            else:
                pending_since = None
            record = None
            if (acquisition and stable and not paused.is_set()
                    and (not waiting or now-pending_since > .24)):
                record = acquisition.accept(stable, source)
                if record is None:
                    for name in stable:
                        statuses[name] = "Varía la posición o inclinación"
            publish(display, statuses, record)
        if not recorded and now-last_frame > 10:
            raise ValueError("La fuente dejó de enviar imágenes. Revisa la conexión y vuelve a iniciar.")
        stop.wait(.09)


def preview_recording(path, acquisition, stop, publish):
    with MultisensorSession(path) as reader:
        show_frames(reader, None, acquisition, stop, None, publish)


def capture_live(acquisition, stop, paused, publish, status):
    free_space()
    acquisition.reset_motion()
    segment = acquisition.root / "fuentes" / datetime_slug()
    log = segment.with_suffix(".log")
    recorder = REPO / "scripts" / "anda_recorder.py"
    status("Comprobando las gafas y preparando el grabador…")
    with log.open("wb") as output, subprocess.Popen(
        [sys.executable, "-B", str(recorder), "calibration-source", str(segment)], cwd=REPO,
        stdin=subprocess.PIPE, stdout=output, stderr=subprocess.STDOUT, start_new_session=True,
    ) as process:
        ready = False
        try:
            deadline = time.monotonic()+100
            while not stop.is_set() and process.poll() is None:
                if time.monotonic() >= deadline:
                    raise ValueError("El grabador tardó demasiado en iniciar. Revisa el permiso de Cámara.")
                if (segment / "session.sqlite3").is_file():
                    try:
                        candidate = MultisensorSession(segment, live=True)
                    except (ValueError, OSError, sqlite3.OperationalError):
                        stop.wait(.15)
                        continue
                    with closing(candidate) as reader:
                        if reader.start_host_ns > 0:
                            ready = True
                            digest = reader.metadata.get("device_sn_sha256")
                            identity = f" · ID USB {digest[:8]}" if digest else ""
                            status(f"Adquisición activa · {acquisition.config['unit']}{identity}")
                            show_frames(reader, acquisition, None, stop, paused, publish, process)
                            break
                stop.wait(.15)
        finally:
            status("Guardando la fuente y liberando las gafas…")
            process.stdin.close()
            try:
                process.wait(timeout=20)
            except subprocess.TimeoutExpired:
                # The process group belongs to this source. Stop an SDK stalled during teardown.
                if process.poll() is None:
                    os.killpg(process.pid, signal.SIGTERM)
                try:
                    process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
                raise ValueError(f"El SDK tardó en cerrar. Se conservaron los datos confirmados en {segment.name}.")
    if not stop.is_set():
        tail = log.read_text(errors="replace").splitlines()
        errors = [line for line in tail if line.startswith(("ANDA Recorder:", "Error:"))]
        detail = errors[-1] if errors else ("Finalizó la fuente." if ready else "El grabador no arrancó.")
        raise ValueError(f"{detail} Registro en {log.name}")

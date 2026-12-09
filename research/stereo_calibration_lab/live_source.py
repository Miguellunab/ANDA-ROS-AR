"""Read live or recorded previews through the ANDA multisensor reader."""
from collections import deque
from contextlib import closing
import json
import os
from queue import Empty, SimpleQueue
from pathlib import Path
import shutil
import signal
import sqlite3
import subprocess
import sys
import threading
import time

import cv2 as cv

from research.multisensor_benchmark.loader import MultisensorSession
from .acquisition import MODE_CAMERAS, NAMES, write_json
from .results import datetime_slug

REPO = Path(__file__).resolve().parents[2]
ANDA = Path("/Volumes/HumanDev/ANDA")
RUNS = ANDA / "Calibraciones"
MIN_FREE = 5 * 1024**3


def free_space():
    if shutil.disk_usage(RUNS).free < MIN_FREE:
        raise ValueError("Quedan menos de 5 GiB libres en HumanDev. Libera espacio para continuar.")


def verify_unit(root, serial, *, allow_unverified=False):
    if serial is None and allow_unverified:
        return
    identity = root / "unidad.json"
    if identity.exists():
        if json.loads(identity.read_text())["device_sn_sha256"] != serial:
            raise ValueError("La unidad USB no coincide con la registrada. Conecta la unidad de esta sesión.")
    elif serial:
        write_json(identity, {"device_sn_sha256": serial})


def analyze_frames(vision, acquisition, source, paused, incoming, ready, done, output):
    """Detect at the newest available pose while preview keeps displaying fresh frames."""
    pending_since = None
    try:
        while not done.is_set():
            if not ready.wait(.15):
                continue
            ready.clear()
            try:
                frames = incoming.pop()
            except IndexError:
                continue
            if paused is not None and paused.is_set():
                vision.reset_motion()
                pending_since = None
                continue
            now = time.monotonic()
            stable, annotations = {}, {}
            for name, (image, frame) in frames.items():
                view, sample, hint = vision.screen(name, image, frame)
                expected = acquisition.sizes.get(name) if acquisition else None
                if expected and (image.shape[1], image.shape[0]) != expected:
                    hint = f"Recupera el modo {expected[0]} × {expected[1]} px"
                elif sample:
                    stable[name] = sample
                annotations[name] = (view, hint, frame["host_ns"])
            waiting = any(len(vision.history[name]) >= 2 and name not in stable for name in frames)
            pending_since = (now if pending_since is None else pending_since) if stable else None
            record = None
            if (acquisition and stable and not paused.is_set() and not done.is_set()
                    and (not waiting or now-pending_since > .24)):
                record = acquisition.accept(stable, source)
                if record is None:
                    for name in stable:
                        view, _, stamp = annotations[name]
                        annotations[name] = (view, "Varía la posición o inclinación", stamp)
            output.put((annotations, record, None))
    except Exception as error:
        output.put(({}, None, error))


def show_frames(reader, acquisition, replay, stop, paused, publish, process=None, mode="rig"):
    cameras = MODE_CAMERAS[mode]
    after, display, statuses, annotations = {}, {}, {}, {}
    stalled = set()
    started = last_frame = next_analysis = time.monotonic()
    last_seen = {name: deque() for name in cameras}
    if acquisition:
        verify_unit(acquisition.root, reader.metadata.get("device_sn_sha256"), allow_unverified=mode == "rgb")
    next_space_check = started
    source = reader.session_dir.relative_to(acquisition.root).as_posix() if acquisition else None
    recorded = replay is not None
    incoming = deque(maxlen=1)
    ready, done = threading.Event(), threading.Event()
    output = SimpleQueue()
    worker = threading.Thread(target=analyze_frames, name="anda-charuco-detection",
                              args=(acquisition or replay, acquisition, source, paused, incoming, ready, done, output))
    worker.start()
    try:
        while not stop.is_set() and (process is None or process.poll() is None):
            now = time.monotonic()
            cutoff = reader.start_host_ns + int((now-started)*1e9) if recorded else None
            if recorded and cutoff > reader.end_host_ns:
                break
            if acquisition and now >= next_space_check:
                free_space()
                next_space_check = now+5
            frames = reader.latest_calibration_frames(after, cutoff, cameras=cameras)
            if frames and now >= next_analysis:
                incoming.append(frames)
                ready.set()
                next_analysis = now+.085
            changed = False
            while True:
                try:
                    updates, record, error = output.get_nowait()
                except Empty:
                    break
                if error is not None:
                    raise error
                annotations.update(updates)
                if record:
                    publish(display, statuses, record)
            if frames:
                last_frame = now
                for name, (image, frame) in frames.items():
                    stalled.discard(name)
                    timestamps = last_seen[name]
                    timestamps.append(now)
                    while len(timestamps) > 1 and now-timestamps[0] > 2:
                        timestamps.popleft()
                    fps = (len(timestamps)-1)/(now-timestamps[0]) if len(timestamps) > 1 else 0.
                    view, hint, stamp = annotations.get(name, (None, "Buscando el tablero", 0))
                    h, w = image.shape[:2]
                    preview_width = min(640, w)
                    preview_height = round(h*preview_width/w)
                    preview = cv.resize(image, (preview_width, preview_height), interpolation=cv.INTER_LINEAR) if w > preview_width else image
                    if view is not None and abs(frame["host_ns"]-stamp) <= 150_000_000:
                        if preview.ndim == 2:
                            preview = cv.cvtColor(preview, cv.COLOR_GRAY2BGR)
                        scale = (preview_width/w, preview_height/h)
                        for x, y in (view.xy+.5)*scale:
                            cv.circle(preview, (int(x), int(y)), 3, (83, 253, 151), -1, cv.LINE_AA)
                    display[name] = preview
                    statuses[name] = f"{hint} · {fps:.0f} fps" if fps else hint
                changed = True
            for name in cameras:
                if name in display and name not in stalled and now-last_seen[name][-1] > 1.2:
                    stalled.add(name)
                    statuses[name] = "Vista en pausa · esperando fotogramas"
                    changed = True
            if changed:
                publish(display, statuses, None)
            if not recorded and now-last_frame > 10:
                raise ValueError("La fuente dejó de enviar imágenes. Revisa la conexión y vuelve a iniciar.")
            stop.wait(max(.004, .027-(time.monotonic()-now)))
    finally:
        done.set()
        ready.set()
        worker.join()


def preview_recording(path, acquisition, stop, publish):
    with MultisensorSession(path) as reader:
        show_frames(reader, None, acquisition, stop, None, publish)


def capture_live(acquisition, stop, paused, publish, status, mode):
    free_space()
    acquisition.reset_motion()
    segment = acquisition.root / "fuentes" / datetime_slug()
    log = segment.with_name(f"{segment.name}.log")
    recorder = REPO / "scripts" / "anda_recorder.py"
    status("Comprobando las gafas y preparando el grabador…")
    with log.open("wb") as output, subprocess.Popen(
        [sys.executable, "-B", str(recorder), "calibration-source", str(segment), "--mode", mode], cwd=REPO,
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
                            identity = f"ID SDK {digest[:8]}" if digest else "unidad por etiqueta"
                            label = " / ".join(NAMES[name] for name in MODE_CAMERAS[mode])
                            status(f"{label} · {acquisition.config['unit']} · {identity}")
                            show_frames(reader, acquisition, None, stop, paused, publish, process, mode)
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

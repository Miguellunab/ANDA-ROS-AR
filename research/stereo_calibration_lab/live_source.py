"""Read live or recorded previews through the ANDA multisensor reader."""
from collections import deque
from contextlib import closing
import json
import os
from pathlib import Path
from queue import Empty, SimpleQueue
import shutil
import signal
import sqlite3
import subprocess
import sys
import threading
import time

import numpy as np

from research.multisensor_benchmark.loader import MultisensorSession
from .acquisition import COLUMNS, MODE_CAMERAS, NAMES, ROWS, ScreenResult, write_json
from .calibrate import common_corners
from .guidance import next_goal, render_overlay
from .priors import verify_priors_match_serial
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


def _can_accept_solo_edge(name, sample, screens, acquisition, prior_info):
    if name != "right0" or not prior_info:
        return False
    l0_res = screens.get("left0", (None, 0))[0]
    if l0_res is not None and l0_res.view is not None:
        return False
    r0_prior = prior_info.get("right0")
    if not r0_prior or not r0_prior.get("weak_edges"):
        return False
    _, maps, _, _, _ = acquisition.progress("stereo_rgb")
    r0_mask = maps.get("right0")
    if r0_mask is None:
        return False
    pts = sample.view.xy / np.asarray(sample.view.size, dtype=np.float32)
    cells = np.clip((pts * [COLUMNS, ROWS]).astype(int), [0, 0], [COLUMNS - 1, ROWS - 1])
    prior_mask = np.asarray(r0_prior.get("coverage_mask", np.ones((ROWS, COLUMNS), dtype=bool)), dtype=bool)
    return any((not bool(prior_mask[y, x])) and (not bool(r0_mask[y, x])) for x, y in cells)


def analyze_frames(vision, acquisition, source, paused, incoming, ready, done, output, mode="rig", prior_info=None):
    """Detect at the newest available pose while preview keeps displaying fresh frames."""
    pending_since = None
    has_priors = bool(prior_info)
    stereo_mode = mode in ("stereo", "stereo_rgb")
    tick = 0
    try:
        while not done.is_set():
            if not ready.wait(0.15):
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
            tick += 1
            now = time.monotonic()
            stable, screens = {}, {}

            ordered_names = [n for n in ("left0", "right0") if n in frames] + [
                n for n in frames if n not in ("left0", "right0")
            ]
            both_mono_seen = False
            for name in ordered_names:
                image, frame = frames[name]
                if (
                    name == "rgb"
                    and mode == "stereo_rgb"
                    and not both_mono_seen
                    and (tick % 4 != 0)
                ):
                    vision.history["rgb"].clear()
                    continue
                res = vision.screen_detailed(name, image, frame)
                expected = acquisition.sizes.get(name) if acquisition else None
                if expected and (image.shape[1], image.shape[0]) != expected:
                    res = ScreenResult(
                        res.view,
                        None,
                        "resolution",
                        f"Recupera el modo {expected[0]} × {expected[1]} px",
                        "La resolución cambió respecto a las poses guardadas.",
                        0.0,
                        res.metrics,
                    )
                elif res.sample:
                    stable[name] = res.sample
                screens[name] = (res, frame["host_ns"])
                if (
                    name == "right0"
                    and "left0" in screens
                    and screens["left0"][0].view is not None
                    and res.view is not None
                ):
                    both_mono_seen = True

            stereo_state = None
            if "left0" in screens and "right0" in screens:
                l_view = screens["left0"][0].view
                r_view = screens["right0"][0].view
                if l_view is not None and r_view is not None:
                    common = common_corners(l_view, r_view, vision.corners)
                    n_common = len(common[0]) if common is not None else int(len(np.intersect1d(l_view.ids, r_view.ids)))
                    stereo_ok = common is not None
                    rgb_ok = False
                    if stereo_ok and "rgb" in screens and screens["rgb"][0].view is not None:
                        c_view = screens["rgb"][0].view
                        rgb_ok = (
                            common_corners(l_view, c_view, vision.corners) is not None
                            and common_corners(r_view, c_view, vision.corners) is not None
                        )
                    stereo_state = (stereo_ok, n_common, rgb_ok)
                else:
                    stereo_state = (False, 0, False)

            waiting = any(len(vision.history[name]) >= 2 and name not in stable for name in frames)
            pending_since = (now if pending_since is None else pending_since) if stable else None
            record = None
            rejection_reason = None
            ready_to_commit = (
                acquisition is not None
                and bool(stable)
                and not paused.is_set()
                and not done.is_set()
                and (not waiting or now - pending_since > 0.24)
            )
            if ready_to_commit:
                to_submit = dict(stable)
                if stereo_mode and has_priors and not ("left0" in stable and "right0" in stable):
                    # Avoid accidental solo left0/rgb saves during stereo capture unless reinforcing R0 edge.
                    if "right0" in stable and _can_accept_solo_edge("right0", stable["right0"], screens, acquisition, prior_info):
                        to_submit = {"right0": stable["right0"]}
                    else:
                        to_submit = {}
                if to_submit:
                    record, rejection_reason = acquisition.accept_detailed(
                        to_submit,
                        source,
                        mode=mode,
                        has_priors=has_priors,
                    )
                    if record is None and rejection_reason:
                        for name in to_submit:
                            res, stamp = screens[name]
                            screens[name] = (
                                ScreenResult(
                                    res.view,
                                    None,
                                    "duplicate",
                                    "Pose repetida · mueve o inclina más",
                                    rejection_reason,
                                    0.0,
                                    res.metrics,
                                ),
                                stamp,
                            )
            output.put((screens, stereo_state, record, rejection_reason, None))
    except Exception as error:
        output.put(({}, None, None, None, error))


def show_frames(
    reader,
    acquisition,
    replay,
    stop,
    paused,
    publish,
    process=None,
    mode="rig",
    prior_info=None,
    enhance_event=None,
):
    cameras = MODE_CAMERAS[mode]
    after, display, statuses, latest_screens = {}, {}, {}, {}
    stalled = set()
    started = last_frame = next_analysis = time.monotonic()
    last_seen = {name: deque() for name in cameras}
    prior_info = prior_info or {}
    prior_masks = {
        cam: np.asarray(entry["coverage_mask"], dtype=bool)
        for cam, entry in prior_info.items()
        if "coverage_mask" in entry
    }
    if acquisition:
        serial = reader.metadata.get("device_sn_sha256")
        verify_unit(acquisition.root, serial, allow_unverified=mode == "rgb")
        verify_priors_match_serial(prior_info, serial)
    next_space_check = started
    source = reader.session_dir.relative_to(acquisition.root).as_posix() if acquisition else None
    recorded = replay is not None
    incoming = deque(maxlen=1)
    ready, done = threading.Event(), threading.Event()
    output = SimpleQueue()
    worker = threading.Thread(
        target=analyze_frames,
        name="anda-charuco-detection",
        args=(acquisition or replay, acquisition, source, paused, incoming, ready, done, output, mode, prior_info),
    )
    worker.start()
    stereo_state = None
    active_flash = None
    flash_until = 0.0
    last_rejection_sent = ("", 0.0)
    cached_capture_count = -1
    session_maps = {}
    try:
        while not stop.is_set() and (process is None or process.poll() is None):
            now = time.monotonic()
            cutoff = reader.start_host_ns + int((now - started) * 1e9) if recorded else None
            if recorded and cutoff > reader.end_host_ns:
                break
            if acquisition and now >= next_space_check:
                free_space()
                next_space_check = now + 5
            frames = reader.latest_calibration_frames(after, cutoff, cameras=cameras)
            if frames and now >= next_analysis:
                incoming.append(frames)
                ready.set()
                next_analysis = now + 0.075
            pending_record = None
            pending_rejection = None
            while True:
                try:
                    updates, new_stereo_state, record, rejection_reason, error = output.get_nowait()
                except Empty:
                    break
                if error is not None:
                    raise error
                latest_screens.update(updates)
                if new_stereo_state is not None:
                    stereo_state = new_stereo_state
                if record:
                    names = ", ".join(NAMES[n] for n in record["views"])
                    active_flash = ("accepted", f"CAPTURA #{record['id']} GUARDADA ({names})")
                    flash_until = now + 1.4
                    pending_record = record
                elif rejection_reason:
                    active_flash = ("rejected", rejection_reason)
                    flash_until = now + 2.8
                    if rejection_reason != last_rejection_sent[0] or now - last_rejection_sent[1] > 1.8:
                        pending_rejection = rejection_reason
                        last_rejection_sent = (rejection_reason, now)
            if now > flash_until:
                active_flash = None

            if acquisition and len(acquisition.captures) != cached_capture_count:
                cached_capture_count = len(acquisition.captures)
                session_maps = acquisition.progress(mode, prior_coverage=prior_masks)[1]

            changed = False
            if frames or pending_record or pending_rejection:
                if frames:
                    last_frame = now
                live_map = {
                    name: res
                    for name, (res, stamp) in latest_screens.items()
                    if name in cameras
                }
                goal = next_goal(mode, acquisition, prior_info, live_map)
                enhance = bool(enhance_event and enhance_event.is_set())
                for name, (image, frame) in frames.items():
                    stalled.discard(name)
                    timestamps = last_seen[name]
                    timestamps.append(now)
                    while len(timestamps) > 1 and now - timestamps[0] > 2:
                        timestamps.popleft()
                    fps = (len(timestamps) - 1) / (now - timestamps[0]) if len(timestamps) > 1 else 0.0
                    res, stamp = latest_screens.get(name, (None, 0))
                    fresh_res = res if (res is not None and abs(frame["host_ns"] - stamp) <= 450_000_000) else None
                    preview = render_overlay(
                        image,
                        name,
                        fresh_res,
                        goal,
                        session_maps.get(name),
                        prior_masks.get(name),
                        enhance_display=enhance,
                        stereo_state=stereo_state,
                        flash=active_flash,
                        preview_width=380 if name == "rgb" else 520,
                    )
                    display[name] = preview
                    hint = fresh_res.hint if fresh_res is not None else "Buscando el tablero"
                    statuses[name] = f"{hint} · {fps:.0f} fps" if fps else hint
                changed = True
            for name in cameras:
                if name in display and name not in stalled and last_seen[name] and now - last_seen[name][-1] > 1.2:
                    stalled.add(name)
                    statuses[name] = "Vista en pausa · esperando fotogramas"
                    changed = True
            if changed:
                ui_state = {
                    "goal_kind": goal.kind,
                    "goal_title": goal.title,
                    "goal_detail": goal.detail,
                    "stereo_state": stereo_state,
                }
                publish(display, statuses, ui_state, pending_record, pending_rejection)
            if not recorded and now - last_frame > 10:
                raise ValueError("La fuente dejó de enviar imágenes. Revisa la conexión y vuelve a iniciar.")
            stop.wait(max(0.004, 0.027 - (time.monotonic() - now)))
    finally:
        done.set()
        ready.set()
        worker.join()


def preview_recording(path, acquisition, stop, publish, enhance_event=None):
    with MultisensorSession(path) as reader:
        show_frames(reader, None, acquisition, stop, None, publish, enhance_event=enhance_event)


def capture_live(acquisition, stop, paused, publish, status, mode, prior_info=None, enhance_event=None):
    free_space()
    acquisition.reset_motion()
    segment = acquisition.root / "fuentes" / datetime_slug()
    log = segment.with_name(f"{segment.name}.log")
    recorder = REPO / "scripts" / "anda_recorder.py"
    status("Comprobando las gafas y preparando el grabador…")
    with log.open("wb") as output, subprocess.Popen(
        [sys.executable, "-B", str(recorder), "calibration-source", str(segment), "--mode", mode],
        cwd=REPO,
        stdin=subprocess.PIPE,
        stdout=output,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    ) as process:
        ready = False
        try:
            deadline = time.monotonic() + 100
            while not stop.is_set() and process.poll() is None:
                if time.monotonic() >= deadline:
                    raise ValueError("El grabador tardó demasiado en iniciar. Revisa el permiso de Cámara.")
                if (segment / "session.sqlite3").is_file():
                    try:
                        candidate = MultisensorSession(segment, live=True)
                    except (ValueError, OSError, sqlite3.OperationalError):
                        stop.wait(0.15)
                        continue
                    with closing(candidate) as reader:
                        if reader.start_host_ns > 0:
                            ready = True
                            digest = reader.metadata.get("device_sn_sha256")
                            identity = f"ID SDK {digest[:8]}" if digest else "unidad por etiqueta"
                            label = " / ".join(NAMES[name] for name in MODE_CAMERAS[mode])
                            status(f"{label} · {acquisition.config['unit']} · {identity}")
                            show_frames(
                                reader,
                                acquisition,
                                None,
                                stop,
                                paused,
                                publish,
                                process,
                                mode,
                                prior_info=prior_info,
                                enhance_event=enhance_event,
                            )
                            break
                stop.wait(0.15)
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

"""Capture, inspect and replay ANDA sensor sessions without ROS or model dependencies."""

import argparse
import contextlib
import datetime as dt
import fcntl
import itertools
import json
import math
import os
from pathlib import Path
import plistlib
import re
import shutil
import select
import shlex
import signal
import sqlite3
import struct
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
VOLUME = Path("/Volumes/HumanDev")
DATASET = VOLUME / "ANDA-Dataset"
RUNTIME = VOLUME / "ANDA/recorder-runtime"
NATIVE = ROOT / "native/anda_sensor_recorder"
SDK = Path(os.environ.get("VITURE_SDK_DIR", str(
    VOLUME / "ANDA ROS 2/VITURE_XR_Glasses_SDK_for_MacOS_arm64"
))).resolve()
EXECUTABLE = RUNTIME / "ANDA Recorder.app/Contents/MacOS/anda-sensor-recorder"
DB = "session.sqlite3"
ARCHIVE_COMMIT = "$Format:%H$"
STREAMS = ("rgb", "stereo", "imu", "pose_vio", "pose_current", "pose_predicted", "vsync", "device_state")
RGB, STEREO, IMU, VIO, CURRENT, PREDICTED, VSYNC, STATE = range(1, 9)
PLANES = ("left0", "right0", "left1", "right1")


def session_path(path):
    if path.exists() or path.is_absolute() or len(path.parts) > 1:
        return path
    return DATASET / path


def connect(root):
    db_file = (root / DB).resolve()
    conn = sqlite3.connect(f"{db_file.as_uri()}?mode=ro", uri=True, isolation_level=None, timeout=1.0)
    conn.row_factory = sqlite3.Row
    conn.execute("PRAGMA busy_timeout=1000")
    conn.execute("PRAGMA query_only=ON")
    conn.execute("PRAGMA temp_store=MEMORY")
    return contextlib.closing(conn)


def metadata(conn):
    version = conn.execute("PRAGMA user_version").fetchone()[0]
    if version != 1:
        raise ValueError(f"Versión de sesión incompatible: {version}")
    meta = dict(conn.execute("SELECT key, value FROM metadata"))
    if meta.get("format") != "anda-multisensor":
        raise ValueError("El archivo no es una sesión ANDA multisensor")
    return meta


def recover_wal(root):
    db_file = (root / DB).resolve()
    if not db_file.is_file():
        raise FileNotFoundError(f"No existe {db_file}")
    with contextlib.closing(sqlite3.connect(db_file, isolation_level=None, timeout=5.0)) as conn:
        conn.execute("PRAGMA busy_timeout=5000")
        busy, log_frames, ckpt_frames = conn.execute("PRAGMA wal_checkpoint(TRUNCATE)").fetchone()
        integrity = [r[0] for r in conn.execute("PRAGMA integrity_check")]
        meta = dict(conn.execute("SELECT key, value FROM metadata")) if integrity == ["ok"] else {}
        if meta.get("state") == "open":
            conn.execute("INSERT OR REPLACE INTO metadata VALUES ('state', 'interrupted')")
    wal_file = root / f"{DB}-wal"
    wal_bytes = wal_file.stat().st_size if wal_file.exists() else 0
    return {
        "session": str(root),
        "checkpoint_busy": int(busy),
        "log_frames": int(log_frames),
        "checkpointed_frames": int(ckpt_frames),
        "wal_bytes_remaining": int(wal_bytes),
        "integrity_check": integrity,
        "valid": integrity == ["ok"] and int(busy) == 0,
    }


def timing(rows, stream, start, end):
    previous_host = start or None
    previous_sdk = None
    max_host_gap = max_sdk_gap = regressions = repeats = missing = 0
    for row in rows:
        host = row["host_ns"]
        sdk = row["sdk_time"] if row["sdk_time"] is not None else row["sdk_ns"]
        if previous_host is not None:
            max_host_gap = max(max_host_gap, host - previous_host)
        if sdk is None:
            missing += 1
        elif previous_sdk is not None:
            delta = sdk - previous_sdk
            regressions += delta < 0
            repeats += delta == 0
            max_sdk_gap = max(max_sdk_gap, delta)
        previous_host, previous_sdk = host, sdk
    if previous_host is not None:
        max_host_gap = max(max_host_gap, end - previous_host)
    unit = "sdk" if stream == STEREO else "ms"
    factor = 1 if stream == STEREO else 1e-6 if stream == RGB else 1e3
    return {
        "max_host_gap_ms": round(max_host_gap / 1e6, 3),
        f"max_sdk_gap_{unit}": round(max_sdk_gap * factor, 6),
        "sdk_time_regressions": regressions,
        "sdk_time_repeats": repeats,
        "sdk_time_missing": missing,
    }


def inspect_multisensor(root, deep):
    with connect(root) as conn:
        meta = metadata(conn)
        issues, warnings = [], []
        if meta.get("state") not in {"complete", "interrupted"}:
            issues.append(f"Sesión sin cierre válido ({meta.get('failure', meta.get('state'))})")
        if meta.get("state") == "interrupted":
            warnings.append("Sesión interrumpida por el operador")
        if meta.get("calibration_file") and not (root / meta["calibration_file"]).is_file():
            issues.append("Falta el archivo de calibración registrado")
        start = int(meta.get("start_host_ns", 0))
        end = int(meta.get("end_host_ns", 0))
        if not 0 < start < end:
            issues.append("Falta un intervalo monotónico de inicio y fin")
        elapsed = (end - start) / 1e9 if 0 < start < end else None
        if conn.execute("SELECT 1 FROM events WHERE stream NOT BETWEEN 1 AND 8 LIMIT 1").fetchone():
            issues.append("Hay identificadores de flujo desconocidos")
        mode = meta.get("capture_mode", "rig")
        required = {"rgb": (RGB,), "stereo": (STEREO,), "stereo_rgb": (RGB, STEREO),
                    "left0": (STEREO,), "right0": (STEREO,)}.get(mode, (RGB, STEREO, IMU, VIO))
        stored_counts = {r["stream"]: dict(r) for r in conn.execute("SELECT * FROM counts")}
        streams = {}
        for stream, name in enumerate(STREAMS, 1):
            summary = conn.execute("""
                SELECT COUNT(*) AS total, MAX(sequence) AS last_sequence,
                       SUM(CASE WHEN host_ns < ?1 OR host_ns > ?2 THEN 1 ELSE 0 END) AS outside_window,
                       SUM(CASE WHEN stream IN (5,6) AND result=0 THEN 1 ELSE 0 END) AS pose_ok,
                       SUM(CASE WHEN stream IN (5,6) AND result=0 AND status=0 THEN 1 ELSE 0 END) AS stable,
                       SUM(CASE WHEN stream IN (5,6) AND result=0 AND status IS NULL THEN 1 ELSE 0 END) AS unknown_status,
                       SUM(CASE WHEN stream=2 AND (mask & 3)=3 THEN 1 ELSE 0 END) AS pair0,
                       SUM(CASE WHEN stream=2 AND (mask & 12)=12 THEN 1 ELSE 0 END) AS pair1,
                       SUM(CASE WHEN stream=2 AND (mask & 1)<>0 THEN 1 ELSE 0 END) AS left0,
                       SUM(CASE WHEN stream=2 AND (mask & 2)<>0 THEN 1 ELSE 0 END) AS right0,
                       SUM(CASE WHEN stream=2 AND (mask & 4)<>0 THEN 1 ELSE 0 END) AS left1,
                       SUM(CASE WHEN stream=2 AND (mask & 8)<>0 THEN 1 ELSE 0 END) AS right1,
                       SUM(CASE WHEN stream=2 AND mask<>15 THEN 1 ELSE 0 END) AS incomplete,
                       SUM(CASE WHEN COALESCE(
                           CASE stream
                               WHEN 1 THEN width BETWEEN 1 AND 8192 AND height BETWEEN 1 AND 8192
                                           AND length(payload) >= 4 AND sdk_sequence IS NOT NULL
                               WHEN 2 THEN width BETWEEN 1 AND 8192 AND height BETWEEN 1 AND 8192
                                           AND mask BETWEEN 1 AND 15 AND length(payload)=width*height*
                                               ((mask&1)+((mask>>1)&1)+((mask>>2)&1)+((mask>>3)&1))
                               WHEN 3 THEN length(payload)=24
                               WHEN 4 THEN length(payload)=28
                               WHEN 5 THEN query_end_ns>=host_ns AND result IS NOT NULL AND
                                           CASE WHEN result=0 THEN length(payload)=28 ELSE payload IS NULL END
                               WHEN 6 THEN query_end_ns>=host_ns AND result IS NOT NULL AND
                                           CASE WHEN result=0 THEN length(payload)=28 ELSE payload IS NULL END
                               WHEN 7 THEN sdk_time IS NOT NULL
                               WHEN 8 THEN state_id IS NOT NULL AND state_value IS NOT NULL
                           END, 0)=0 OR sequence<1 THEN 1 ELSE 0 END) AS bad
                FROM events WHERE stream=?3
                """, (start, end, stream)).fetchone()
            total = summary["total"]
            counts = stored_counts.get(stream)
            entry = {key: counts[key] if counts else None for key in ("received", "invalid", "queue_dropped")}
            entry["written"] = total
            entry["hz"] = round(total / elapsed, 2) if elapsed else None
            if counts and (
                counts["written"] != total
                or counts["received"] != total + counts["invalid"] + counts["queue_dropped"]
                or min(counts.values()) < 0
                or (summary["last_sequence"] or 0) > counts["received"]
            ):
                issues.append(f"Contadores inconsistentes en {name}")
            elif counts is None and meta.get("state") in {"complete", "interrupted"}:
                issues.append(f"Faltan contadores de {name}")
            if summary["bad"] or summary["outside_window"]:
                issues.append(f"Registros mal formados o fuera de la ventana en {name}")
            if entry["invalid"] or entry["queue_dropped"]:
                warnings.append(f"Hubo descartes en {name}")
            if stream != STATE:
                clock = timing(conn.execute(
                    "SELECT host_ns, sdk_time, sdk_ns FROM events WHERE stream=? ORDER BY sequence", (stream,)
                ), stream, start, end)
                entry["max_host_gap_ms"] = clock["max_host_gap_ms"]
                if stream not in (CURRENT, PREDICTED):
                    entry.update(clock)
                    if any(entry[key] for key in ("sdk_time_missing", "sdk_time_regressions", "sdk_time_repeats")):
                        warnings.append(f"Tiempos SDK ausentes, repetidos o fuera de orden en {name}")
                if stream != VSYNC and total and entry["max_host_gap_ms"] > 250:
                    warnings.append(f"Intervalo sin muestras mayor de 250 ms en {name} ({entry['max_host_gap_ms']} ms)")
            if stream in required and not total:
                issues.append(f"Sin muestras de {name}")
            if stream in (CURRENT, PREDICTED):
                entry["valid_pose"] = summary["pose_ok"] or 0
                entry["stable"] = summary["stable"] or 0
                entry["unknown_status"] = summary["unknown_status"] or 0
                entry["query_errors"] = total - entry["valid_pose"]
                if mode == "rig" and not entry["valid_pose"]:
                    issues.append(f"Sin poses consultadas con éxito en {name}")
                if entry["query_errors"]:
                    warnings.append(f"El SDK devolvió errores de consulta en {name}")
                if total and not entry["stable"]:
                    warnings.append(f"El SDK no informó poses estables en {name}")
            if stream == RGB:
                for col in ("gaps", "repeats", "reversals"):
                    val = meta.get(f"rgb_source_{col}")
                    entry[f"source_sequence_{col}"] = int(val) if val is not None else None
                if any(entry[f"source_sequence_{col}"] for col in ("gaps", "repeats", "reversals")):
                    warnings.append("La secuencia del SDK RGB tiene saltos, duplicados o inversiones")
            if stream == STEREO:
                for key in ("pair0", "pair1", *PLANES, "incomplete"):
                    entry[key] = summary[key] or 0
                required_planes = {"stereo": "pair0", "stereo_rgb": "pair0", "left0": "left0", "right0": "right0"}
                requested = required_planes.get(mode)
                if requested:
                    if not entry[requested]:
                        issues.append(f"Sin imágenes grayscale en {requested}")
                    if entry[requested] != total:
                        warnings.append("El SDK entregó callbacks grayscale con planos solicitados ausentes")
                elif stream in required:
                    if not entry["pair0"] + entry["pair1"]:
                        issues.append("Sin un par estéreo completo")
                    if entry["incomplete"]:
                        warnings.append("El SDK entregó callbacks estéreo con planos solicitados ausentes")
            streams[name] = entry
        for key in ("eco_brightness_rc", "eco_duty_rc", "eco_volume_rc", "eco_film_rc",
                    "auto_exposure_rc", "rgb_stop_rc", "device_stop_rc", "sdk_shutdown_rc"):
            if int(meta.get(key, 0)):
                warnings.append(f"{key}={meta[key]}")
        if meta.get("wal_stop_reason"):
            issues.append(f"La captura se detuvo por seguridad SQLite/almacenamiento ({meta['wal_stop_reason']})")
        if int(meta.get("wal_starvation_events", 0)) > 0:
            warnings.append(f"Se detectaron {meta['wal_starvation_events']} eventos de bloqueo de checkpoint WAL")
        wal_file = root / f"{DB}-wal"
        if wal_file.is_file() and wal_file.stat().st_size > 0:
            warnings.append(f"El archivo session.sqlite3-wal conserva {wal_file.stat().st_size} bytes sin consolidar")
        skipped = int(meta.get("pose_poll_skipped_ticks", 0))
        if skipped:
            warnings.append(f"El reloj de consulta omitió {skipped} ticks de pose")
        if deep and any(r[0] != "ok" for r in conn.execute("PRAGMA integrity_check")):
            issues.append("SQLite detectó daños estructurales")
        return {"format": "anda-multisensor/1", "valid": not issues, "duration_s": elapsed,
                "streams": streams, "errors": issues, "warnings": warnings, "metadata": meta}


def legacy_rows(root, filename):
    with (root / filename).open(encoding="utf-8") as source:
        for line in source:
            if line.strip():
                yield json.loads(line)


def legacy_image(root, relative):
    path = (root / relative).resolve()
    if not path.is_relative_to(root.resolve()):
        raise ValueError("Ruta RGB fuera de la sesión anterior")
    return path


def inspect_legacy(root):
    poses = frames = imu = missing = 0
    for row in legacy_rows(root, "poses.jsonl"):
        poses += 1
        imu += len(row.get("imu") or []) == 6
    for row in legacy_rows(root, "frames.jsonl"):
        frames += 1
        file = legacy_image(root, row["file"])
        missing += not file.is_file() or file.stat().st_size == 0
    issues = []
    if missing:
        issues.append(f"Faltan {missing} imágenes RGB o están vacías")
    if not poses or not frames:
        issues.append("Faltan poses o imágenes RGB")
    return {"format": "anda-v030", "valid": not issues,
            "streams": {"rgb": {"written": frames - missing}, "pose_legacy": {"written": poses},
                        "imu_in_pose": {"written": imu}},
            "errors": issues, "warnings": ["La IMU está asociada a poses; no es un flujo independiente."]}


def inspect(root, deep=False):
    if (root / DB).is_file():
        try:
            return inspect_multisensor(root, deep)
        except sqlite3.OperationalError as error:
            wal_file = root / f"{DB}-wal"
            if wal_file.is_file() and wal_file.stat().st_size > 0:
                raise ValueError(
                    f"No se pudo leer {root / DB} en modo solo lectura con WAL pendiente "
                    f"({wal_file.stat().st_size} bytes): {error}. Ejecuta `anda-recorder recover {root}`."
                ) from error
            raise
    return inspect_legacy(root)


def display(report, as_json=False):
    if as_json:
        print(json.dumps(report, ensure_ascii=False, indent=2))
        return
    print(f"{report['format']} · {'VÁLIDA' if report['valid'] else 'NO VÁLIDA'}")
    if report.get("duration_s") is not None:
        print(f"Duración  {report['duration_s']:.3f} s")
    if report["format"] == "anda-multisensor/1":
        print(f"{'Flujo':18} {'Guardadas':>10} {'Recibidas':>10} {'Inválidas':>10} {'Cola llena':>10} {'Hz':>8}")
        for name, s in report["streams"].items():
            print(f"{name:18} {s['written']:10} {str(s['received']):>10} {str(s['invalid']):>10} "
                  f"{str(s['queue_dropped']):>10} {str(s['hz']):>8}")
        s = report["streams"]["stereo"]
        print(f"Estéreo  {s['pair0']} pares 0, {s['pair1']} pares 1, "
              f"{s['left0'] + s['left1']} planos izq., {s['right0'] + s['right1']} der.")
        rgb = report["streams"]["rgb"]
        print(f"RGB  {rgb['source_sequence_gaps']} saltos de secuencia SDK")
        for name in ("pose_current", "pose_predicted"):
            s = report["streams"][name]
            print(f"{name}  {s['valid_pose']} consultas OK, {s['stable']} estables, {s['query_errors']} errores")
    else:
        for name, stats in report["streams"].items():
            print(f"{name:18} {stats['written']:10}")
    for text in report["errors"] + report["warnings"]:
        print(f"• {text}")


def export_media(entry, payload, destination):
    name, seq = entry["stream"], entry["sequence"]
    if name == "rgb":
        relative = f"rgb/{seq:08d}.jpg"
        (destination / relative).write_bytes(payload)
        entry["file"] = relative
    elif name == "stereo":
        files, offset = {}, 0
        size = entry["width"] * entry["height"]
        header = f"P5\n{entry['width']} {entry['height']}\n255\n".encode("ascii")
        for bit, plane in enumerate(PLANES):
            if entry["mask"] & (1 << bit):
                relative = f"stereo/{seq:08d}_{plane}.pgm"
                with (destination / relative).open("wb") as image:
                    image.write(header)
                    image.write(payload[offset:offset + size])
                files[plane] = relative
                offset += size
        entry["files"] = files


def new_events(root, names, destination, limit):
    with connect(root) as conn:
        meta = metadata(conn)
        if destination:
            if meta.get("calibration_file"):
                shutil.copyfile(root / meta["calibration_file"], destination / "calibration.source")
            (destination / "metadata.json").write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
        selected = tuple(STREAMS.index(name) + 1 for name in names)
        columns = "stream, sequence, host_ns, sdk_time, sdk_ns, sdk_sequence, query_end_ns, width, height, mask, result, status, state_id, state_value"
        payload_column = "payload" if destination else "CASE WHEN stream NOT IN (1,2) THEN payload END AS payload"
        placeholders = ",".join("?" for _ in selected)
        query = f"""SELECT {columns}, length(payload) AS payload_bytes, {payload_column}
                    FROM events WHERE stream IN ({placeholders})
                    ORDER BY host_ns, stream, sequence"""
        for row in itertools.islice(conn.execute(query, selected), limit):
            entry = {key: value for key, value in dict(row).items() if value is not None and key != "payload"}
            entry["stream"] = STREAMS[row["stream"] - 1]
            if row["stream"] in (IMU, VIO, CURRENT, PREDICTED) and row["payload"] is not None:
                values = struct.unpack("<6f" if row["stream"] == IMU else "<7f", row["payload"])
                entry["values"] = [v if math.isfinite(v) else None for v in values]
            if destination:
                export_media(entry, row["payload"], destination)
            yield entry


def legacy_events(root, destination, limit):
    import heapq

    def rows(filename, stream, clock):
        for row in legacy_rows(root, filename):
            yield dict(row, stream=stream, host_ns=row.get(clock, 0))

    data = heapq.merge(rows("poses.jsonl", "pose_legacy", "mono_ns"),
                       rows("frames.jsonl", "rgb", "capture_mono_ns"), key=lambda row: row["host_ns"])
    if destination and (root / "meta.json").is_file():
        shutil.copyfile(root / "meta.json", destination / "metadata.json")
    for i, entry in enumerate(itertools.islice(data, limit)):
        if destination and entry["stream"] == "rgb":
            relative = f"rgb/{i:08d}.jpg"
            shutil.copyfile(legacy_image(root, entry["file"]), destination / relative)
            entry["file"] = relative
        yield entry


def replay(args):
    root = session_path(args.session)
    destination = args.export
    if destination:
        destination.mkdir()
        (destination / "rgb").mkdir()
        if (root / DB).is_file():
            (destination / "stereo").mkdir()
    if (root / DB).is_file():
        events = new_events(root, args.streams or STREAMS, destination, args.limit)
    else:
        if args.streams:
            raise ValueError("--stream solo está disponible para sesiones multisensor")
        events = legacy_events(root, destination, args.limit)
    base = None
    started = time.monotonic_ns()
    with contextlib.ExitStack() as stack:
        output = stack.enter_context((destination / "events.jsonl").open("x", encoding="utf-8")) if destination else sys.stdout
        for event in events:
            if args.realtime:
                if base is None:
                    base = event["host_ns"]
                    started = time.monotonic_ns()
                delay = event["host_ns"] - base - (time.monotonic_ns() - started)
                if delay > 0:
                    time.sleep(delay / 1e9)
            print(json.dumps(event, ensure_ascii=False, allow_nan=False), file=output, flush=args.realtime)
    if destination:
        print(f"Exportación en {destination}")
    return 0


def require_volume():
    if not VOLUME.is_mount():
        raise ValueError(f"Monta el disco externo en {VOLUME}")
    for path in (DATASET, RUNTIME):
        path.mkdir(parents=True, exist_ok=True)
        if not path.resolve().is_relative_to(VOLUME) or path.stat().st_dev != VOLUME.stat().st_dev:
            raise ValueError(f"{path} debe estar en el disco HumanDev")


@contextlib.contextmanager
def recorder_lock():
    require_volume()
    with (RUNTIME / "recorder.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise ValueError("Hay otra instancia de ANDA Recorder en ejecución") from error
        yield lock


def build(force=False, runtime=RUNTIME):
    sdk_inputs = [SDK / "include/viture_version.h", SDK / "aarch64/libglasses.dylib"]
    inputs = (*NATIVE.iterdir(), *sdk_inputs)
    executable = runtime / EXECUTABLE.relative_to(RUNTIME)
    build_stamp = runtime / "sdk-path.txt"
    if (force or not executable.is_file() or not build_stamp.is_file()
            or build_stamp.read_text() != str(SDK)
            or any(p.stat().st_mtime_ns > executable.stat().st_mtime_ns for p in inputs)):
        subprocess.run([str(NATIVE / "build.sh"), str(runtime)], check=True,
                       env={**os.environ, "VITURE_SDK_DIR": str(SDK)})
        build_stamp.write_text(str(SDK))
    return executable


def usb_devices(nodes):
    for node in nodes:
        if node.get("idVendor") == 0x35CA:
            name = node.get("USB Product Name") or node.get("IORegistryEntryName", "")
            if node.get("idProduct") == 0x1104 or "luma ultra" in name.casefold():
                yield name or "VITURE Luma Ultra"
        yield from usb_devices(node.get("IORegistryEntryChildren", ()))


def connected_lumas():
    # A Luma Ultra and its USB camera usually sit behind the glasses' own USB hub.
    usb = plistlib.loads(subprocess.check_output(
        ["/usr/sbin/ioreg", "-a", "-r", "-c", "IOUSBHostDevice"], timeout=5))
    return list(usb_devices(usb))


CAMERA_EXECUTABLE = re.compile(
    r"(?:anda-sensor-recorder|AndaAR(?:_v\w+)?|anda_ar_v030|"
    r"viture_\w+|rgb_ros|ros_bridge)(?:\.py)?", re.I)


def camera_processes(process_rows):
    """Match live executables and direct Python entry points, not shell command strings."""
    for row in process_rows:
        pid, state, command = row.strip().split(maxsplit=2)
        if state.startswith("Z"):
            continue
        if CAMERA_EXECUTABLE.fullmatch(Path(command).name):
            yield pid, Path(command).name
        elif re.fullmatch(r"python(?:[0-9.]+)?", Path(command).name, re.I):
            args = subprocess.run(["/bin/ps", "-ww", "-p", pid, "-o", "args="],
                                  text=True, capture_output=True, timeout=5).stdout.strip()
            if args.startswith(command+" "):
                args = Path(command).name + args[len(command):]
            try:
                argv = shlex.split(args)
            except ValueError:
                continue
            if not argv:
                continue
            arguments = [arg for arg in argv[1:] if arg not in ("-B", "-u", "-I", "-E", "-s", "-S")]
            if not arguments:
                continue
            entry = Path(arguments[1] if arguments[0] == "-m" and len(arguments) > 1 else arguments[0]).name
            if CAMERA_EXECUTABLE.fullmatch(entry) or (entry == "ros2" and
                                                     arguments[1:3] == ["launch", "anda_ar_v03"]):
                yield pid, entry


def check_live_device():
    devices = connected_lumas()
    if not devices:
        raise ValueError("No se detecta una Luma Ultra por USB. Comprueba el cable de datos.")
    if len(devices) != 1:
        raise ValueError("Conecta una sola Luma Ultra para calibrar.")
    rows = subprocess.check_output(["/bin/ps", "-axo", "pid=,stat=,comm="], text=True, timeout=5)
    consumer = next(camera_processes(rows.splitlines()), None)
    if consumer:
        pid, name = consumer
        raise ValueError(f"Las gafas están reservadas por {name} (PID {pid}). Libéralas antes de abrirlas.")
    # Also catch SDK consumers outside the known ANDA entry points.
    sdk_users = subprocess.run(["/usr/sbin/lsof", "-t", str(SDK / "aarch64/libglasses.dylib")],
                               text=True, capture_output=True, timeout=5)
    if sdk_users.stdout.strip():
        pids = ", ".join(sdk_users.stdout.split())
        raise ValueError(f"Otro proceso tiene cargado el SDK VITURE (PID {pids}). Libera las gafas antes de abrirlas.")


def record_session(args):
    live = getattr(args, "live_db", False)
    with recorder_lock() as lock:
        if live:
            root = args.output.resolve()
            if not root.is_relative_to(VOLUME / "ANDA/Calibraciones"):
                raise ValueError("La fuente de calibración debe quedar en ANDA/Calibraciones")
            check_live_device()
        else:
            name = args.name or dt.datetime.now().strftime("sesion-%Y%m%d-%H%M%S")
            if not re.fullmatch(r"[\w][\w.-]{0,95}", name):
                raise ValueError("Nombre de sesión inválido. Usa letras, números, guiones o puntos internos.")
            root = DATASET / name
        if root.exists():
            raise ValueError(f"Ya existe {root}")
        runtime = RUNTIME / "charuco" if live else RUNTIME
        executable = build(runtime=runtime)
        revision = ARCHIVE_COMMIT
        if not re.fullmatch(r"[0-9a-f]{40}", revision):
            if (ROOT / ".git").exists():
                revision = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
            else:
                revision = "unknown"
        if live:
            ready, _, _ = select.select([sys.stdin], [], [], 0)
            if ready and not os.read(sys.stdin.fileno(), 1):
                return 0
            check_live_device()
        command = [str(executable), str(root), str(args.duration), str(args.predict_ms),
                   str(int(args.viewer)), str(args.calibration.resolve()) if args.calibration else "",
                   revision]
        if live:
            command.extend(("--live-db", args.mode))
        process = subprocess.Popen(command, cwd=runtime, env={**os.environ, "TMPDIR": str(runtime)},
                                   pass_fds=(lock.fileno(),), stdin=subprocess.DEVNULL if live else None)
        previous = {}

        def stop(signum, _frame):
            if process.poll() is None:
                with contextlib.suppress(ProcessLookupError):
                    process.send_signal(signum)

        try:
            for sig in (signal.SIGINT, signal.SIGTERM):
                previous[sig] = signal.signal(sig, stop)
            if live:
                while process.poll() is None:
                    ready, _, _ = select.select([sys.stdin], [], [], 0.25)
                    if ready and not os.read(sys.stdin.fileno(), 1):
                        stop(signal.SIGTERM, None)
                        break
            status = process.wait()
        finally:
            for sig, handler in previous.items():
                signal.signal(sig, handler)
        if (root / DB).exists():
            report = inspect(root)
            print(root)
            display(report)
            if not report["valid"] and status == 0:
                return 1
        return status


def positive_float(raw):
    value = float(raw)
    if not math.isfinite(value) or value <= 0:
        raise argparse.ArgumentTypeError("Ingresa un número positivo y finito")
    return value


def positive_int(raw):
    value = int(raw)
    if value <= 0:
        raise argparse.ArgumentTypeError("Ingresa un entero positivo")
    return value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    record = commands.add_parser("record", help="Graba en HumanDev con el perfil ECO")
    record.add_argument("--duration", type=positive_float, default=25, metavar="SEGUNDOS")
    record.add_argument("--name", help="Nombre nuevo de la sesión")
    record.add_argument("--viewer", action="store_true", help="Vista previa RGB y estéreo en el Mac")
    record.add_argument("--predict-ms", type=positive_float, default=12.0, metavar="MS")
    record.add_argument("--calibration", type=Path, help="Adjunta un archivo de calibración medido")
    live = commands.add_parser("calibration-source", help="Captura para la aplicación ChArUco hasta cerrar stdin")
    live.add_argument("output", type=Path)
    live.add_argument("--mode", choices=("rgb", "left0", "right0", "stereo", "stereo_rgb", "rig"), default="rig")
    live.set_defaults(live_db=True, duration=3600.0, predict_ms=12.0, viewer=False, calibration=None)
    commands.add_parser("build", help="Compila usando el SDK instalado, sin abrir las gafas")
    check = commands.add_parser("inspect", help="Cuenta las muestras y verifica la sesión")
    check.add_argument("session", type=Path)
    check.add_argument("--json", action="store_true")
    check.add_argument("--deep", action="store_true", help="Comprueba también las páginas SQLite")
    check.add_argument("--strict", action="store_true", help="Devuelve error ante advertencias además de errores")
    rec = commands.add_parser("recover", help="Consolida un WAL pendiente tras una interrupción abrupta")
    rec.add_argument("session", type=Path)
    rec.add_argument("--json", action="store_true")
    play = commands.add_parser("replay", help="Reproduce la línea temporal o exporta muestras e imágenes")
    play.add_argument("session", type=Path)
    play.add_argument("--stream", dest="streams", action="append", choices=STREAMS)
    play.add_argument("--limit", type=positive_int)
    play.add_argument("--realtime", action="store_true", help="Respeta los intervalos monotónicos del host")
    play.add_argument("--export", type=Path, help="Crea una carpeta nueva con JSONL, JPEG y PGM")
    args = parser.parse_args()
    try:
        if args.command in ("record", "calibration-source"):
            return record_session(args)
        if args.command == "build":
            with recorder_lock():
                build(force=True)
            return 0
        if args.command == "inspect":
            report = inspect(session_path(args.session), deep=args.deep)
            display(report, args.json)
            return int(not report["valid"] or (args.strict and bool(report["warnings"])))
        if args.command == "recover":
            res = recover_wal(session_path(args.session))
            if args.json:
                print(json.dumps(res, ensure_ascii=False, indent=2))
            else:
                print(f"WAL recover: busy={res['checkpoint_busy']} frames={res['checkpointed_frames']}/{res['log_frames']} "
                      f"wal_restante={res['wal_bytes_remaining']}B integrity={res['integrity_check']}")
            return int(not res["valid"])
        return replay(args)
    except BrokenPipeError:
        return 0
    except KeyboardInterrupt:
        return 130
    except (OSError, ValueError, sqlite3.Error, KeyError, TypeError, struct.error, subprocess.SubprocessError) as error:
        print(f"ANDA Recorder: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())

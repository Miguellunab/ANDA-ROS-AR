"""Reproducción e informe de una sesión ANDA LAB.

  python -m anda_ar_v03.lab_replay informe SESION          pérdidas, reinicios, CPU, temperatura y latencia
  python -m anda_ar_v03.lab_replay stream SESION/sensores_1.bin | anda_engine CFG ... sync=1
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import struct
import sys
from typing import Any, BinaryIO, Dict, Iterator, List

import cv2
import numpy as np

from anda_ar_v03.lab_record import pack, read_packets


def expand(src: BinaryIO, out: BinaryIO) -> int:
    """'J' -> 'F' (formato de entrada del motor). Devuelve el número de pares."""
    frames = 0
    for kind, t_ns, sent_ns, body in read_packets(src):
        if kind == b"J":
            w, h, nl, nr = struct.unpack_from("<IIII", body)
            left = cv2.imdecode(np.frombuffer(body, np.uint8, nl, 16), cv2.IMREAD_GRAYSCALE)
            right = cv2.imdecode(np.frombuffer(body, np.uint8, nr, 16 + nl), cv2.IMREAD_GRAYSCALE)
            kind, body = b"F", struct.pack("<II", w, h) + left.tobytes() + right.tobytes()
            frames += 1
        out.write(pack(kind, t_ns, sent_ns, body))
    return frames


def _jsonl(path: Path) -> Iterator[Dict[str, Any]]:
    if not path.is_file():
        return
    with path.open(encoding="utf-8", errors="replace") as fp:
        for line in fp:
            try:
                rec = json.loads(line)
            except ValueError:
                continue
            if isinstance(rec, dict):
                yield rec


def _median_max(values: List[float]) -> str:
    return "sin datos" if not values else f"mediana {np.median(values):.1f}, máximo {max(values):.1f}"


def lines_summary(lines: List[Dict[str, Any]], system: List[Dict[str, Any]]) -> List[str]:
    """Si se ancló, cuánto hubo líneas en pantalla y, si no, por qué (campo ``lab`` de lines.jsonl)."""
    recs = [r for r in lines if "lab" in r]
    if not recs:
        return ["Anclado: no consta (sesión sin diagnóstico de líneas)"]
    end = max([recs[-1]["mono_ns"]] + [r["mono_ns"] for r in system])
    spent: Dict[str, float] = {}
    for r, nxt in zip(recs, [x["mono_ns"] for x in recs[1:]] + [end]):
        key = r["lab"].split(" (")[0]
        key = "mirada demasiado alta" if key.startswith("mirada ") else key
        spent[key] = spent.get(key, 0.0) + (nxt - r["mono_ns"]) * 1e-9
    armed = next((r for r in recs if not r["lab"].startswith("sin anclar")), None)
    out = ["Anclado: NO" if armed is None else f"Anclado: sí, a los {(armed['mono_ns'] - recs[0]['mono_ns']) * 1e-9:.0f} s",
           f"Con líneas en pantalla: {spent.pop('líneas en pantalla', 0.0):.0f} s"]
    out += [f"  sin líneas {v:.0f} s: {k}" for k, v in sorted(spent.items(), key=lambda kv: -kv[1])[:4] if v >= 0.5]
    return out


def report(session: Path) -> str:
    # Motor: tramos sin pose válida (tiempo de sensor), después de la primera válida.
    losses, lost_since, first, last, resets, epochs, poses = [], None, None, None, 0, set(), 0
    for r in _jsonl(session / "motor.jsonl"):
        if r.get("k") == "p":
            t = r["t"] * 1e-9
            if r.get("valid"):
                first = t if first is None else first
                if lost_since is not None:
                    losses.append((lost_since - first, t - lost_since))
                    lost_since = None
                epochs.add(r.get("e"))
                poses += 1
            elif first is not None and lost_since is None:
                lost_since = t
            last = t
        elif r.get("k") in ("s", "end"):
            resets = max(resets, int(r.get("resets", 0)))
    if lost_since is not None:
        losses.append((lost_since - first, last - lost_since))

    system = list(_jsonl(session / "system.jsonl"))
    cpu: Dict[str, List[float]] = {}
    for r in system:
        for name, v in r.get("cpu", {}).items():
            cpu.setdefault(name, []).append(v)
    events: Dict[str, int] = {}
    for f in sorted(session.glob("core_*/events.jsonl")):
        for r in _jsonl(f):
            events[r.get("type", "?")] = events.get(r.get("type", "?"), 0) + 1
    lines = list(_jsonl(session / "lines.jsonl"))

    out = [f"Sesión {session.name}"]
    out.append(f"Duración con pose: {0 if first is None else last - first:.0f} s; poses válidas: {poses}")
    out += lines_summary(lines, system)
    out.append(f"Pérdidas del motor: {len(losses)}, {sum(d for _, d in losses):.1f} s en total; reinicios: {resets}; "
               f"mundos distintos: {len(epochs)}")
    out += [f"  a los {t:6.1f} s, durante {d:.2f} s" for t, d in losses[:30]]
    out.append(f"Temperatura (°C): {_median_max([r['temp_c'] for r in system if r.get('temp_c') is not None])}")
    for name, v in sorted(cpu.items()):
        out.append(f"CPU {name} (%): {_median_max(v)}")
    out.append("Latencia pose→pantalla (ms): "
               + _median_max([r["native"]["pose_to_render_ms"] for r in system
                              if "pose_to_render_ms" in r.get("native", {})]))
    out.append("Cálculo de líneas p95 (ms): "
               + _median_max([r["core"]["plan_ms_p95"] for r in system if "plan_ms_p95" in r.get("core", {})]))
    for name in ("LAB_ARMED", "LAB_ARM_FORCED", "CORE_TRACKING_LOST", "CORE_TRACKER_DEGRADED", "CORE_TRACKER_RECOVERED",
                 "CORE_RECENTER_RESET", "USER_INCIDENT_MARK"):
        if name in events:
            out.append(f"{name}: {events[name]}")
    for f in sorted(session.glob("sensores_*.bin")):
        out.append(f"{f.name}: {f.stat().st_size / (1 << 20):.0f} MB")
    return "\n".join(out)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("mode", choices=("informe", "stream"))
    ap.add_argument("path", type=Path)
    args = ap.parse_args()
    if args.mode == "informe":
        print(report(args.path))
    else:
        with args.path.open("rb") as src:
            expand(src, sys.stdout.buffer)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

"""Comparación antes/después del estimador de rumbo sobre grabaciones originales.

Uso (desde el worktree, con el Python 3.11 del entorno pixi):

    python -m anda_ar_v03.heading_compare eval  --out <dir>
    python -m anda_ar_v03.heading_compare video --session <dir sesión V0.3.4> --t0 12 --t1 38 --out <mp4>

"Antes" = ``heading_estimator=legacy`` (ventana fija 0.45 s, código de la prueba física). "Después" =
``gait_cycle``. Ambos reproducen las mismas poses/IMU grabadas con el mismo ``SpatialFloorCore``.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
import sys
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np

from anda_ar_v03.heading_metrics import compute_metrics, proxy_series, wrap
from anda_ar_v03.heading_replay import (
    HeadingTrace,
    first_tracking_loss_s,
    replay_heading,
    replay_heading_poses_only,
)

ROOT = Path("/Volumes/HumanDev/ANDA")
V034 = ROOT / "ANDA-V034-Recordings"
V033 = ROOT / "ANDA-V033-Recordings"
V030 = ROOT / "ANDA-V030-Recordings"

LEGACY = {"heading_estimator": "legacy"}
NEW: Dict[str, Any] = {}

# (etiqueta, tipo, ruta, t_max opcional) — la sesión problemática se recorta antes de su pérdida de tracking
# (el caso Carina lo trata otro equipo y el replay deja de ser fiel tras un recentrado).
def _targets() -> List[Tuple[str, str, Path, Optional[Tuple[float, float]]]]:
    tg: List[Tuple[str, str, Path, Optional[Tuple[float, float]]]] = [
        ("S2 problemática (101825) 0-39.5 s", "states", V034 / "session_20261210_101825", (0.0, 39.5)),
        ("S2 marcha lenta 15-33 s", "states", V034 / "session_20261210_101825", (15.0, 33.0)),
        ("S1 (101643) 0-48.5 s", "states", V034 / "session_20261210_101643", (0.0, 48.5)),
        ("B01 Cabeza estática", "poses", V030 / "B01_Cabeza_Estatica", None),
        ("B02 Caminata recta", "poses", V030 / "B02_Caminata_Recta", None),
        ("B03 Caminata abajo", "poses", V030 / "B03_Caminata_Abajo", None),
        ("B04 Caminata natural", "poses", V030 / "B04_Caminata_Natural", None),
    ]
    return tg


def _replay(kind: str, path: Path, overrides: Dict[str, Any], t_max: Optional[float], mode: Optional[str] = None) -> HeadingTrace:
    if kind == "states":
        return replay_heading(path, cfg_overrides=overrides, heading_mode=mode, t_max_s=t_max)
    return replay_heading_poses_only(path, cfg_overrides=overrides, heading_mode=mode)


def run_eval(out_dir: Path, extra_sessions: bool = True) -> Dict[str, Any]:
    out_dir.mkdir(parents=True, exist_ok=True)
    rows: List[Dict[str, Any]] = []
    cache: Dict[Tuple[str, str], HeadingTrace] = {}
    for label, kind, path, win in _targets():
        if not path.exists():
            continue
        t_max = win[1] if (win and kind == "states") else None
        t_lo = win[0] if win else 0.0
        for variant, ov in (("antes (legacy)", LEGACY), ("despues (gait_cycle)", NEW)):
            key = (str(path), variant + str(t_max))
            if key not in cache:
                cache[key] = _replay(kind, path, ov, t_max)
            m = compute_metrics(cache[key], t_lo, t_max if kind == "states" else None)
            d = m.as_dict()
            d.update({"set": label, "variant": variant})
            rows.append(d)
    extra: List[Dict[str, Any]] = []
    if extra_sessions:
        for base in (V034, V033):
            for sd in sorted(base.glob("session_*")):
                if (sd / "states.jsonl").is_file() and (sd / "poses.jsonl").is_file() and (sd / "meta.json").is_file():
                    if sd.name in ("session_20261210_101825", "session_20261210_101643"):
                        continue
                    loss = first_tracking_loss_s(sd)
                    t_max = (loss - 0.3) if loss is not None else None
                    try:
                        for variant, ov in (("antes (legacy)", LEGACY), ("despues (gait_cycle)", NEW)):
                            tr = replay_heading(sd, cfg_overrides=ov, t_max_s=t_max)
                            m = compute_metrics(tr, 3.0, t_max)
                            if m.walk_s < 8.0:
                                break
                            d = m.as_dict()
                            d.update({"set": f"{sd.parent.name[-4:-3]}…{sd.name[8:]}", "variant": variant, "t_max_s": t_max})
                            extra.append(d)
                    except Exception as exc:  # sesión incompleta: se omite sin ocultarlo
                        extra.append({"set": sd.name, "variant": "ERROR", "error": str(exc)})
    result = {"main": rows, "extra_sessions": extra}
    (out_dir / "metrics.json").write_text(json.dumps(result, indent=2, default=float), encoding="utf-8")
    with (out_dir / "metrics.csv").open("w", newline="", encoding="utf-8") as fh:
        cols = [
            "set", "variant", "duration_s", "walk_s", "path_m", "n_realign", "n_unnecessary", "n_flipflop",
            "track_travel_deg", "travel_deg_per_m", "err_mean_deg", "err_rms_deg", "err_p90_deg", "n_turns",
            "turn_resp_median_s",
        ]
        w = csv.DictWriter(fh, fieldnames=cols, extrasaction="ignore")
        w.writeheader()
        for r in rows + [x for x in extra if x.get("variant") != "ERROR"]:
            w.writerow(r)
    return result


def _fmt(v: Any, nd: int = 1) -> str:
    if v is None or (isinstance(v, float) and (math.isnan(v) or math.isinf(v))):
        return "—"
    return f"{v:.{nd}f}" if isinstance(v, float) else str(v)


def markdown_table(rows: List[Dict[str, Any]]) -> str:
    head = "| Conjunto | Variante | Marcha (s) | Trayecto (m) | Realineaciones | Innecesarias | Vaivenes | Giro total pista (°/m) | Error vs ref. (rms °) | Giros reales | Respuesta mediana (s) |\n|---|---|---|---|---|---|---|---|---|---|---|\n"
    body = ""
    for r in rows:
        body += (
            f"| {r['set']} | {r['variant']} | {_fmt(r['walk_s'],0)} | {_fmt(r['path_m'])} | {r['n_realign']} | "
            f"{r['n_unnecessary']} | {r['n_flipflop']} | {_fmt(r['travel_deg_per_m'],0)} | {_fmt(r['err_rms_deg'])} | "
            f"{r['n_turns']} | {_fmt(r.get('turn_resp_median_s'))} |\n"
        )
    return head + body


# ---------------------------------------------------------------- vídeo comparativo


def _collect(session: Path, overrides: Dict[str, Any], t1: float) -> Tuple[HeadingTrace, List[Dict[str, Any]]]:
    frames: List[Dict[str, Any]] = []

    def hook(t_rel: float, st: Any, core: Any) -> None:
        segs = []
        for ln in st.lines_snapshot:
            a, b = ln.endpoints_xy()
            segs.append((float(a[0]), float(a[1]), float(b[0]), float(b[1]), float(ln.local_opacity), bool(ln.is_retiring)))
        frames.append(
            {
                "t": float(t_rel),
                "pos": (float(st.pos_ros[0]), float(st.pos_ros[1])),
                "head": float(st.head_yaw_deg),
                "track": float(st.track_heading_deg),
                "segs": segs,
            }
        )

    tr = replay_heading(session, cfg_overrides=overrides, t_max_s=t1, on_step=hook)
    return tr, frames


PX_PER_M = 95.0


def _w2p(x: float, y: float, cx: float, cy: float, w: int, h: int) -> Tuple[int, int]:
    # arriba = +x (adelante), izquierda = +y (ROS)
    return int(w / 2 - (y - cy) * PX_PER_M), int(h / 2 - (x - cx) * PX_PER_M)


def _arrow(img: np.ndarray, p0: Tuple[int, int], deg: float, length_px: float, color: Tuple[int, int, int], th: int) -> None:
    # ángulo ROS: 0° = +x (arriba en pantalla), + = hacia +y (izquierda)
    dx = -math.sin(math.radians(deg)) * length_px
    dy = -math.cos(math.radians(deg)) * length_px
    cv2.arrowedLine(img, p0, (int(p0[0] + dx), int(p0[1] + dy)), color, th, cv2.LINE_AA, tipLength=0.18)


def _bev(frames: List[Dict[str, Any]], k: int, title: str, size: int, accent: Tuple[int, int, int], realigns: int, ref_deg: Optional[float]) -> np.ndarray:
    img = np.full((size, size, 3), (28, 26, 24), np.uint8)
    f = frames[k]
    cx, cy = f["pos"]
    for m in range(-6, 7):  # rejilla de 1 m anclada al mundo
        x = math.floor(cx) + m
        p0 = _w2p(x, cy - 4, cx, cy, size, size)
        p1 = _w2p(x, cy + 4, cx, cy, size, size)
        cv2.line(img, p0, p1, (48, 46, 44), 1)
        yv = math.floor(cy) + m
        q0 = _w2p(cx - 4, yv, cx, cy, size, size)
        q1 = _w2p(cx + 4, yv, cx, cy, size, size)
        cv2.line(img, q0, q1, (48, 46, 44), 1)
    trail = [g["pos"] for g in frames[max(0, k - 450): k + 1]]
    for a, b in zip(trail[:-1], trail[1:]):
        cv2.line(img, _w2p(a[0], a[1], cx, cy, size, size), _w2p(b[0], b[1], cx, cy, size, size), (170, 140, 60), 1, cv2.LINE_AA)
    for (x0, y0, x1, y1, op, ret) in f["segs"]:
        if op <= 0.03:
            continue
        col = tuple(int(c * min(1.0, op)) for c in ((90, 200, 110) if not ret else (70, 120, 80)))
        cv2.line(img, _w2p(x0, y0, cx, cy, size, size), _w2p(x1, y1, cx, cy, size, size), col, 5, cv2.LINE_AA)
    c0 = (size // 2, size // 2)
    if ref_deg is not None:
        _arrow(img, c0, ref_deg, 120, (200, 200, 200), 2)  # marcha real (referencia de ciclo completo)
    _arrow(img, c0, f["head"], 70, (60, 210, 240), 2)       # cabeza
    _arrow(img, c0, f["track"], 150, accent, 3)             # dirección de la pista (referencias verdes)
    cv2.circle(img, c0, 6, (255, 255, 255), -1, cv2.LINE_AA)
    cv2.rectangle(img, (0, 0), (size - 1, 34), (18, 18, 18), -1)
    cv2.putText(img, title, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, accent, 2, cv2.LINE_AA)
    cv2.putText(img, f"pista {f['track']:+.0f} deg | realineaciones {realigns}", (10, size - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.58, (235, 235, 235), 1, cv2.LINE_AA)
    return img


def _timeline(w: int, h: int, t0: float, t1: float, tc: float, legacy: HeadingTrace, new: HeadingTrace, prox: np.ndarray, head: np.ndarray, tt: np.ndarray) -> np.ndarray:
    img = np.full((h, w, 3), (22, 21, 20), np.uint8)
    lo, hi = -190.0, 60.0
    ml, mr, mt, mb = 70, 20, 56, 30

    def X(t: float) -> int:
        return int(ml + (t - t0) / (t1 - t0) * (w - ml - mr))

    def Y(a: float) -> int:
        return int(mt + (hi - a) / (hi - lo) * (h - mt - mb))

    for a in range(-180, 61, 30):
        cv2.line(img, (ml, Y(a)), (w - mr, Y(a)), (44, 43, 42), 1)
        cv2.putText(img, f"{a}", (28, Y(a) + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (150, 150, 150), 1, cv2.LINE_AA)
    for t in range(int(math.ceil(t0)), int(t1) + 1, 2):
        cv2.putText(img, f"{t}s", (X(t) - 10, h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (150, 150, 150), 1, cv2.LINE_AA)

    def draw(t_arr: np.ndarray, a_arr: np.ndarray, col: Tuple[int, int, int], th: int, step_style: bool = False) -> None:
        pts = [(X(t), Y(a)) for t, a in zip(t_arr, a_arr) if t0 <= t <= min(tc, t1) and not np.isnan(a)]
        for p, q in zip(pts[:-1], pts[1:]):
            if abs(p[1] - q[1]) < (h * 0.55):
                cv2.line(img, p, q, col, th, cv2.LINE_AA)

    def unwrap_near(arr: np.ndarray, ref: np.ndarray) -> np.ndarray:
        return np.where(np.isnan(arr), np.nan, ref + wrap(arr - ref))

    tl = np.asarray(legacy.t)
    center = np.where(np.isnan(prox), np.nan, prox)
    base_ref = np.nanmedian(prox) if np.isfinite(prox).any() else -60.0
    ref = np.where(np.isnan(center), base_ref, center)
    draw(tt, unwrap_near(head, ref), (60, 210, 240), 1)
    draw(tt, prox, (210, 210, 210), 2)
    draw(tl, unwrap_near(np.asarray(legacy.track_deg), ref), (80, 90, 235), 2)
    draw(np.asarray(new.t), unwrap_near(np.asarray(new.track_deg), ref), (110, 215, 110), 2)
    for tr_, col, yy, lab in ((legacy, (80, 90, 235), 34, "ANTES"), (new, (110, 215, 110), 46, "DESP.")):
        cv2.putText(img, lab, (8, yy + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.4, col, 1, cv2.LINE_AA)
        for te in tr_.realign_t:
            if t0 <= te <= min(tc, t1):
                cv2.line(img, (X(te), yy - 6), (X(te), yy + 6), col, 2)
    cv2.line(img, (X(tc), mt - 8), (X(tc), h - mb), (255, 255, 255), 1)
    leg = [("rumbo medio de marcha (ref. no causal)", (210, 210, 210)), ("cabeza", (60, 210, 240)), ("ANTES: pista de referencias", (80, 90, 235)), ("DESPUES: pista de referencias", (110, 215, 110))]
    x = ml
    for text, col in leg:
        cv2.line(img, (x, 14), (x + 22, 14), col, 3)
        cv2.putText(img, text, (x + 28, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (230, 230, 230), 1, cv2.LINE_AA)
        x += 52 + int(8.4 * len(text))
    cv2.putText(img, "grados (0 = +x del mundo)", (w - 260, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (130, 130, 130), 1, cv2.LINE_AA)
    return img


def render_comparison_video(session: Path, out_mp4: Path, t0: float, t1: float, fps: int = 30) -> Dict[str, Any]:
    legacy_tr, legacy_fr = _collect(session, LEGACY, t1 + 2.0)
    new_tr, new_fr = _collect(session, NEW, t1 + 2.0)
    tt = np.asarray(new_tr.t)
    prox_all = proxy_series(new_tr)
    head_all = np.asarray(new_tr.head_deg)
    # fotograma original grabado (desplazamiento vídeo↔t_rel a partir de video_stats.json)
    cap = None
    off = None
    vs = session / "video_stats.json"
    mp4s = sorted(session.glob("*.mp4"))
    states0 = json.loads((session / "states.jsonl").read_text(encoding="utf-8").splitlines()[0])
    if vs.is_file() and mp4s:
        st_ = json.loads(vs.read_text(encoding="utf-8"))
        off = (float(st_["first_write_mono_ns"]) - float(states0["mono_ns"])) * 1e-9 + float(states0["t_rel_s"])
        cap = cv2.VideoCapture(str(mp4s[0]))

    W, H = 1600, 920
    bev_size = 520
    out_mp4.parent.mkdir(parents=True, exist_ok=True)
    writer = None
    for fourcc in ("avc1", "mp4v"):
        wr = cv2.VideoWriter(str(out_mp4), cv2.VideoWriter_fourcc(*fourcc), float(fps), (W, H))
        if wr.isOpened():
            writer = wr
            break
    if writer is None:
        raise RuntimeError("No se pudo abrir el escritor de vídeo")
    n_frames = int((t1 - t0) * fps)
    idx_t = np.asarray([f["t"] for f in new_fr])
    idx_l = np.asarray([f["t"] for f in legacy_fr])
    for n in range(n_frames):
        tc = t0 + n / fps
        kn = int(np.clip(np.searchsorted(idx_t, tc), 0, len(new_fr) - 1))
        kl = int(np.clip(np.searchsorted(idx_l, tc), 0, len(legacy_fr) - 1))
        ref = float(prox_all[kn]) if not np.isnan(prox_all[kn]) else None
        rl = sum(1 for x in legacy_tr.realign_t if x <= tc)
        rn = sum(1 for x in new_tr.realign_t if x <= tc)
        canvas = np.full((H, W, 3), (14, 14, 14), np.uint8)
        cv2.putText(canvas, "ANDA | rumbo de las referencias en marcha lenta | sesion 20261210_101825", (16, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (240, 240, 240), 2, cv2.LINE_AA)
        cv2.putText(canvas, f"t = {tc:5.1f} s", (W - 170, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2, cv2.LINE_AA)
        a = _bev(legacy_fr, kl, "ANTES (ventana 0.45 s)", bev_size, (80, 90, 235), rl, ref)
        b = _bev(new_fr, kn, "DESPUES (ciclo completo)", bev_size, (110, 215, 110), rn, ref)
        canvas[48:48 + bev_size, 16:16 + bev_size] = a
        canvas[48:48 + bev_size, 16 + bev_size + 16: 16 + 2 * bev_size + 16] = b
        # panel derecho: grabación original + leyenda
        rx = 16 + 2 * bev_size + 32
        pw = W - rx - 16
        if cap is not None and off is not None:
            cap.set(cv2.CAP_PROP_POS_MSEC, max(0.0, (tc - off)) * 1000.0)
            ok, frm = cap.read()
            if ok:
                ph = int(pw * frm.shape[0] / frm.shape[1])
                canvas[48:48 + ph, rx:rx + pw] = cv2.resize(frm, (pw, ph), interpolation=cv2.INTER_AREA)
                cv2.putText(canvas, "Grabacion original de la prueba (version previa)", (rx, 48 + ph + 22), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (190, 190, 190), 1, cv2.LINE_AA)
        ty = 48 + 372
        lines = [
            "Mapa cenital fijo al mundo (arriba = +x). Mismas poses/IMU",
            "grabadas, mismo codigo; solo cambia el estimador de rumbo.",
            "Flecha verde/roja: direccion de las referencias. Amarilla:",
            "cabeza. Blanca: rumbo medio real de marcha (no causal).",
            "Las lineas quedan ancladas al mundo; cada realineacion",
            "crea una pista nueva y las anteriores se retiran.",
        ]
        for i, line in enumerate(lines):
            cv2.putText(canvas, line, (rx, ty + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (215, 215, 215), 1, cv2.LINE_AA)
        cv2.putText(canvas, f"Realineaciones   ANTES: {rl:2d}   DESPUES: {rn:2d}", (rx, ty + 22 * len(lines) + 22), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (255, 255, 255), 2, cv2.LINE_AA)
        tl = _timeline(W - 32, 300, t0, t1, tc, legacy_tr, new_tr, prox_all, head_all, tt)
        canvas[48 + bev_size + 12: 48 + bev_size + 12 + 300, 16:W - 16] = tl
        writer.write(canvas)
    writer.release()
    if cap is not None:
        cap.release()
    return {
        "frames": n_frames,
        "legacy_realign_in_window": sum(1 for x in legacy_tr.realign_t if t0 <= x <= t1),
        "new_realign_in_window": sum(1 for x in new_tr.realign_t if t0 <= x <= t1),
        "video_offset_s": off,
    }


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="Comparación antes/después del rumbo de marcha")
    sub = ap.add_subparsers(dest="cmd", required=True)
    pe = sub.add_parser("eval")
    pe.add_argument("--out", type=Path, required=True)
    pe.add_argument("--no-extra", action="store_true")
    pv = sub.add_parser("video")
    pv.add_argument("--session", type=Path, default=V034 / "session_20261210_101825")
    pv.add_argument("--t0", type=float, default=12.0)
    pv.add_argument("--t1", type=float, default=38.0)
    pv.add_argument("--out", type=Path, required=True)
    args = ap.parse_args(argv)
    if args.cmd == "eval":
        res = run_eval(args.out, extra_sessions=not args.no_extra)
        md = "## Conjuntos principales\n\n" + markdown_table(res["main"])
        ex = [r for r in res["extra_sessions"] if r.get("variant") != "ERROR"]
        if ex:
            md += "\n## Otras sesiones físicas (recortadas antes de su primera pérdida de tracking)\n\n" + markdown_table(ex)
        (args.out / "metrics.md").write_text(md, encoding="utf-8")
        print(md)
        return 0
    info = render_comparison_video(args.session, args.out, args.t0, args.t1)
    print(json.dumps(info, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())

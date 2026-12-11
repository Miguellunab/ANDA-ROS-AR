"""Informe de perdidas de seguimiento de una sesion grabada y comprobacion de integridad.

Para cada perdida: contexto antes/durante/despues (movimiento, desviacion de la fusion, IMU, estado de las
imagenes, carga de la placa, red, eventos) y una hoja de contacto con RGB + izquierda + derecha en instantes
clave.  Las banderas son pistas con sus numeros al lado; no reemplazan mirar las imagenes.
Salida: <sesion>/report/report.md, report.json, episode_NN_sheet.jpg y los fotogramas sueltos.
"""
from __future__ import annotations

import csv
import json
import math
from pathlib import Path
from typing import Dict, List, Optional

import numpy as np

import wire

try:
    import cv2
except Exception:  # pragma: no cover
    cv2 = None


def load_csv(path: Path) -> Dict[str, np.ndarray]:
    if not path.exists():
        return {}
    with open(path, newline="") as f:
        rd = csv.reader(f)
        try:
            cols = next(rd)
        except StopIteration:
            return {}
        rows = [r for r in rd if len(r) == len(cols)]
    if not rows:
        return {c: np.zeros(0) for c in cols}
    out = {}
    for i, c in enumerate(cols):
        try:
            out[c] = np.array([float(r[i]) for r in rows])
        except ValueError:
            out[c] = np.array([r[i] for r in rows])
    return out


def load_jsonl(path: Path) -> List[dict]:
    if not path.exists():
        return []
    out = []
    for line in path.read_text().splitlines():
        try:
            out.append(json.loads(line))
        except ValueError:
            pass
    return out


class Session:
    def __init__(self, d: Path):
        self.dir = Path(d)
        self.manifest = json.loads((self.dir / "manifest.json").read_text()) if (self.dir / "manifest.json").exists() else {}
        self.pose = load_csv(self.dir / "pose.csv")
        self.imu = load_csv(self.dir / "imu.csv")
        self.stats = load_csv(self.dir / "frame_stats.csv")
        self.clock = load_csv(self.dir / "clock.csv")
        self.events = load_jsonl(self.dir / "events.jsonl")
        self.perf = load_jsonl(self.dir / "perf.jsonl")
        self.rgb_idx = load_csv(self.dir / "rgb_index.csv")
        self.st_idx = load_csv(self.dir / "stereo_index.csv")
        self.t0 = int(self.pose["t_done_ns"][0]) if self.pose.get("t_done_ns") is not None and len(self.pose["t_done_ns"]) else 0

    def rel(self, ns) -> float:
        return (np.asarray(ns, dtype=float) - self.t0) * 1e-9

    # ---- imagenes bajo demanda desde wire_img.bin
    def read_msg(self, offset: int) -> Optional[wire.Msg]:
        with open(self.dir / "wire_img.bin", "rb") as f:
            f.seek(offset)
            hdr = f.read(wire.HDR.size)
            if len(hdr) < wire.HDR.size:
                return None
            magic, t, fl, _r, ln, ns = wire.HDR.unpack(hdr)
            if magic != wire.MAGIC:
                return None
            return wire.Msg(t, fl, ns, f.read(ln), offset)

    def nearest(self, kind: str, mono_ns: float):
        idx = self.rgb_idx if kind == "rgb" else self.st_idx
        if not idx or not len(idx.get("mono_ns", [])):
            return None
        i = int(np.argmin(np.abs(idx["mono_ns"] - mono_ns)))
        return i, float((idx["mono_ns"][i] - mono_ns) * 1e-9), int(idx["offset"][i])


def _pct(a, q):
    a = np.asarray(a, dtype=float)
    a = a[np.isfinite(a)]
    return float(np.percentile(a, q)) if len(a) else None


def _quat_ang(q):
    """Angulo (deg) entre cuaterniones consecutivos de una serie Nx4 (w,x,y,z)."""
    d = np.abs(np.sum(q[1:] * q[:-1], axis=1)).clip(0, 1)
    return np.degrees(2 * np.arccos(d))


def episodes_from_pose(S: Session, merge_s: float = 0.4, gap_s: float = 0.5) -> List[dict]:
    p = S.pose
    if not p or not len(p.get("t_done_ns", [])):
        return []
    t = p["t_done_ns"]
    bad = (p["rc"] != 0) | (p["status"] != 0)
    eps = []
    i = 0
    n = len(t)
    while i < n:
        if bad[i]:
            j = i
            while j + 1 < n and bad[j + 1]:
                j += 1
            eps.append({"t0": float(t[i]), "t1": float(t[j]), "kind": "perdida", "i0": i, "i1": j,
                        "rc": int(p["rc"][i]), "status": int(p["status"][i])})
            i = j + 1
        else:
            i += 1
    # huecos del propio flujo de pose (placa colgada, red cortada)
    dt = np.diff(t) * 1e-9
    for k in np.where(dt > gap_s)[0]:
        eps.append({"t0": float(t[k]), "t1": float(t[k + 1]), "kind": "hueco de pose", "i0": int(k), "i1": int(k + 1), "rc": 0, "status": 0})
    eps.sort(key=lambda e: e["t0"])
    merged: List[dict] = []
    for e in eps:
        if merged and (e["t0"] - merged[-1]["t1"]) * 1e-9 < merge_s:
            merged[-1]["t1"] = max(merged[-1]["t1"], e["t1"])
            merged[-1]["i1"] = max(merged[-1]["i1"], e["i1"])
        else:
            merged.append(dict(e))
    return merged


def window_stats(S: Session, a_ns: float, b_ns: float) -> dict:
    p = S.pose
    out: dict = {}
    if p and len(p["t_done_ns"]):
        m = (p["t_done_ns"] >= a_ns) & (p["t_done_ns"] < b_ns) & (p["rc"] == 0) & (p["status"] == 0)
        out["n_pose"] = int(m.sum())
        if m.sum() > 2:
            raw = np.stack([p[f"raw{i}"][m] for i in range(7)], axis=1)
            tt = p["t_done_ns"][m]
            dt = np.diff(tt) * 1e-9
            step = np.linalg.norm(np.diff(raw[:, :3], axis=0), axis=1) * 1000
            rot = _quat_ang(raw[:, 3:7])
            ok = (dt > 0) & (dt < 0.2)
            out["speed_mps_mean"] = float(np.mean(p["speed_mps"][m]))
            out["speed_mps_max"] = float(np.max(p["speed_mps"][m]))
            out["step_mm_p95"] = _pct(step[ok], 95)
            out["step_mm_max"] = float(step[ok].max()) if ok.any() else None
            out["rot_deg_per_s_p95"] = _pct((rot / np.maximum(dt, 1e-3))[ok], 95)
            out["rot_deg_step_max"] = float(rot[ok].max()) if ok.any() else None
            out["dev_mm_p95"] = _pct(p["dev_mm"][m], 95)
            out["dev_deg_p95"] = _pct(p["dev_deg"][m], 95)
            out["innov_mm_max"] = float(np.max(p["innov_mm"][m]))
            out["innov_deg_max"] = float(np.max(p["innov_deg"][m]))
            out["fusion_flags_seen"] = sorted({int(x) for x in p["fus_flags"][m] if x})
            out["drift_suspect_frac"] = float(np.mean(p["drift_suspect"][m]))
            out["poll_latency_ms_p95"] = _pct((p["t_done_ns"][m] - p["t_req_ns"][m]) * 1e-6, 95)
            out["lines_visible_frac"] = float(np.mean(p["lines_visible"][m]))
    imu = S.imu
    if imu and len(imu.get("mono_ns", [])):
        m = (imu["mono_ns"] >= a_ns) & (imu["mono_ns"] < b_ns)
        if m.sum() > 5:
            g = np.sqrt(imu["gx"][m] ** 2 + imu["gy"][m] ** 2 + imu["gz"][m] ** 2)
            acc = np.sqrt(imu["ax"][m] ** 2 + imu["ay"][m] ** 2 + imu["az"][m] ** 2)
            out["gyro_rad_s_mean"] = float(g.mean())
            out["gyro_rad_s_max"] = float(g.max())
            out["acc_norm_p95"] = _pct(acc, 95)
            out["acc_norm_dev_max"] = float(np.abs(acc - 9.81).max())
    st = S.stats
    if st and len(st.get("mono_ns", [])):
        for kind in ("rgb", "stereo_L", "stereo_R"):
            m = (st["kind"] == kind) & (st["mono_ns"] >= a_ns) & (st["mono_ns"] < b_ns)
            if m.sum():
                out[f"img_{kind}"] = {"n": int(m.sum()), "mean": float(st["mean"][m].mean()), "dark_frac": float(st["dark_frac"][m].mean()),
                                      "sat_frac": float(st["sat_frac"][m].mean()), "lapvar": float(np.median(st["lapvar"][m])),
                                      "tenengrad": float(np.median(st["tenengrad"][m]))}
    pf = [x for x in S.perf if a_ns <= x.get("mono_ns", 0) < b_ns]
    if pf:
        cpu_max = max((max(x["cpu"]) for x in pf if x.get("cpu")), default=None)
        out["cpu_core_max_pct"] = cpu_max
        out["proc_cpu_max_pct"] = max((x.get("proc_cpu") or 0 for x in pf), default=None)
        out["temp_c_max"] = max((x.get("temp_c") or 0 for x in pf), default=None)
        out["freq_mhz_min"] = min((x.get("freq_mhz") for x in pf if x.get("freq_mhz")), default=None)
        out["mem_avail_mb_min"] = min((x.get("mem_avail_mb") for x in pf if x.get("mem_avail_mb") is not None), default=None)
        out["wifi_dbm_min"] = min((x["wifi"]["level_dbm"] for x in pf if x.get("wifi")), default=None)
        out["img_drops_max"] = max((x["diag"]["img_drops"] for x in pf if x.get("diag")), default=None)
        top = {}
        for x in pf:
            for nm, pct in x.get("threads", []) + x.get("others", []):
                top[nm] = max(top.get(nm, 0), pct)
        out["hot"] = sorted(top.items(), key=lambda kv: -kv[1])[:5]
    return out


def session_baseline(S: Session) -> dict:
    b = {}
    st = S.stats
    if st and len(st.get("mono_ns", [])):
        for kind in ("rgb", "stereo_L", "stereo_R"):
            m = st["kind"] == kind
            if m.sum() > 5:
                b[kind] = {"mean": float(np.median(st["mean"][m])), "lapvar": float(np.median(st["lapvar"][m])),
                           "tenengrad": float(np.median(st["tenengrad"][m]))}
    return b


def flags_for(pre: dict, during: dict, base: dict) -> List[str]:
    f = []
    for kind in ("stereo_L", "stereo_R", "rgb"):
        k = f"img_{kind}"
        for w, label in ((pre, "antes"), (during, "durante")):
            s = w.get(k)
            if not s:
                continue
            if s["mean"] < 35 or s["dark_frac"] > 0.5:
                f.append(f"{kind} oscuro {label} (brillo {s['mean']:.0f}, {s['dark_frac']*100:.0f}% <20)")
            if s["sat_frac"] > 0.25:
                f.append(f"{kind} saturado {label} ({s['sat_frac']*100:.0f}% >235)")
            bl = base.get(kind)
            if bl and bl["lapvar"] > 0 and s["lapvar"] < 0.3 * bl["lapvar"]:
                f.append(f"{kind} borroso/sin textura {label} (nitidez {s['lapvar']:.0f} vs mediana {bl['lapvar']:.0f})")
            if bl and bl["tenengrad"] > 0 and s["tenengrad"] < 0.3 * bl["tenengrad"]:
                f.append(f"{kind} poca textura {label} (gradiente {s['tenengrad']:.0f} vs {bl['tenengrad']:.0f})")
    if pre.get("rot_deg_per_s_p95") and pre["rot_deg_per_s_p95"] > 150:
        f.append(f"giro rapido antes ({pre['rot_deg_per_s_p95']:.0f} °/s p95)")
    if pre.get("gyro_rad_s_max") and pre["gyro_rad_s_max"] > 4.0:
        f.append(f"giroscopo alto antes ({pre['gyro_rad_s_max']:.1f} rad/s)")
    if pre.get("speed_mps_max") and pre["speed_mps_max"] > 2.0:
        f.append(f"velocidad alta antes ({pre['speed_mps_max']:.1f} m/s)")
    if pre.get("acc_norm_dev_max") and pre["acc_norm_dev_max"] > 15:
        f.append(f"impacto/aceleracion fuerte antes (|a|-g max {pre['acc_norm_dev_max']:.0f} m/s2)")
    for w, label in ((pre, "antes"), (during, "durante")):
        if (w.get("cpu_core_max_pct") or 0) > 95:
            f.append(f"CPU de un nucleo >95% {label}; hilos: {w.get('hot')}")
        if (w.get("temp_c_max") or 0) > 75:
            f.append(f"temperatura {w['temp_c_max']:.0f} C {label}")
        if (w.get("mem_avail_mb_min") is not None) and w["mem_avail_mb_min"] < 120:
            f.append(f"poca RAM libre {label} ({w['mem_avail_mb_min']} MB)")
        if (w.get("img_drops_max") or 0) > 0:
            f.append(f"el emisor descarto imagenes por red lenta ({w['img_drops_max']} acumulados)")
        if w.get("wifi_dbm_min") is not None and w["wifi_dbm_min"] < -75:
            f.append(f"senal wifi baja {label} ({w['wifi_dbm_min']} dBm)")
    if (pre.get("poll_latency_ms_p95") or 0) > 20:
        f.append(f"consultas de pose lentas antes (p95 {pre['poll_latency_ms_p95']:.0f} ms)")
    if (pre.get("innov_deg_max") or 0) > 10 or (pre.get("innov_mm_max") or 0) > 100:
        f.append(f"salto de la pose cruda antes (innov {pre.get('innov_mm_max', 0):.0f} mm / {pre.get('innov_deg_max', 0):.1f} deg)")
    if pre.get("drift_suspect_frac", 0) > 0.05:
        f.append("deriva sospechosa antes (el nucleo vio velocidad con IMU quieta)")
    return f


def _label(img, text):
    cv2.putText(img, text, (6, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(img, text, (6, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
    return img


def frame_image(S: Session, kind: str, mono_ns: float, eye: str = "L"):
    """Devuelve (imagen BGR, desfase_s) del cuadro mas cercano, o (None, None)."""
    if cv2 is None:
        return None, None
    n = S.nearest("rgb" if kind == "rgb" else "stereo", mono_ns)
    if not n:
        return None, None
    _i, dt, off = n
    m = S.read_msg(off)
    if not m:
        return None, None
    if kind == "rgb":
        d = wire.decode_rgb(m.payload)
        img = cv2.imdecode(np.frombuffer(d["jpeg"], np.uint8), cv2.IMREAD_COLOR)
        return img, dt
    d = wire.decode_stereo(m.payload)
    pl = d["planes"].get(eye)
    if pl is None:
        return None, None
    g = np.frombuffer(pl, np.uint8).reshape(d["h"], d["w"])
    return cv2.cvtColor(g, cv2.COLOR_GRAY2BGR), dt


def make_sheet(S: Session, ep: dict, out_dir: Path, idx: int, pre: float, post: float) -> Optional[str]:
    if cv2 is None or not (len(S.rgb_idx.get("mono_ns", [])) or len(S.st_idx.get("mono_ns", []))):
        return None
    t0, t1 = ep["t0"], ep["t1"]
    marks = [("-%.1fs" % pre, t0 - pre * 1e9), ("-1.0s", t0 - 1e9), ("-0.4s", t0 - 0.4e9), ("-0.1s", t0 - 0.1e9),
             ("perdida", t0), ("mitad", (t0 + t1) / 2), ("recupera", t1), ("+%.1fs" % post, t1 + post * 1e9)]
    cells = []
    sub = out_dir / f"episode_{idx:02d}"
    sub.mkdir(exist_ok=True)
    W = 320
    for name, ns in marks:
        col = []
        for kind, eye, label in (("rgb", "L", "RGB"), ("stereo", "L", "L"), ("stereo", "R", "R")):
            img, dt = frame_image(S, kind, ns, eye)
            if img is None:
                img = np.zeros((int(W * 0.625), W, 3), np.uint8)
                _label(img, f"{label} sin imagen")
            else:
                cv2.imwrite(str(sub / f"{label}_{name.replace('+', 'p').replace('-', 'm')}.jpg"), img, [cv2.IMWRITE_JPEG_QUALITY, 90])
                h = int(img.shape[0] * W / img.shape[1])
                img = cv2.resize(img, (W, h))
                _label(img, f"{label} {name} ({dt*1000:+.0f} ms)")
            col.append(img)
        hmax = max(c.shape[0] for c in col)
        col = [cv2.copyMakeBorder(c, 0, hmax - c.shape[0], 0, 0, cv2.BORDER_CONSTANT) for c in col]
        cells.append(np.vstack(col))
    sheet = np.hstack(cells[:4])
    sheet2 = np.hstack(cells[4:])
    sheet = np.vstack([sheet, sheet2])
    path = out_dir / f"episode_{idx:02d}_sheet.jpg"
    cv2.imwrite(str(path), sheet, [cv2.IMWRITE_JPEG_QUALITY, 85])
    return path.name


def main(a) -> int:
    d = Path(a.session)
    if not (d / "manifest.json").exists():
        print(f"{d} no es una sesion (falta manifest.json)")
        return 1
    S = Session(d)
    out = d / "report"
    out.mkdir(exist_ok=True)
    eps = episodes_from_pose(S)
    base = session_baseline(S)
    pt = S.pose.get("t_done_ns", np.zeros(0))
    dur = float((pt[-1] - pt[0]) * 1e-9) if len(pt) > 1 else 0.0
    lost_total = sum((e["t1"] - e["t0"]) * 1e-9 for e in eps)
    rep = {"session": str(d), "duration_s": dur, "poses": int(len(pt)), "episodes": [], "lost_total_s": lost_total,
           "baseline_images": base, "marks": [e for e in S.events if e.get("kind") == "MARK"],
           "events_total": len(S.events), "manifest_counts": S.manifest.get("counts")}
    lines = [f"# Informe de diagnostico · {d.name}", "",
             f"- duracion de pose: {dur:.1f} s · poses: {len(pt)} · perdidas: **{len(eps)}** ({lost_total:.1f} s sin seguimiento, {100*lost_total/max(dur,1e-9):.1f} %)",
             f"- reloj: {len(S.clock.get('rtt_ns', []))} sincronizaciones, RTT mediana {(_pct(S.clock['rtt_ns'], 50) or 0)/1e6:.1f} ms" if S.clock and len(S.clock.get("rtt_ns", [])) else "- reloj: sin sincronizaciones",
             f"- marcas del operador: {len(rep['marks'])} " + ", ".join(f"t={S.rel(e['mono_ns']):.1f}s" for e in rep["marks"] if e.get("mono_ns")), ""]
    for k, e in enumerate(eps, 1):
        pre = window_stats(S, e["t0"] - a.pre * 1e9, e["t0"])
        dur_e = window_stats(S, e["t0"], e["t1"] + 1)
        post = window_stats(S, e["t1"], e["t1"] + a.post * 1e9)
        fl = flags_for(pre, dur_e, base)
        evs = [x for x in S.events if x.get("mono_ns") and e["t0"] - a.pre * 1e9 <= x["mono_ns"] <= e["t1"] + a.post * 1e9]
        sheet = None if a.no_sheets else make_sheet(S, e, out, k, a.pre, a.post)
        rec = {"n": k, "kind": e["kind"], "t0_s": float(S.rel(e["t0"])), "t1_s": float(S.rel(e["t1"])), "duration_s": (e["t1"] - e["t0"]) * 1e-9,
               "rc": e["rc"], "status": e["status"], "flags": fl, "pre": pre, "during": dur_e, "post": post, "sheet": sheet,
               "events": [{"t_s": float(S.rel(x["mono_ns"])), "kind": x["kind"], "detail": x.get("detail")} for x in evs]}
        rep["episodes"].append(rec)
        lines += [f"## Perdida {k}: {e['kind']} en t={rec['t0_s']:.2f} s, {rec['duration_s']:.2f} s (rc={e['rc']} status={e['status']})", ""]
        if fl:
            lines += ["Pistas (con sus numeros; contrastar con las imagenes):"] + [f"- {x}" for x in fl] + [""]
        else:
            lines += ["Sin pistas automaticas: revisar imagenes y eventos.", ""]
        for title, w in (("Antes", pre), ("Durante", dur_e), ("Despues", post)):
            lines.append(f"**{title}** " + json.dumps({kk: (round(v, 3) if isinstance(v, float) else v) for kk, v in w.items() if not isinstance(v, dict)}, ensure_ascii=False))
            for kk, v in w.items():
                if isinstance(v, dict):
                    lines.append(f"  - {kk}: " + json.dumps({a_: round(b_, 2) for a_, b_ in v.items()}))
        if evs:
            lines += ["", "Eventos en la ventana:"] + [f"- t={S.rel(x['mono_ns']):.2f}s {x['kind']}: {x.get('detail')}" for x in evs[:25]]
        if sheet:
            lines += ["", f"![hoja de contacto]({sheet})"]
        lines.append("")
    (out / "report.md").write_text("\n".join(lines))
    (out / "report.json").write_text(json.dumps(rep, indent=1, default=float))
    print("\n".join(lines[:60]))
    print(f"\ninforme en {out}")
    return 0


# ------------------------------------------------------------------------------------------- inspect
def inspect(d: Path, strict: bool = False) -> int:
    errors, warns = [], []
    S = Session(d)
    m = S.manifest
    if not m:
        errors.append("falta manifest.json")
    elif not m.get("closed"):
        warns.append("la sesion no se cerro limpiamente (manifest.closed=false): terminacion abrupta")
    counts = {"tel": {}, "img": {}}
    for ch, fn in (("tel", "wire_tel.bin"), ("img", "wire_img.bin")):
        p = d / fn
        if not p.exists():
            errors.append(f"falta {fn}")
            continue
        parser = wire.Parser()
        with open(p, "rb") as f:
            while True:
                b = f.read(1 << 20)
                if not b:
                    break
                for msg in parser.feed(b):
                    counts[ch][msg.name] = counts[ch].get(msg.name, 0) + 1
        if parser.errors:
            errors.append(f"{fn}: {parser.errors} errores de trama")
        if parser.buf:
            warns.append(f"{fn}: {len(parser.buf)} bytes finales incompletos")
    npose = len(S.pose.get("t_done_ns", []))
    if counts["tel"].get("pose", 0) != npose:
        warns.append(f"pose: wire={counts['tel'].get('pose', 0)} csv={npose}")
    for nm, idx in (("rgb", S.rgb_idx), ("stereo", S.st_idx)):
        if len(idx.get("offset", [])) != counts["img"].get(nm, 0):
            warns.append(f"{nm}: indice={len(idx.get('offset', []))} wire={counts['img'].get(nm, 0)}")
    if npose == 0:
        errors.append("sin poses")
    else:
        dt = np.diff(S.pose["t_done_ns"]) * 1e-9
        if len(dt) and dt.max() > 0.25:
            warns.append(f"hueco maximo entre poses: {dt.max():.2f} s ({int((dt > 0.25).sum())} huecos >250 ms)")
    if not len(S.clock.get("rtt_ns", [])):
        warns.append("sin sincronizacion de reloj")
    print(json.dumps({"session": str(d), "closed": m.get("closed"), "counts": counts, "poses_csv": npose, "errors": errors, "warnings": warns}, indent=1))
    return 1 if errors or (strict and warns) else 0

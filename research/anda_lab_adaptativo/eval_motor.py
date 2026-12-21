"""Evaluación offline del detector de pasos con la pose del motor VIO Lite de la placa (motor.jsonl, 200 Hz).

Compara con una referencia independiente: espectro de la aceleración del IMU (sensores_1.bin).
  python research/anda_lab_adaptativo/eval_motor.py SESION [SESION ...] [--json out.json]
"""
from __future__ import annotations
import argparse, json, struct, sys
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src/anda_ar_v03"))
from anda_ar_v03.gait_cadence import GaitCadenceTracker  # noqa: E402

DECIM_HZ = 60.0          # el rastreador se diseñó a 60 Hz; la pose llega a 200 Hz y se diezma por tiempo


def cargar_pose(ses: Path):
    t, p, q, ok = [], [], [], []
    for l in open(ses / "motor.jsonl", errors="replace"):
        if not l.startswith('{"k":"p"'):
            continue
        j = json.loads(l)
        t.append(j["t"] * 1e-9); p.append(j["p"]); q.append(j["q"]); ok.append(j["valid"] == 1 and j["s"] == "TRACKING")
    return np.array(t), np.array(p), np.array(q), np.array(ok)


def cargar_imu(ses: Path):
    f = ses / "sensores_1.bin"
    if not f.is_file():
        return None, None
    ts, ac = [], []
    H = struct.Struct("<c3xIqq")
    with open(f, "rb") as fp:
        while True:
            h = fp.read(H.size)
            if len(h) < H.size:
                break
            k, n, t_ns, _ = H.unpack(h)
            if n > 8 << 20:
                break
            b = fp.read(n)
            if len(b) < n:
                break
            if k == b"I" and n >= 48:
                v = struct.unpack_from("<6d", b)
                ts.append(t_ns * 1e-9); ac.append(v[3:6])
    return np.array(ts), np.array(ac)


def velocidad_horizontal(t, p, ok, win=1.0):
    """m/s horizontales sobre ventana de 1 s (solo con seguimiento). El eje vertical del motor es z."""
    v = np.zeros(len(t))
    j = 0
    for i in range(len(t)):
        while t[i] - t[j] > win:
            j += 1
        if ok[i] and ok[j] and t[i] > t[j]:
            v[i] = np.hypot(*(p[i, :2] - p[j, :2])) / (t[i] - t[j])
    return v


def referencia_imu(ti, ai, t0, t1, win=6.0, hop=1.0):
    """Cadencia (pasos/min) por pico espectral de |a| en 0,7–2,6 Hz; None si el pico es débil."""
    out = []
    if ti is None or len(ti) < 200:
        return out
    fs = (len(ti) - 1) / (ti[-1] - ti[0])
    n = np.linalg.norm(ai, axis=1)
    for a in np.arange(max(t0, ti[0]), t1 - win, hop):
        m = (ti >= a) & (ti < a + win)
        if m.sum() < win * fs * 0.8:
            continue
        x = n[m] - n[m].mean()
        x = x * np.hanning(len(x))
        nf = 1 << 15
        sp = np.abs(np.fft.rfft(x, nf)) ** 2
        fr = np.fft.rfftfreq(nf, 1 / fs)
        b = (fr >= 0.7) & (fr <= 2.6)
        i = np.argmax(sp[b]); f = fr[b][i]
        rel = sp[b][i] / (sp[b].sum() + 1e-12)
        out.append((a + win / 2, 60 * f, float(rel)))
    return out


def evaluar(ses: Path, verbose=True):
    t, p, q, ok = cargar_pose(ses)
    n = len(t)
    dt = np.diff(t)
    res = {"sesion": ses.name, "muestras": int(n), "dur_s": float(t[-1] - t[0]),
           "hz_mediana": float(1 / np.median(dt)), "hz_p99_hueco_ms": float(np.percentile(dt, 99) * 1e3),
           "hueco_max_ms": float(dt.max() * 1e3), "frac_ok": float(ok.mean())}
    v = velocidad_horizontal(t, p, ok)
    walking = np.zeros(n, bool)
    st = False
    for i in range(n):                      # histéresis 0,35 / 0,20 m/s
        st = (v[i] > 0.20) if st else (v[i] > 0.35)
        walking[i] = st
    tr = GaitCadenceTracker(fs_hz=DECIM_HZ)
    last = -1e9
    pasos, cad, conf, estable = [], [], [], []
    for i in range(n):
        if t[i] - last < 1.0 / DECIM_HZ - 1e-4:
            continue
        last = t[i]
        ev = tr.push_pose(t[i], int(t[i] * 1e9), float(p[i, 2]), bool(walking[i]), bool(ok[i]), float(v[i]))
        if ev is not None:
            pasos.append(ev.t_s)
        s = tr.snapshot()
        cad.append((t[i], s.cadence_spm, s.confidence, s.is_stable_walk))
    res["pasos"] = len(pasos)
    res["marcha_s"] = float(walking.sum() * np.median(dt))
    res["vel_media_marcha_mps"] = float(v[walking].mean()) if walking.any() else 0.0
    ivs = np.diff(pasos) if len(pasos) > 1 else np.array([])
    ivs = ivs[(ivs > 0.34) & (ivs < 1.75)]
    res["cadencia_pasos_mediana"] = float(60 / np.median(ivs)) if len(ivs) else None
    res["cv_intervalos_pct"] = float(100 * ivs.std() / ivs.mean()) if len(ivs) else None
    ca = np.array([(c[0], c[1] if c[1] else np.nan, c[2], c[3]) for c in cad])
    res["frac_estable_en_marcha"] = float(np.mean([c[3] for c in cad if walking[np.searchsorted(t, c[0]) - 1]])) if walking.any() else 0.0
    ti, ai = cargar_imu(ses)
    ref = referencia_imu(ti, ai, t[0], t[-1])
    # referencia solo en ventanas con marcha (≥70 % de la ventana)
    errs, rows = [], []
    for tc, rb, rel in ref:
        m = (t >= tc - 3) & (t < tc + 3)
        if not m.any() or walking[m].mean() < 0.7 or rel < 0.25:
            continue
        k = np.argmin(np.abs(ca[:, 0] - tc))
        c = ca[k, 1]
        if not np.isnan(c):
            errs.append(c - rb); rows.append((tc, rb, c, ca[k, 2], bool(ca[k, 3])))
    res["ventanas_ref"] = len(rows)
    ventanas_walk = sum(1 for tc, rb, rel in ref if walking[(t >= tc - 3) & (t < tc + 3)].mean() >= 0.7 and rel >= 0.25) if len(ref) else 0
    res["ventanas_ref_total_marcha"] = ventanas_walk
    if errs:
        e = np.array(errs)
        res["err_cad_mediana_spm"] = float(np.median(e)); res["err_cad_abs_p90_spm"] = float(np.percentile(np.abs(e), 90))
        res["ref_cad_media_spm"] = float(np.mean([r[1] for r in rows]))
    res["rows"] = rows
    return res


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("sesiones", nargs="+"); ap.add_argument("--json")
    a = ap.parse_args()
    out = []
    for s in a.sesiones:
        r = evaluar(Path(s)); out.append(r)
        print({k: (round(v, 2) if isinstance(v, float) else v) for k, v in r.items() if k != "rows"})
    if a.json:
        Path(a.json).write_text(json.dumps(out, indent=1))

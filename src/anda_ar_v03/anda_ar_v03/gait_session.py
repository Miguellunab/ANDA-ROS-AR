"""Resumen de marcha de una sesión (`anda-go`): pasos, distancia, cadencia, longitud de paso, pausas y calidad.

Se ejecuta una vez, al terminar la sesión, sobre lo que ANDA LAB ya escribe sin grabar sensores (``motor.jsonl`` y
``lines.jsonl``). Un solo archivo y solo numpy: en la placa se copia suelto a ``~/anda-go``.

Detector de pasos: oscilación de la velocidad de avance del cuello y, con menos peso, de su altura. Validado contra
los apoyos vistos por las cámaras (``research/marcha``, docs/ANDA_GO.md). No usa la IMU ni distingue el pie.

    python3 gait_session.py CARPETA_DE_SESION [-o resumen.json]
"""
from __future__ import annotations

import argparse
from array import array
import json
import os
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np

FS = 60.0
FORMATO = 1
CORTE_HUECO_S = 0.25        # sin pose más de esto: tramo nuevo
CORTE_SALTO_M = 0.30        # salto de posición entre dos muestras: tramo nuevo
TRAMO_MIN_S = 2.0
V_ANDAR, V_PARAR = 0.15, 0.10   # m/s, con histéresis
PAUSA_MIN_S = 1.0
V_ARRANQUE = 0.15           # m/s: por debajo, el primer vaivén tras estar quieto es cambio de peso, no un paso
PASO_MIN_S = 0.35           # dos pasos no pueden estar más cerca (~170 pasos/min)
PASO_SEGUIDO_S = 2.0        # dos pasos más separados no son marcha continua: no dan cadencia ni longitud
PROMINENCIA = 0.4
PESO_VERTICAL = 0.3
CUELLO_ATRAS_M, CUELLO_ABAJO_M = 0.10, 0.15   # de las gafas al giro del cuello (anatómico, sin medir en cada persona)
DESFASE_APOYO_S = 0.15      # la señal llega a su máximo ~0,15 s después del primer apoyo visto por la cámara


def banda(x: np.ndarray, lo: float, hi: float, fs: float = FS) -> np.ndarray:
    """Pasa-banda sin retraso (FFT, pendiente tipo Butterworth). lo=0: pasa-bajos."""
    n, m = len(x), min(len(x) - 1, int(4 * fs))
    media = float(x.mean())
    y = np.pad(x - media, m, "reflect")
    f = np.fft.rfftfreq(len(y), 1.0 / fs)
    g = 1.0 / np.sqrt(1.0 + (f / hi) ** 8)
    if lo > 0:
        g = g * (1.0 - 1.0 / np.sqrt(1.0 + (f / lo) ** 8))
    out = np.fft.irfft(np.fft.rfft(y) * g, len(y))[m:m + n]
    return out if lo > 0 else out + media


def picos(x: np.ndarray, separacion: int, prominencia: float) -> List[int]:
    """Máximos locales con la prominencia pedida; si dos están demasiado juntos queda el más alto."""
    cand = np.where((x[1:-1] > x[:-2]) & (x[1:-1] >= x[2:]))[0] + 1
    vals = []

    def vecino(i: int, paso: int) -> int:
        """Muestra más alta que i más cercana, buscando por bloques crecientes; -1 o len(x) si no hay."""
        j, ancho = i + paso, 256
        while 0 <= j < len(x):
            bloque = x[j:j + ancho] if paso > 0 else x[max(0, j - ancho + 1):j + 1][::-1]
            k = int(np.argmax(bloque > x[i]))
            if bloque[k] > x[i]:
                return j + paso * k
            j, ancho = j + paso * len(bloque), 4 * ancho
        return len(x) if paso > 0 else -1

    for i in cand:
        a, b = vecino(int(i), -1) + 1, vecino(int(i), 1)
        if x[i] - max(x[a:i + 1].min(), x[i:b].min()) >= prominencia:
            vals.append((float(x[i]), int(i)))
    ok: List[int] = []
    libre = np.ones(len(x), bool)
    for _, i in sorted(vals, reverse=True):
        if libre[i]:
            ok.append(i)
            libre[max(0, i - separacion + 1):i + separacion] = False
    return sorted(ok)


class Tramo:
    """Un trozo de recorrido sin cortes de seguimiento, a 60 Hz."""

    def __init__(self, t: np.ndarray, p: np.ndarray):
        g = np.arange(t[0], t[-1], 1.0 / FS)
        P = np.stack([np.interp(g, t, p[:, i]) for i in range(3)], 1)
        cuerpo = np.stack([banda(P[:, i], 0, 0.45) for i in (0, 1)], 1)    # sin el vaivén de cada paso
        v = np.hypot(*np.gradient(cuerpo, 1.0 / FS, axis=0).T)
        ruta = np.stack([banda(P[:, i], 0, 0.25) for i in (0, 1)], 1)
        d = np.gradient(ruta, 1.0 / FS, axis=0)
        d = d / np.maximum(np.hypot(*d.T), 0.02)[:, None]
        avance = (np.gradient(P[:, :2], 1.0 / FS, axis=0) * d).sum(1)
        senal = (1 - PESO_VERTICAL) * banda(avance, 0.6, 3.0) / 0.08 - PESO_VERTICAL * banda(P[:, 2], 0.6, 3.0) / 0.008
        self.t, self.v = g, v
        self.andando = self._histeresis(v)
        self.recorrido = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(cuerpo, axis=0).T))])
        # Con poca velocidad la dirección de avance no existe y el vaivén de estar de pie parecería un paso.
        idx = [i for i in picos(senal, int(PASO_MIN_S * FS), PROMINENCIA) if v[i] > 0.12]
        self.pasos = g[idx] - DESFASE_APOYO_S if idx else np.zeros(0)

    @staticmethod
    def _histeresis(v: np.ndarray) -> np.ndarray:
        out, on = np.zeros(len(v), bool), False
        for i, x in enumerate(v):
            on = x > (V_PARAR if on else V_ANDAR)
            out[i] = on
        return out

    def metros(self, a: float, b: float) -> float:
        return float(np.interp(b, self.t, self.recorrido) - np.interp(a, self.t, self.recorrido))


def al_cuello(p: np.ndarray, q: np.ndarray) -> np.ndarray:
    """Lleva la posición de las gafas al cuello: agachar o girar la cabeza mueve las gafas, pero no es un paso.

    q = (w, x, y, z); en el motor el eje 1 de las gafas apunta atrás y el 2 arriba."""
    w, x, y, z = (q / np.linalg.norm(q, axis=1, keepdims=True)).T
    atras = np.stack([2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)], 1)
    arriba = np.stack([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)], 1)
    return p + CUELLO_ATRAS_M * atras - CUELLO_ABAJO_M * arriba


def leer_motor(path: Path, cuello: bool = True) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """t (s), posición del cuello (o de las gafas) en m, época y validez. Las líneas cortadas (apagón) se saltan."""
    t, p, g, e, ok = array("d"), array("d"), array("d"), array("q"), array("b")     # una hora son 700 000 poses: sin listas
    with open(path, encoding="utf-8", errors="replace") as fp:
        for linea in fp:
            if '"k":"p"' not in linea:
                continue
            try:
                r = json.loads(linea)
                q = [float(x) for x in r["p"]]
                o = [float(x) for x in r["q"]]
                fila = (r["t"] * 1e-9, int(r.get("e", 0)), bool(r["valid"]))
            except (ValueError, KeyError, TypeError):
                continue
            if len(q) != 3 or len(o) != 4 or not np.all(np.isfinite(q + o)) or not any(o) or (t and fila[0] <= t[-1]):
                continue
            t.append(fila[0]); p.extend(q); g.extend(o); e.append(fila[1]); ok.append(fila[2])
    pos = np.array(p).reshape(-1, 3)
    if cuello and len(t):
        pos = al_cuello(pos, np.array(g).reshape(-1, 4))
    return np.array(t), pos, np.array(e, int), np.array(ok, bool)


def cortar(t: np.ndarray, p: np.ndarray, e: np.ndarray) -> List[Tramo]:
    if len(t) < 2:
        return []
    salto = np.linalg.norm(np.diff(p, axis=0), axis=1) > CORTE_SALTO_M
    cortes = np.where((np.diff(t) > CORTE_HUECO_S) | salto | (np.diff(e) != 0))[0] + 1
    return [Tramo(t[a:b], p[a:b]) for a, b in zip(np.r_[0, cortes], np.r_[cortes, len(t)])
            if b - a > 10 and t[b - 1] - t[a] >= TRAMO_MIN_S]


def leer_lineas(path: Path) -> Tuple[Optional[float], List[Tuple[float, bool]]]:
    """Momento del anclaje (s) y cambios de «hay líneas» (solo se escribe cuando algo cambia)."""
    ancla, cambios = None, []
    try:
        fp = open(path, encoding="utf-8", errors="replace")
    except OSError:
        return None, []
    with fp:
        for linea in fp:
            try:
                r = json.loads(linea)
                t, lab, hay = r["mono_ns"] * 1e-9, str(r.get("lab", "")), bool(r.get("quads"))
            except (ValueError, KeyError, TypeError):
                continue
            if ancla is None and not lab.startswith("sin anclar"):
                ancla = t
            cambios.append((t, hay))
    return ancla, cambios


def leer_fin(path: Path) -> Optional[float]:
    """Momento de DETENER (s), si el servicio lo dejó escrito: lo que pasa durante la despedida no es marcha."""
    try:
        return float(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def _leer_json(path: Path) -> Dict[str, Any]:
    try:
        d = json.loads(path.read_text(encoding="utf-8"))
        return d if isinstance(d, dict) else {}
    except (OSError, ValueError):
        return {}


def _bpm(path: Path) -> Optional[int]:
    try:
        campos = dict(x.split("=", 1) for x in path.read_text(encoding="utf-8").splitlines() if "=" in x)
        return int(float(campos["bpm"])) if campos.get("metronomo") not in (None, "ninguno", "fallo") else None
    except (OSError, ValueError, KeyError):
        return None


def _r(x: Optional[float], n: int) -> Optional[float]:
    return None if x is None or not np.isfinite(x) else round(float(x), n)


def analizar(t: np.ndarray, p: np.ndarray, e: np.ndarray, ok: np.ndarray, ancla: Optional[float] = None) -> Dict[str, Any]:
    """Métricas de la marcha desde el anclaje. Los tramos sin seguimiento no cuentan: ni se inventan ni se interpolan."""
    vacio = dict(duracion_s=0.0, inicio=None, tramos=[], pasos=[], pausas=[], andando_s=0.0, seguido_s=0.0, distancia_m=0.0)
    if len(t) == 0:
        return vacio
    ini = max(float(t[0]), ancla) if ancla is not None else float(t[0])
    m = ok & (t >= ini)
    tramos = cortar(t[m], p[m], e[m])
    pasos: List[Dict[str, float]] = []
    pausas: List[Tuple[float, float]] = []
    andando = seguido = metros = 0.0
    for tr in tramos:
        seguido += float(tr.t[-1] - tr.t[0])
        andando += float(tr.andando.sum() / FS)
        metros += float(np.diff(tr.recorrido)[tr.andando[1:]].sum())
        previo, descartado = None, False
        for x in tr.pasos:
            seg = previo is not None and x - previo <= PASO_SEGUIDO_S
            # Solo uno por arranque: quien camina muy despacio no pierde el resto de sus pasos.
            if not seg and not descartado and np.interp(x + DESFASE_APOYO_S, tr.t, tr.v) < V_ARRANQUE:
                descartado = True
                continue
            descartado = False
            pasos.append(dict(t=float(x), dt=float(x - previo) if seg else None, largo=tr.metros(previo, x) if seg else None))
            previo = x
        # Pausa: quieto entre dos ratos andando del mismo tramo.
        camb = np.flatnonzero(np.diff(tr.andando.astype(int)))
        for a, b in zip(camb, camb[1:]):
            if not tr.andando[a + 1] and tr.t[b] - tr.t[a] >= PAUSA_MIN_S:
                pausas.append((float(tr.t[a]), float(tr.t[b] - tr.t[a])))
    return dict(duracion_s=float(t[-1] - ini), inicio=ini, tramos=tramos, pasos=pasos, pausas=pausas, andando_s=andando,
                seguido_s=seguido, distancia_m=metros)


def resumir(carpeta: Path) -> Dict[str, Any]:
    carpeta = Path(carpeta)
    t, p, e, ok = leer_motor(carpeta / "motor.jsonl")
    ancla, cambios = leer_lineas(carpeta / "lines.jsonl")
    fin = leer_fin(carpeta / "fin.txt")
    if fin is not None:
        m = t <= fin
        t, p, e, ok = t[m], p[m], e[m], ok[m]
    ses = _leer_json(carpeta / "sesion.json")
    hay_datos = len(t) > 0 and ancla is not None
    a = analizar(t, p, e, ok, ancla) if hay_datos else analizar(np.zeros(0), np.zeros((0, 3)), np.zeros(0, int), np.zeros(0, bool))
    ini, dur, pasos = a["inicio"] or 0.0, a["duracion_s"], a["pasos"]
    dts = np.array([x["dt"] for x in pasos if x["dt"]])
    lar = np.array([x["largo"] for x in pasos if x["largo"] is not None])
    con_lineas = 0.0
    for (t0, hay), (t1, _) in zip(cambios, cambios[1:] + [(ini + dur, False)]):
        con_lineas += max(0.0, min(t1, ini + dur) - max(t0, ini)) if hay else 0.0
    seg_pct = 100.0 * a["seguido_s"] / dur if dur > 0 else 0.0
    calidad = "sin datos" if not hay_datos or dur < 5 else "buena" if seg_pct >= 95 else "regular" if seg_pct >= 80 else "mala"
    pausas = [d for _, d in a["pausas"]]
    return {
        "formato": FORMATO,
        "sesion": ses.get("nombre", carpeta.name),
        "perfil": ses.get("participante", ""),
        "inicio": ses.get("inicio", ""),
        "version": ses.get("version", ""),
        "duracion_s": _r(dur, 1),
        "andando_s": _r(a["andando_s"], 1),
        "parado_s": _r(max(0.0, a["seguido_s"] - a["andando_s"]), 1),
        "pasos": len(pasos),
        "distancia_m": _r(a["distancia_m"], 1),
        "cadencia_ppm": _r(60.0 / np.median(dts), 0) if len(dts) >= 5 else None,
        "paso_medio_m": _r(lar.mean(), 2) if len(lar) >= 5 else None,
        "velocidad_ms": _r(a["distancia_m"] / a["andando_s"], 2) if a["andando_s"] >= 2 else None,
        "pausas": len(pausas),
        "pausa_max_s": _r(max(pausas), 1) if pausas else 0.0,
        "pausas_s": _r(sum(pausas), 1),
        "lineas_pct": _r(100.0 * con_lineas / dur, 0) if dur > 0 else None,
        "metronomo_bpm": _bpm(carpeta / "audio.txt"),
        "seguimiento_pct": _r(min(100.0, seg_pct), 0),
        "calidad": calidad,
        # Uno por paso: [segundos desde el anclaje, longitud en cm o null]. Base para variabilidad, fatiga y ritmo.
        "detalle_pasos": [[round(x["t"] - ini, 2), None if x["largo"] is None else round(100 * x["largo"])] for x in pasos],
        "detalle_pausas": [[round(x - ini, 1), round(d, 1)] for x, d in a["pausas"]],
    }


def texto(r: Dict[str, Any]) -> str:
    v = lambda k, u="": "sin dato" if r[k] is None else f"{r[k]:g}{u}" if isinstance(r[k], (int, float)) else str(r[k])
    if r["calidad"] == "sin datos":
        return "Sin datos: la sesión no llegó a anclar o duró menos de 5 s."
    return "\n".join([
        f"Duración:            {v('duracion_s', ' s')}  (caminando {v('andando_s', ' s')})",
        f"Pasos:               {v('pasos')}",
        f"Distancia:           {v('distancia_m', ' m')}",
        f"Cadencia:            {v('cadencia_ppm', ' pasos/min')}",
        f"Longitud de paso:    {v('paso_medio_m', ' m')}",
        f"Velocidad:           {v('velocidad_ms', ' m/s')}",
        f"Pausas:              {v('pausas')}  (la más larga {v('pausa_max_s', ' s')})",
        f"Con líneas:          {v('lineas_pct', ' %')} del tiempo",
        f"Metrónomo:           {v('metronomo_bpm', ' BPM') if r['metronomo_bpm'] else 'apagado o sin registro'}",
        f"Calidad:             {r['calidad']}  (seguimiento {v('seguimiento_pct', ' %')})"])


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="Resumen de marcha de una sesión")
    ap.add_argument("carpeta", type=Path)
    ap.add_argument("-o", "--salida", type=Path, help="Escribe el JSON aquí (renombrado atómico)")
    args = ap.parse_args(argv)
    r = resumir(args.carpeta)
    if args.salida:
        args.salida.parent.mkdir(parents=True, exist_ok=True)
        tmp = args.salida.with_suffix(".tmp")
        tmp.write_text(json.dumps(r, ensure_ascii=False, separators=(",", ":")) + "\n", encoding="utf-8")
        os.replace(tmp, args.salida)
    print(texto(r))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

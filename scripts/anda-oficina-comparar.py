#!/usr/bin/env python3
"""Compara las tomas guardadas por condición de audio, leyendo informe.txt y audio.txt de cada sesión.

  anda-probar comparar [CODIGO]
"""
import re
import statistics as st
import sys
from pathlib import Path


def num(pat, text, default=None, cast=float):
    m = re.search(pat, text)
    return cast(m.group(1)) if m else default


def leer(ses: Path):
    inf = ses / "informe.txt"
    if not inf.is_file():
        return None
    t = inf.read_text(encoding="utf-8", errors="replace")
    cond = "antes-del-audio"
    a = ses / "audio.txt"
    if a.is_file():
        m = re.search(r"^condicion=(.*)$", a.read_text(), re.M)
        cond = m.group(1) if m else "completo"
    dur = num(r"Duración con pose: (\d+(?:\.\d+)?) s", t)
    con = num(r"Con líneas en pantalla: (\d+(?:\.\d+)?) s", t)
    sin = [(float(s), why.strip()) for s, why in re.findall(r"sin líneas (\d+(?:\.\d+)?) s: (.*)", t)]
    return {
        "ses": ses.name, "cond": cond, "dur": dur, "con": con,
        "anclaje": num(r"Anclado: sí, a los (\d+(?:\.\d+)?) s", t),
        "anclado": "Anclado: sí" in t,
        "sin": sum(s for s, _ in sin), "causas": sin,
        "perd": num(r"Pérdidas del motor: (\d+)", t, 0, int),
        "perd_s": num(r"Pérdidas del motor: \d+, (\d+(?:\.\d+)?) s", t, 0.0),
        "reinic": num(r"reinicios: (\d+)", t, 0, int),
        "cpu": num(r"CPU nucleo \(%\): mediana (\d+(?:\.\d+)?)", t),
        "temp": num(r"Temperatura \(°C\): mediana \d+(?:\.\d+)?, máximo (\d+(?:\.\d+)?)", t),
        "lat": num(r"Latencia pose→pantalla \(ms\): mediana (\d+(?:\.\d+)?)", t),
    }


def fmt(v, f="{:.1f}"):
    return "-" if v is None else f.format(v)


def main():
    raiz = Path(sys.argv[1])
    code = sys.argv[2] if len(sys.argv) > 2 else None
    filas = []
    for ses in sorted(raiz.glob("*/version-*/*/")):
        if code and ses.parts[-3] != code:
            continue
        r = leer(ses)
        if r:
            r["perfil"] = ses.parts[-3]
            filas.append(r)
    if not filas:
        print("No hay tomas con informe todavía.")
        return
    print(f"{'sesión':<42} {'condición':<14} {'ancla s':>7} {'dur s':>6} {'sin líneas s':>12} {'%':>5} {'pérd.':>5} {'CPU%':>5} {'°C':>5} {'lat ms':>6}")
    for r in filas:
        pct = 100 * r["sin"] / r["dur"] if r["dur"] else None
        print(f"{r['ses'][:42]:<42} {r['cond']:<14} {fmt(r['anclaje']):>7} {fmt(r['dur'], '{:.0f}'):>6} {fmt(r['sin'], '{:.0f}'):>12} {fmt(pct, '{:.0f}'):>5} "
              f"{r['perd']:>5} {fmt(r['cpu'], '{:.0f}'):>5} {fmt(r['temp'], '{:.0f}'):>5} {fmt(r['lat'], '{:.0f}'):>6}")
        for s, why in r["causas"]:
            print(f"      {s:>4.0f} s sin líneas: {why}")
    print("\nPor condición (media de las tomas):")
    print(f"{'condición':<16} {'tomas':>5} {'ancla s':>8} {'% sin líneas':>13} {'pérdidas':>9} {'CPU%':>5} {'°C máx':>7}")
    for cond in sorted({r["cond"] for r in filas}):
        g = [r for r in filas if r["cond"] == cond]
        med = lambda k: st.mean([r[k] for r in g if r[k] is not None]) if any(r[k] is not None for r in g) else None
        pct = [100 * r["sin"] / r["dur"] for r in g if r["dur"]]
        print(f"{cond:<16} {len(g):>5} {fmt(med('anclaje')):>8} {fmt(st.mean(pct) if pct else None, '{:.0f}'):>13} "
              f"{fmt(med('perd')):>9} {fmt(med('cpu'), '{:.0f}'):>5} {fmt(med('temp'), '{:.0f}'):>7}")


if __name__ == "__main__":
    main()

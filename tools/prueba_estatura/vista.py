#!/usr/bin/env python3
"""Qué cupo en las gafas durante una toma y dónde cayeron las líneas: vista.py SESION [SESION...]

Reproyecta las líneas dibujadas (lines.jsonl) con la pose grabada (core_*/poses.jsonl) y la óptica de la app. Distancias en
horizontal desde la cabeza, hacia donde mira, en el suelo que usa ANDA. Guarda vista.json en cada sesión.
"""
import json
import sys
from pathlib import Path

import numpy as np

W, H = 1920, 1080


def leer(ruta):
    for linea in open(ruta, encoding="utf-8", errors="replace"):
        try:
            yield json.loads(linea)
        except ValueError:
            pass


def rot(w, x, y, z):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def medir(d):
    d = Path(d)
    args = json.loads((d / "meta.json").read_text())["args"]
    poses, hfov = [], 44.5
    for core in sorted(d.glob("core_*")):
        poses += [r for r in leer(core / "poses.jsonl") if r["status"] == 0]
        if (core / "meta.json").exists():
            hfov = json.loads((core / "meta.json").read_text())["calibration"]["display_optics"]["hfov_deg"]
    t = np.array([r["mono_ns"] for r in poses])
    fx = W / 2 / np.tan(np.radians(hfov / 2))
    medio = np.arctan(H / 2 / fx)
    filas, ultimo, inclin = [], 0, []
    for r in leer(d / "lines.jsonl"):
        if r["mono_ns"] - ultimo < 1e8 or r.get("pitch_down_deg") is None or r["z_floor_m"] is None or r["lab"].startswith("sin anclar"):
            continue
        ultimo = r["mono_ns"]
        inclin.append(r["pitch_down_deg"])
        i = int(np.searchsorted(t, r["mono_ns"]))
        if r["lab"] != "líneas en pantalla" or i >= len(t) or t[i] - r["mono_ns"] > 6e7 or poses[i]["gen"] != r["gen"]:
            continue
        p, R = np.array(poses[i]["pose"][:3]), rot(*poses[i]["pose"][3:])
        f = -R[:, 2]
        a, alto = np.arcsin(-f[1]), p[1] - r["z_floor_m"]
        plano = np.array([f[0], f[2]]) / max(1e-6, np.hypot(f[0], f[2]))
        visibles = []
        for q in r["quads"]:
            v = np.array(q[:12]).reshape(4, 3)
            c = (v - p) @ R
            if q[12] < 0.1 or (c[:, 2] > -0.15).any():
                continue
            u, w = W / 2 + fx * c[:, 0] / -c[:, 2], H / 2 + fx * c[:, 1] / -c[:, 2]
            if u.max() < 0 or u.min() > W or w.max() < 0 or w.min() > H:
                continue
            m = v.mean(0) - p
            visibles.append((w.mean() / H, m[0] * plano[0] + m[2] * plano[1]))
        if visibles:
            alt_borde, dist = min(visibles)
            lejos = alto / np.tan(a - medio) if a > medio + 0.05 else np.nan
            filas.append((np.degrees(a), alto / np.tan(a + medio), lejos, dist, 100 * alt_borde, len(visibles)))
    if not filas:
        return None
    m = np.array(filas)
    med = lambda k: round(float(np.nanmedian(m[:, k])), 2)
    return {"sesion": d.name, "ojos_m": args["eye_height"], "separacion_inicial_m": args["spacing"], "muestras": len(m),
            "inclinacion_con_lineas_deg": med(0), "inclinacion_toda_la_toma_deg": round(float(np.median(inclin)), 1),
            "tiempo_mirando_muy_alto_pct": round(100 * float(np.mean(np.array(inclin) < 42)), 0),
            "borde_abajo_m": med(1), "borde_arriba_m": med(2), "primera_linea_m": med(3),
            "primera_linea_sobre_borde_pct": med(4), "lineas_visibles": med(5)}


def main():
    for s in sys.argv[1:]:
        v = medir(s)
        if v is None:
            print(f"{Path(s).name}: no hubo líneas en pantalla, no hay resumen")
            continue
        (Path(s) / "vista.json").write_text(json.dumps(v, ensure_ascii=False, indent=1) + "\n", encoding="utf-8")
        print(f"""--- Lo que cupo en las gafas · {v['sesion'][20:]}
Cabeza inclinada {v['inclinacion_con_lineas_deg']:.0f}° con líneas a la vista ({v['tiempo_mirando_muy_alto_pct']:.0f} % del tiempo por debajo de 42°, sin líneas)
El área proyectable iba de {v['borde_abajo_m']:.2f} m (borde de abajo) a {v['borde_arriba_m']:.2f} m (borde de arriba)
La primera línea salió a {v['primera_linea_m']:.2f} m, a un {v['primera_linea_sobre_borde_pct']:.0f} % de la altura del marco; líneas a la vista: {v['lineas_visibles']:.0f}""")


if __name__ == "__main__":
    main()

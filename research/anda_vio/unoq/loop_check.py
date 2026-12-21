#!/usr/bin/env python3
"""Resumen de una corrida del motor y error de cierre de un recorrido (solo biblioteca estándar).
  loop_check.py engine.jsonl
Prueba física: marcar en el suelo un punto de salida, arrancar quieto ahí, caminar un recorrido y volver a la marca
con la misma orientación. El cierre compara la primera y la última pose válidas del mismo mundo (`e`).
Sin referencia externa no hay ATE: el cierre, la inclinación en reposo y los reinicios son las medidas disponibles."""
import json
import math
import sys


def yaw(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def tilt(q):
    w, x, y, z = q
    # ángulo entre el eje z del cuerpo y la vertical del mundo
    zz = 1 - 2 * (x * x + y * y)
    return math.degrees(math.acos(max(-1.0, min(1.0, zz))))


def main():
    poses, events, end = [], [], None
    for line in open(sys.argv[1]):
        if not line.startswith("{"):
            continue
        try:
            m = json.loads(line)
        except ValueError:
            continue
        if m.get("k") == "p":
            poses.append(m)
        elif m.get("k") in ("i", "b"):
            events.append(m)
        elif m.get("k") == "end":
            end = m
    if not poses:
        sys.exit("sin poses")
    valid = [p for p in poses if p["valid"]]
    out = {"poses": len(poses), "duration_s": round((poses[-1]["t"] - poses[0]["t"]) * 1e-9, 1),
           "valid_pct": round(100 * len(valid) / len(poses), 1), "worlds": sorted({p["e"] for p in poses}),
           "resets": poses[-1].get("rs"), "inits": [(e["mode"], round(e["v"], 2)) for e in events if e["k"] == "i"],
           "broken_events": sum(e["k"] == "b" for e in events)}
    if valid:
        first, last = valid[0], [p for p in valid if p["e"] == valid[0]["e"]][-1]
        path = 0.0
        prev = None
        for p in valid:
            if prev and p["e"] == prev["e"]:
                path += math.dist(p["p"], prev["p"])
            prev = p
        dp = [b - a for a, b in zip(first["p"], last["p"])]
        dyaw = (yaw(last["q"]) - yaw(first["q"]) + 180) % 360 - 180
        out.update({"first_valid_s": round((first["t"] - poses[0]["t"]) * 1e-9, 2), "path_m": round(path, 2),
                    "closure_m": round(math.hypot(dp[0], dp[1]), 3), "closure_z_m": round(dp[2], 3),
                    "closure_yaw_deg": round(dyaw, 2),
                    "closure_pct_path": round(100 * math.hypot(dp[0], dp[1]) / path, 2) if path > 1 else None,
                    "same_world_at_end": last is valid[-1]})
        still = [tilt(p["q"]) for p in valid if p.get("still")]
        if still:
            out["tilt_still_spread_deg"] = round(max(still) - min(still), 2)
    if end:
        out.update({k: end.get(k) for k in ("cpu_s", "update_ms_p95", "frames_dropped", "init_still", "init_vi", "nis")})
        if end.get("duration_s", 0) > 0:
            out["cpu_pct_core"] = round(100 * end["cpu_s"] / end["duration_s"], 1)
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()

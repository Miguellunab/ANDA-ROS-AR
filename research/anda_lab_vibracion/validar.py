"""Filtro de vibración: reproduce tomas grabadas en el núcleo con la sacudida cruda y con la filtrada.

La sacudida filtrada sale de la IMU cruda de la toma con el mismo C++ de la app (jerk_lp.cpp). Uso:
  ../anda_lab_geom/py.sh validar.py [--umbrales 200,250,300,400] CARPETA_DE_TOMA...
"""
import argparse, collections, subprocess, sys, tempfile
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "anda_lab_geom"))
import banco  # noqa: E402
from anda_ar_v03.spatial_core import SpatialFloorCore  # noqa: E402

TMP = Path(tempfile.mkdtemp(prefix="anda-vib-"))
subprocess.run(["c++", "-std=c++17", "-O2", str(HERE / "jerk_lp.cpp"), "-o", str(TMP / "jerk_lp")], check=True)


def con_filtro(d):
    """Añade jerk_lp a cada paquete de la toma: máximo entre el imu_ts del paquete anterior y el suyo, como la app."""
    s = banco.Session(d)
    subprocess.run([str(TMP / "jerk_lp"), str(Path(d) / "sensores_1.bin"), str(TMP / "o.bin")], check=True)
    a = np.fromfile(TMP / "o.bin").reshape(-1, 2)
    i0, sin = 0, 0
    for p in s.poses:
        i1 = int(np.searchsorted(a[:, 0], p["imu_ts"] + 5e-4))
        if i1 > i0:
            p["jerk_lp"] = float(a[i0:i1, 1].max())
        elif p["imu_agg"][5] and s.arm and p["mono_ns"] * 1e-9 > s.arm:
            sin += 1
        i0 = max(i0, i1)
    return s, sin


def correr(s, over):
    real, it = SpatialFloorCore.ingest_imu_agg, iter(s.poses)   # banco.replay recorre los paquetes en orden

    def ingest(self, acc, gyr, jerk, n, now):
        real(self, acc, gyr, jerk, n, now, next(it).get("jerk_lp"))
    SpatialFloorCore.ingest_imu_agg = ingest
    try:
        r = banco.replay(s, over)
    finally:
        SpatialFloorCore.ingest_imu_agg = real
    k = r["t"] > s.arm
    st = [x for x, w in zip(r["st"], k) if w]
    c = collections.Counter(x.motion_state for x in st); n = len(st)
    ev = collections.Counter(e[1] for e in r["ev"])
    codes = collections.Counter(x.state_code for x in st)
    return dict(anda=100 * c["WALKING"] / n, manip=100 * c["HANDLING"] / n, realin=ev["TRACK_REALIGNED_TO_MOVE"],
                lateral=ev["LINE_RETIRED_LATERAL"], lineas=ev["LINE_SPAWNED"], codes={q: round(100 * v / n, 1) for q, v in codes.most_common()})


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("tomas", nargs="+"); ap.add_argument("--umbrales", default="300")
    a = ap.parse_args()
    V = {"crudo": {"vibration_filter_enabled": False}}
    V.update({f"filtro {u}": {"vibration_filter_enabled": True, "handling_jerk_lp_thresh": float(u)} for u in a.umbrales.split(",")})
    for d in a.tomas:
        s, sin = con_filtro(d)
        if s.arm is None:
            print(Path(d).name, "sin anclar, se omite"); continue
        print(f"\n{Path(d).name}   (paquetes sin sacudida filtrada: {sin})")
        for k, v in V.items():
            m = correr(s, v)
            print(f"  {k:11s} caminando {m['anda']:5.1f}%  manipulando {m['manip']:5.1f}%  realineaciones {m['realin']:3d}  laterales {m['lateral']:3d}  líneas {m['lineas']:4d}  {m['codes']}", flush=True)

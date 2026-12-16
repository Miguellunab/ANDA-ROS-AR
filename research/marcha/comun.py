"""Carga de tomas de ANDA LAB para la investigación de la marcha (pose del motor, IMU y cámaras)."""
import glob, json, os, struct
import cv2, numpy as np
A = "/Volumes/HumanDev/ANDA/"
OUT = A + "Results/marcha-20261216/"
H = struct.Struct("<c3xIqq")

def tomas():
    """nombre -> (carpeta con motor.jsonl, archivo de sensores o None)"""
    r = {}
    for pat in ("pruebas-oficina/P*/version*/2*", "Results/anda-lab-20261214/sesiones/2*", "Results/anda-lab-20261214/sesiones-drive/2*",
                "Results/anda-lab-geometria-20261215/fisicas/sesiones/2*"):
        for d in sorted(glob.glob(A + pat)):
            n = os.path.basename(d); m = d + "/motor.jsonl"
            if not os.path.exists(m) or os.path.getsize(m) < 1000: continue
            s = d + "/sensores_1.bin"
            if not os.path.exists(s): s = A + f"Results/anda-lab-geometria-20261215/sensores/{n}.bin"
            if n not in r or (r[n][1] is None and os.path.exists(s)): r[n] = (d, s if os.path.exists(s) else None)
    return r

def jl(p):
    for l in open(p, errors="replace"):
        try: yield json.loads(l)
        except ValueError: pass

def motor(d):
    r = [x for x in jl(d + "/motor.jsonl") if x.get("k") == "p" and x["valid"]]
    if len(r) < 500: return None
    t = np.array([x["t"] for x in r]) * 1e-9; p = np.array([x["p"] for x in r]); q = np.array([x["q"] for x in r])
    o = np.concatenate([[True], np.diff(t) > 0]); return t[o], p[o], q[o]

def qmat(q):
    w, x, y, z = np.moveaxis(np.asarray(q), -1, 0)
    return np.stack([np.stack([1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)], -1), np.stack([2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)], -1),
                     np.stack([2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)], -1)], -2)

def cuadros(p):
    with open(p, "rb") as f:
        while True:
            h = f.read(24)
            if len(h) < 24: return
            k, n, t, s = H.unpack(h)
            if k != b"J": f.seek(n, 1); continue
            b = f.read(n)
            if len(b) < n: return
            _, _, a, c = struct.unpack_from("<IIII", b); yield t * 1e-9, s * 1e-9, b[16:16+a], b[16+a:16+a+c]

def imu(p):
    c = OUT + "cache/" + os.path.basename(os.path.dirname(p) if p.endswith("sensores_1.bin") else p) + ".imu.npy"
    if os.path.exists(c): return np.load(c)
    r = []
    with open(p, "rb") as f:
        while True:
            h = f.read(24)
            if len(h) < 24: break
            k, n, t, s = H.unpack(h)
            if k != b"I": f.seek(n, 1); continue
            b = f.read(n)
            if len(b) < 48: break
            r.append((t * 1e-9, s * 1e-9) + struct.unpack("<6d", b[:48]))
    os.makedirs(os.path.dirname(c), exist_ok=True); r = np.array(r); np.save(c, r); return r

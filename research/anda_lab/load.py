"""Carga común de sesiones ANDA LAB para el análisis del 14-dic."""
import json, struct, numpy as np
from pathlib import Path
R = Path("/Volumes/HumanDev/ANDA/Results/anda-lab-20261214/sesiones")
C = Path("/Volumes/HumanDev/ANDA/Results/anda-lab-20261214/analisis/cache")
H = struct.Struct("<c3xIqq")
NAMES = {"anclaje":"2026-12-14_10-32-13_Miguel_verificacion-anclaje","estab":"2026-12-14_10-40-54_Miguel_01-Estabilidad",
         "rot":"2026-12-14_10-47-20_Miguel_02-Rotacion-cabeza","m1":"2026-12-14_10-51-28_Miguel_03-Marcha-1m",
         "m3":"2026-12-14_10-55-30_Miguel_04-Marcha-3m","mesa":"2026-12-14_10-25-02_tecnico_mesa-quieta"}
def jl(p):
    out=[]
    for l in open(p, errors="replace"):
        try: out.append(json.loads(l))
        except ValueError: pass
    return out
def t0(name): return json.load(open(R/NAMES[name]/"meta.json"))["mono_ns"]*1e-9
def sensors(name):
    c = C/f"{name}_sens.npz"
    if c.exists(): return dict(np.load(c))
    imu=[]; fr=[]
    with open(R/NAMES[name]/"sensores_1.bin","rb") as f:
        while True:
            h=f.read(24)
            if len(h)<24: break
            k,n,t,s=H.unpack(h); b=f.read(n)
            if len(b)<n: break
            if k==b"I": imu.append((t,s)+struct.unpack("<6d",b[:48]))
            elif k in (b"J",b"F"): fr.append((t,s))
    d=dict(imu=np.array(imu,float), fr=np.array(fr,float)); np.savez(c,**d); return d
def motor(name):
    c = C/f"{name}_motor.npz"
    if c.exists(): return dict(np.load(c, allow_pickle=True))
    rows=[r for r in jl(R/NAMES[name]/"motor.jsonl") if r.get("k")=="p"]
    d=dict(t=np.array([r["t"] for r in rows])*1e-9, p=np.array([r["p"] for r in rows]), q=np.array([r["q"] for r in rows]),
           valid=np.array([r["valid"] for r in rows]), still=np.array([r["still"] for r in rows]),
           cf=np.array([r["cf"] for r in rows]), age=np.array([r["age"] for r in rows]), lat=np.array([r["lat"] for r in rows]),
           e=np.array([r["e"] for r in rows]), s=np.array([r["s"] for r in rows]))
    np.savez(c,**d); return d
def other(name): return [r for r in jl(R/NAMES[name]/"motor.jsonl") if r.get("k")!="p"]
def events(name): return jl(R/NAMES[name]/"core_1/events.jsonl")
def lines(name): return jl(R/NAMES[name]/"lines.jsonl")
def qmat(q):
    w,x,y,z=q.T
    return np.stack([np.stack([1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],-1),
                     np.stack([2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],-1),
                     np.stack([2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)],-1)],-2)

"""Simula ArmGate (versión del worktree indicado) sobre las poses reales del motor a ~30 Hz."""
import sys, importlib, numpy as np
from load import *
import anda_ar_v03.lab_run as lr
def ypr_from_q(q):
    R=qmat(q[None])[0]
    return (np.degrees(np.arctan2(R[1,0],R[0,0])), np.degrees(np.arcsin(-np.clip(R[2,0],-1,1))), np.degrees(np.arctan2(R[2,1],R[2,2])))
def run(name, delay, consts=None):
    if consts:
        for k,v in consts.items(): setattr(lr,k,v)
    m=motor(name); T0=t0(name); t=m["t"]-T0
    g=lr.ArmGate(delay)
    for i in range(0,len(t),6):
        if g.update(t[i], bool(m["valid"][i]), tuple(m["p"][i]), ypr_from_q(m["q"][i])):
            return t[i], g.alive_deg
    return None, g.alive_deg
old=dict(ALIVE_DEG=0.18, ALIVE_BLOCK_S=2.0, ALIVE_BLOCKS=3)
new=dict(ALIVE_DEG=lr.ALIVE_DEG, ALIVE_BLOCK_S=lr.ALIVE_BLOCK_S, ALIVE_BLOCKS=lr.ALIVE_BLOCKS)
for n in ["anclaje","estab","rot","m1","m3","mesa"]:
    a=run(n,12.0,old); b=run(n,lr.ARM_DELAY_S,new); c=run(n,0.0,new)
    real=[e["mono_ns"]*1e-9-t0(n) for e in events(n) if e["type"]=="LAB_ARM_REQUEST"]
    f=lambda x: "nunca" if x[0] is None else f"{x[0]:5.2f}s (vida {x[1]:.2f}°)"
    print(f"{n:8s} real {real[0] if real else None!s:>6.6} | antigua {f(a)} | nueva {f(b)} | sin espera {f(c)}")

"""Compara variantes del motor reproducidas en la placa: vibración por corrección visual y desviación frente a la base."""
import sys, json, numpy as np
from pathlib import Path
from load import NAMES, jl
B=Path("/Volumes/HumanDev/ANDA/Results/anda-lab-20261214/banco")
def load(f):
    P=[r for r in jl(f) if r.get("k")=="p"]; end=[r for r in jl(f) if r.get("k")=="end"]
    return dict(t=np.array([r["t"] for r in P])*1e-9, q=np.array([r["q"] for r in P]), p=np.array([r["p"] for r in P]),
                v=np.array([r["valid"] for r in P]), age=np.array([r["age"] for r in P]), end=end[0] if end else {})
def qmul(a,b):
    w1,x1,y1,z1=a.T; w2,x2,y2,z2=b.T
    return np.stack([w1*w2-x1*x2-y1*y2-z1*z2,w1*x2+x1*w2+y1*z2-z1*y2,w1*y2-x1*z2+y1*w2+z1*x2,w1*z2+x1*y2-y1*x2+z1*w2],-1)
def qinv(a): return a*np.array([1,-1,-1,-1])
def ang(a,b): return np.degrees(2*np.arccos(np.clip(np.abs(np.sum(a*b,-1)),0,1)))
def jumps(d, t0):
    # residuo de orientación frente a extrapolar a ritmo constante, en muestras con actualización visual
    q=d["q"]; k=np.arange(2,len(q)); pred=qmul(q[k-1],qmul(qinv(q[k-2]),q[k-1])); r=ang(pred,q[k])*60
    upd=np.zeros(len(q),bool); upd[1:]=np.diff(d["age"])<-20
    sel=(d["v"][k]==1)&(d["v"][k-1]==1)&(d["v"][k-2]==1)&(d["t"][k]-d["t"][0]>t0)
    return r[sel&upd[k]], r[sel&~upd[k]]
variants=sys.argv[1:] or ["rot50","rot100"]
print(f"{'sesión':10s} {'variante':8s} {'salto upd med/p95/max (′)':>28s} {'desv. vs base med/p95/max (′)':>30s} {'desv pos p95 (mm)':>17s} válidas  saltos/reinicios")
for key,name in NAMES.items():
    if key=="mesa": continue
    fb=B/f"base__{name}.jsonl"
    if not fb.exists(): continue
    b=load(fb); ju,jn=jumps(b,12)
    print(f"{key:10s} {'base':8s} {np.median(ju):8.2f} {np.percentile(ju,95):6.2f} {ju.max():7.1f}  {'':30s} {'':17s} {b['v'].mean()*100:5.1f}%  {b['end'].get('jumps')}/{b['end'].get('resets')}")
    for vname in variants:
        f=B/f"{vname}__{name}.jsonl"
        if not f.exists(): continue
        d=load(f); ju,jn=jumps(d,12)
        n=min(len(d["t"]),len(b["t"])); ok=(d["v"][:n]==1)&(b["v"][:n]==1)&(d["t"][:n]-d["t"][0]>12)
        dev=ang(d["q"][:n][ok],b["q"][:n][ok])*60; dp=np.linalg.norm(d["p"][:n][ok]-b["p"][:n][ok],axis=1)*1000
        print(f"{'':10s} {vname:8s} {np.median(ju):8.2f} {np.percentile(ju,95):6.2f} {ju.max():7.1f}  {np.median(dev):9.2f} {np.percentile(dev,95):7.2f} {dev.max():8.1f}  {np.percentile(dp,95):12.1f}     {d['v'].mean()*100:5.1f}%  {d['end'].get('jumps')}/{d['end'].get('resets')}")

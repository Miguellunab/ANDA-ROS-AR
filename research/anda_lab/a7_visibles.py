import numpy as np
from load import *
for n in ["anclaje","estab","rot","m1","m3"]:
    T0=t0(n); arm=[e["mono_ns"]*1e-9-T0 for e in events(n) if e["type"]=="LAB_ARMED"][0]
    S=jl(R/NAMES[n]/"core_1/states.jsonl")
    t=np.array([s["mono_ns"]*1e-9-T0 for s in S]); vis=np.array([s.get("glasses_visible_lines",0) for s in S]); st=[s["state_code"] for s in S]
    sel=t>arm+0.3
    dt=np.diff(t,append=t[-1])
    novis=(vis==0)&sel
    gaps=[]; s0=None
    for i in np.where(sel)[0]:
        if novis[i] and s0 is None: s0=i
        if not novis[i] and s0 is not None: gaps.append((t[s0],t[i]-t[s0],st[s0])); s0=None
    if s0 is not None: gaps.append((t[s0],t[-1]-t[s0],st[s0]))
    tot=sum(g[1] for g in gaps); dur=t[-1]-arm
    print(f"== {n}: con líneas visibles {100*(1-tot/dur):.0f}% de {dur:.0f}s tras anclar; huecos: "+", ".join(f"{a:.1f}s+{d:.1f}s({s[:12]})" for a,d,s in gaps if d>0.25))

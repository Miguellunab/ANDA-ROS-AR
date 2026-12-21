import numpy as np
from load import *
for n in ["anclaje","m1","m3","rot"]:
    T0=t0(n); L=[r for r in lines(n)]; arm=[e["mono_ns"]*1e-9-T0 for e in events(n) if e["type"]=="LAB_ARMED"][0]
    end=json.load(open(R/NAMES[n]/"meta.json"))
    recs=[(r["mono_ns"]*1e-9-T0, bool(r["quads"]), r["lab"].split(":")[0].split("(")[0], r["why"]) for r in L]
    # gaps without quads after arm
    gaps=[]; start=None; why=set()
    for (t,q,lab,w) in recs:
        if t<arm: continue
        if not q and start is None: start=t; why=set([lab+"|"+w[:40]])
        elif not q: why.add(lab+"|"+w[:40])
        elif q and start is not None: gaps.append((start,t-start,why)); start=None
    if start is not None: gaps.append((start, recs[-1][0]-start, why))
    tot=sum(d for _,d,_ in gaps)
    m=motor(n); tm=m["t"]-T0
    print(f"== {n}: sin líneas tras anclar {tot:.1f}s en {len(gaps)} huecos (sesión hasta {tm[-1]:.0f}s)")
    for s,d,w in gaps:
        if d>0.2: print(f"   {s:6.1f}s  {d:4.1f}s  {sorted(w)[:3]}")
    ev=[(e["mono_ns"]*1e-9-T0,e["type"],str(e["payload"].get("detail",""))[:70]) for e in events(n) if "GAZE" in e["type"] or "HEADING" in e["type"] or "FOV" in e["type"] or "TURN" in e["type"]]
    for e in ev[:40]: print("     ev", f"{e[0]:.1f}", e[1], e[2])

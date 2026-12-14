import json, sys, numpy as np
from pathlib import Path
R = Path("/Volumes/HumanDev/ANDA/Results/anda-lab-20261214/sesiones")
def jl(p):
    out=[]
    for l in open(p, errors="replace"):
        try: out.append(json.loads(l))
        except ValueError: pass
    return out
for s in sorted(R.iterdir()):
    if not (s/"motor.jsonl").exists(): continue
    meta = json.load(open(s/"meta.json")); t0 = meta["mono_ns"]*1e-9
    mot = [r for r in jl(s/"motor.jsonl") if r.get("k")=="p"]
    T = np.array([r["t"] for r in mot])*1e-9; V=np.array([r["valid"] for r in mot]); S=[r["s"] for r in mot]
    P = np.array([r["p"] for r in mot]); Q=np.array([r["q"] for r in mot])
    ev = jl(s/"core_1/events.jsonl")
    lines = jl(s/"lines.jsonl")
    fv = T[np.argmax(V==1)]
    # motor t is CLOCK_MONOTONIC? compare to t0
    print("==", s.name)
    print(f" motor first t {T[0]-t0:.2f}s  first valid {fv-t0:.2f}s  states:", sorted(set(S)))
    for e in ev:
        if e["type"] in ("CORE_TRACKING_RECOVERED","LAB_ARM_REQUEST","LAB_ARMED","CORE_TRACKING_LOST","CORE_TRACKER_RECOVERED","CORE_TRACKER_DEGRADED","USER_INCIDENT_MARK","LAB_ARM_FORCED","CORE_RECENTER_RESET"):
            print(f"  {e['mono_ns']*1e-9-t0:7.2f} {e['type']} {str(e['payload'].get('detail',''))[:110]}")
    fq = next((r for r in lines if r["quads"]), None)
    print(f" first quads {fq['mono_ns']*1e-9-t0:.2f}s" if fq else " no quads")
    # validity gaps after first valid
    iv = np.where(V==1)[0]
    gaps = []
    lost=None
    for i in range(iv[0], len(V)):
        if not V[i] and lost is None: lost=T[i]
        if V[i] and lost is not None: gaps.append((lost-t0, T[i]-lost)); lost=None
    print(" motor invalid gaps:", [(round(a,1),round(b,2)) for a,b in gaps])
    print(" duration", round(T[-1]-t0,1))

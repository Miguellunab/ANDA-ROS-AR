import json, numpy as np, sys
from pathlib import Path
R = Path("/Volumes/HumanDev/ANDA/Results/anda-lab-20261214/sesiones")
for s in sorted(R.iterdir()):
    if not (s/"motor.jsonl").exists(): continue
    t0 = json.load(open(s/"meta.json"))["mono_ns"]*1e-9
    rows=[]; other=[]
    for l in open(s/"motor.jsonl"):
        try: r=json.loads(l)
        except ValueError: continue
        if r.get("k")=="p": rows.append(r)
        else: other.append((len(rows), r))
    T=np.array([r["t"] for r in rows])*1e-9-t0; lat=np.array([r["lat"] for r in rows]); age=np.array([r["age"] for r in rows])
    dt=np.diff(T)
    print("==", s.name, "poses", len(T), "dt med %.4f max %.3f"%(np.median(dt), dt.max()), "lat p50 %.1f p99 %.1f max %.1f"%(np.percentile(lat,50),np.percentile(lat,99),lat.max()))
    big = np.where(lat>60)[0]
    # group
    grp=[]
    for i in big:
        if grp and i-grp[-1][-1]<=40: grp[-1].append(i)
        else: grp.append([i])
    for g in grp:
        i=g[np.argmax(lat[g])]
        near=[o for (k,o) in other if abs(k-i)<60 and o.get("k") not in ("s",)]
        print(f"  t={T[i]:6.2f} lat max {lat[i]:.0f}ms n={len(g)} valid={rows[i]['valid']} s={rows[i]['s']} near:", [ (o.get('k'), o.get('t'), o.get('dyaw')) for o in near][:4])

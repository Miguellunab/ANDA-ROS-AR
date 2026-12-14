import numpy as np
from load import *
def rotvec_between(qa,qb):
    # angle (deg) of qa^-1 qb
    d=np.abs(np.sum(qa*qb,1)).clip(0,1); return np.degrees(2*np.arccos(d))
for n in ["estab","rot","m1","m3","anclaje"]:
    m=motor(n); T0=t0(n); t=m["t"]-T0; p=m["p"]; q=m["q"]; v=m["valid"]==1
    ev=events(n); arm=[e["mono_ns"]*1e-9-T0 for e in ev if e["type"]=="LAB_ARMED"][0]
    sel=v&(t>arm)
    # second difference of position (jump at visual updates)
    i=np.where(sel)[0]; i=i[(i>2)&(i<len(t)-2)]
    dp=np.diff(p,axis=0)   # dp[k]=p[k+1]-p[k]
    acc=np.linalg.norm(dp[i]-dp[i-1],axis=1)  # jump at sample i
    # rotation: angular step vs neighbors
    ang=rotvec_between(q[:-1],q[1:])  # step angle k->k+1
    jang=np.abs(ang[i]-0.5*(ang[i-1]+ang[i+1]))
    # visual update instants: where age resets
    age=m["age"]; upd=np.where((np.diff(age)<-20))[0]+1
    upd=upd[np.isin(upd,i)]
    nonupd=np.setdiff1d(i,upd)
    print(f"== {n}: armed at {arm:.1f}s, {len(upd)} visual updates after arm")
    print(f"   pos jump at update: med {1000*np.median(acc[np.searchsorted(i,upd)]):.2f} mm p95 {1000*np.percentile(acc[np.searchsorted(i,upd)],95):.2f} max {1000*acc[np.searchsorted(i,upd)].max():.1f} | non-update med {1000*np.median(acc[np.searchsorted(i,nonupd)]):.3f} mm")
    # rotation jump at update: compare orientation at update vs predicted from previous step (constant rate)
    jr=[]
    for k in upd:
        jr.append(abs(ang[k-1]-ang[k-2]))
    # better: orientation residual: angle between q[k] and q[k-1]*(q[k-2]^-1 q[k-1])
    def qmul(a,b):
        w1,x1,y1,z1=a; w2,x2,y2,z2=b
        return np.array([w1*w2-x1*x2-y1*y2-z1*z2,w1*x2+x1*w2+y1*z2-z1*y2,w1*y2-x1*z2+y1*w2+z1*x2,w1*z2+x1*y2-y1*x2+z1*w2])
    def qinv(a): return a*np.array([1,-1,-1,-1])
    def resid(k):
        pred=qmul(q[k-1],qmul(qinv(q[k-2]),q[k-1]))
        return np.degrees(2*np.arccos(min(1,abs(np.dot(pred,q[k])))))
    ru=np.array([resid(k) for k in upd]); rn=np.array([resid(k) for k in nonupd[::7]])
    print(f"   rot jump at update: med {ru.mean()*60:.2f}' p95 {np.percentile(ru,95)*60:.2f}' max {ru.max()*60:.1f}' (arcmin) | non-update med {np.median(rn)*60:.3f}'")
    # reloc corrections
    rr=[o for o in other(n) if o.get("k")=="r"]
    print("   reloc corrections:", len(rr), "dyaw(deg) abs med %.3f max %.3f; dp(mm) med %.1f max %.1f"%(np.median([abs(o['dyaw']) for o in rr]) if rr else 0, max([abs(o['dyaw']) for o in rr] or [0]), 1000*np.median([np.linalg.norm(o['dp']) for o in rr]) if rr else 0, 1000*max([np.linalg.norm(o['dp']) for o in rr] or [0])))

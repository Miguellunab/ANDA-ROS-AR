import numpy as np
from load import *
for n in ["m1","m3","anclaje","rot","estab"]:
    m=motor(n); T0=t0(n); t=m["t"]-T0; p=m["p"]; v=m["valid"]==1
    arm=[e["mono_ns"]*1e-9-T0 for e in events(n) if e["type"]=="LAB_ARMED"][0]
    print(f"== {n}")
    # print 1 Hz table
    for s in np.arange(2,t[-1],2.0):
        k=np.searchsorted(t,s)
        if k>=len(t): break
        R=qmat(m["q"][k:k+1])[0]
        # heading: IMU body -> forward is -Y? body: +X left, +Y back, +Z up (per lite_pose comment). forward = -Y body
        f=R@np.array([0,-1,0.]); yaw=np.degrees(np.arctan2(f[1],f[0])); pitch=np.degrees(np.arcsin(np.clip(f[2],-1,1)))
        print(f"  t={s:5.1f} v={int(v[k])} p=({p[k,0]:+.2f},{p[k,1]:+.2f},{p[k,2]:+.3f}) yaw={yaw:+6.0f} pitch={pitch:+4.0f}")
    rr=[o for o in other(n) if o.get("k")=="r"]
    for o in rr: print("   reloc", o)

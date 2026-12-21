import numpy as np
from load import *
def ang(qa,qb): return np.degrees(2*np.arccos(np.clip(np.abs(np.sum(qa*qb,-1)),0,1)))
print("Inclinación: ángulo entre R·a (media 0.5 s) y la vertical, cabeza quieta antes del anclaje")
for n in ["anclaje","estab","rot","m1","m3"]:
    m=motor(n); s=sensors(n); T0=t0(n)
    tm=m["t"]-T0; I=s["imu"]; ti=I[:,0]*1e-9-T0; acc=I[:,5:8]
    fv=tm[np.argmax(m["valid"]==1)]
    out=[]
    for a in np.arange(fv, 14.5, 1.0):
        k=(ti>=a)&(ti<a+0.5); j=np.searchsorted(tm,a+0.25)
        R=qmat(m["q"][j:j+1])[0]; aw=R@acc[k].mean(0)
        out.append(np.degrees(np.arccos(aw[2]/np.linalg.norm(aw))))
    # position / yaw change relative to pose at fv+1
    j0=np.searchsorted(tm,fv+0.5)
    zs=[m["p"][np.searchsorted(tm,a),2]-m["p"][j0,2] for a in np.arange(fv+0.5,14.5,1.0)]
    print(f" {n}: primera válida {fv:.2f}s | tilt° por s: "+" ".join(f"{x:.2f}" for x in out))
    print(f"      z rel (cm): "+" ".join(f"{100*x:+.1f}" for x in zs))
print("\nMicro-movimiento de la cabeza (giro máx. dentro de cada bloque), ventana anterior al anclaje")
for B in (0.5,1.0,2.0):
    allmins=[]
    for n in ["anclaje","estab","rot","m1","m3"]:
        m=motor(n); T0=t0(n); tm=m["t"]-T0; v=m["valid"]==1
        fv=tm[np.argmax(v)]
        idx=np.where(v&(tm>fv+0.3)&(tm<14.5))[0][::6]   # ~33 Hz como el núcleo
        q=m["q"][idx]; t=tm[idx]
        blocks=[]
        b0=t[0]
        while b0+B<=t[-1]:
            k=(t>=b0)&(t<b0+B); qq=q[k]
            blocks.append(ang(qq,qq[0]).max()); b0+=B
        blocks=np.array(blocks); allmins.append(blocks)
    a=np.concatenate(allmins)
    print(f" bloque {B}s: n={len(a)} min {a.min():.3f}° p5 {np.percentile(a,5):.3f}° mediana {np.median(a):.3f}°")
# table: gyro integration on mesa session
s=sensors("mesa"); I=s["imu"]; t=I[:,0]*1e-9; g=I[:,2:5]
for B in (0.5,1.0,2.0):
    vals=[]; b0=t[0]+3
    while b0+B<t[-1]-1:
        k=(t>=b0)&(t<b0+B); th=np.cumsum(g[k]*0.001,axis=0)
        vals.append(np.degrees(np.linalg.norm(th,axis=1)).max()); b0+=B
    vals=np.array(vals); print(f" mesa (giróscopo crudo, con sesgo) bloque {B}s: mediana {np.median(vals):.3f}° p95 {np.percentile(vals,95):.3f}° max {vals.max():.3f}°")
    gb=g-g.mean(0)
    vals=[]; b0=t[0]+3
    while b0+B<t[-1]-1:
        k=(t>=b0)&(t<b0+B); th=np.cumsum(gb[k]*0.001,axis=0)
        vals.append(np.degrees(np.linalg.norm(th,axis=1)).max()); b0+=B
    vals=np.array(vals); print(f"   mesa sin sesgo medio: mediana {np.median(vals):.3f}° max {vals.max():.3f}°")

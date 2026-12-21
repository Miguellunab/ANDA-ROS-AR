import sys, json, numpy as np
from banco import OUT, Session
from anda_ar_v03.pose_buffer import ros_quat_to_ypr_deg as ypr
n=sys.argv[1]; s=Session(OUT/"fisicas/sesiones"/n); k=json.load(open(OUT/f"fisicas/{n}.clave.json"))["pasos"]
t=np.array([x["mono_ns"] for x in s.lines])*1e-9; h=np.array([x.get("h_above_floor_m") or np.nan for x in s.lines],float); p=np.array([np.nan if x.get("pitch_down_deg") is None else x["pitch_down_deg"] for x in s.lines],float); v=np.array([bool(x["quads"]) for x in s.lines])
P=np.array([x["pose"][:3] for x in s.poses]); pt=np.array([x["mono_ns"] for x in s.poses])*1e-9
print("poses columnas",s.poses[0]["pose"]); t0=k[0]["mono_ns"]*1e-9; print("fin poses",pt[-1]-t0)
for q in k: print(round(q["mono_ns"]*1e-9-t0,1),q["etiqueta"],q["hora"],end=" | ")
print()
for a in np.arange(-8,pt[-1]-t0+1,2.):
    w=(t-t0>=a)&(t-t0<a+2); z=(pt-t0>=a)&(pt-t0<a+2)
    if w.sum()<2 or z.sum()<2: continue
    q=P[z]; d=np.linalg.norm(np.diff(q[::10],axis=0),axis=1).sum()
    print(f"{a:6.0f} h {np.nanmedian(h[w]):.2f} min {np.nanmin(h[w]):.2f} incl {np.nanmedian(p[w]):4.0f} lineas {100*v[w].mean():3.0f}% recorrido {d:.2f} m  pos {np.round(q[-1]-P[0],2)}")

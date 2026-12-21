"""CPU por hilo con reparto usr/sys y despertares por segundo (ampliación de mide_cpu.py).
  mide_hilos.py PID SEGUNDOS"""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mide_cpu import threads
def ctx(pid,tid):
    d=dict(l.split(":",1) for l in open(f"/proc/{pid}/task/{tid}/status") if "ctxt" in l)
    return int(d["voluntary_ctxt_switches"])+int(d["nonvoluntary_ctxt_switches"])
pid=int(sys.argv[1]); S=float(sys.argv[2])
def snap():
    out={}
    for t,(n,c) in threads(pid).items():
        st=open(f"/proc/{pid}/task/{t}/stat").read().rsplit(")",1)[1].split()
        out[t]=(n,int(st[11])/100,int(st[12])/100,ctx(pid,t))
    return out
a=snap(); t0=time.monotonic(); time.sleep(S); b=snap(); dt=time.monotonic()-t0
tot=0
rows=[]
for t in b:
    if t in a:
        u=(b[t][1]-a[t][1])/dt*100; s=(b[t][2]-a[t][2])/dt*100; tot+=u+s
        rows.append((u+s,b[t][0],t,round(u,1),round(s,1),round((b[t][3]-a[t][3])/dt)))
print("TOTAL %.1f %% de un núcleo"%tot)
for r in sorted(rows,reverse=True):
    if r[0]>0.5: print("  %-16s %5s %5.1f%% (usr %s sys %s) wakeups/s %d"%(r[1],r[2],r[0],r[3],r[4],r[5]))

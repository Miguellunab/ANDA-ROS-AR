import json,sys,statistics as st
"""Resumen por nucleo, frecuencia, temperatura e hilos a partir de los .jsonl de sampler.py"""
def load(p): return [json.loads(l) for l in open(p)]
for name in sys.argv[1:]:
    s=load(name); s=s[3:] if len(s)>8 else s
    print("=====",name.split('/')[-1],"n=",len(s))
    cores=list(zip(*[x['core_pct'] for x in s]))
    print(" core_pct avg:",[round(st.mean(c),1) for c in cores],"total avg",round(st.mean(st.mean(c) for c in cores),1),"| max total",round(max(sum(x['core_pct'])/4 for x in s),1))
    print(" mhz min/avg:",min(min(x['core_mhz']) for x in s),round(st.mean(st.mean(x['core_mhz']) for x in s)),"gpu mhz set:",sorted({x['gpu_mhz'] for x in s}))
    tmax={}
    for x in s:
        for k,v in x['temp'].items(): tmax[k]=max(tmax.get(k,0),v)
    print(" temp max:",dict(sorted(tmax.items(),key=lambda a:-a[1])[:4]))
    print(" mem_avail min MB",min(x['mem_avail_mb'] for x in s),"swap max",max(x['swap_used_mb'] for x in s),"load1 max",max(x['load1'] for x in s))
    th={}
    for x in s:
        for pid,p in x['procs'].items():
            for k,v in p['thr'].items():
                key=p['cmd'][:28]+' | '+k.split(':',1)[1]
                th.setdefault(key,[]).append(v[0])
    n=len(s)
    rows=sorted(((sum(v)/n,k) for k,v in th.items()),reverse=True)[:10]
    for a,k in rows: print(f"   {a:6.1f}% core  {k}")

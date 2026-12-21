#!/usr/bin/env python3
"""Muestreador 1 Hz de auditoria ANDA/UNO Q (solo lectura). Uso: sampler.py SEG SALIDA.jsonl"""
import json, os, sys, time, glob
dur, out = float(sys.argv[1]), sys.argv[2]
def stat():
    r = {}
    for l in open('/proc/stat'):
        if l.startswith('cpu') and l[3].isdigit():
            f = l.split(); v = list(map(int, f[1:9])); r[f[0]] = (sum(v), v[3] + v[4])
    return r
def rd(p, d=None):
    try: return open(p).read().strip()
    except Exception: return d
zones = {os.path.basename(z): rd(z + '/type') for z in glob.glob('/sys/class/thermal/thermal_zone*')}
def procs():
    r = {}
    for p in glob.glob('/proc/[0-9]*'):
        c = rd(p + '/cmdline', '').replace('\0', ' ')
        if any(name in c for name in ('anda_ar_linux', 'anda_carina_owner', 'direct_runtime', 'anda_ar_v03')):
            if 'sampler' in c or 'pgrep' in c: continue
            th = {}
            for t in glob.glob(p + '/task/*'):
                s = rd(t + '/stat')
                if not s: continue
                n = s[s.index('(') + 1:s.rindex(')')]; f = s[s.rindex(')') + 2:].split()
                th[os.path.basename(t) + ':' + n] = (int(f[11]) + int(f[12]), int(f[36]))
            m = rd(p + '/status', '')
            rss = [int(l.split()[1]) for l in m.splitlines() if l.startswith('VmRSS')]
            r[os.path.basename(p)] = {'cmd': c[:90], 'threads': th, 'rss_kb': rss[0] if rss else 0}
    return r
hz = os.sysconf('SC_CLK_TCK'); prev = stat(); pp = procs(); t0 = time.time(); fo = open(out, 'w')
while time.time() - t0 < dur:
    time.sleep(1 - (time.time() - t0) % 1)
    cur = stat(); cp = procs(); s = {'t': round(time.time() - t0, 1)}
    s['core_pct'] = [round(100 * (1 - (cur[k][1] - prev[k][1]) / max(1, cur[k][0] - prev[k][0])), 1) for k in sorted(cur)]
    s['core_mhz'] = [int(rd(f'/sys/devices/system/cpu/cpu{i}/cpufreq/scaling_cur_freq', 0)) // 1000 for i in range(4)]
    s['temp'] = {zones[z][:12]: int(rd(f'/sys/class/thermal/{z}/temp', 0)) / 1000 for z in zones}
    s['gpu_mhz'] = int(rd('/sys/class/devfreq/5900000.gpu/cur_freq', 0)) // 1000000
    mi = {l.split(':')[0]: int(l.split()[1]) for l in open('/proc/meminfo')}
    s['mem_avail_mb'] = mi['MemAvailable'] // 1024; s['swap_used_mb'] = (mi['SwapTotal'] - mi['SwapFree']) // 1024
    s['load1'] = float(open('/proc/loadavg').read().split()[0])
    s['viture_usb'] = int(any(rd(d + '/idVendor') == '35ca' for d in glob.glob('/sys/bus/usb/devices/*')))
    pr = {}
    for pid, d in cp.items():
        old = pp.get(pid, {}).get('threads', {})
        pr[pid] = {'cmd': d['cmd'], 'rss_mb': d['rss_kb'] // 1024, 'thr': {k: [round(100 * (v[0] - old.get(k, (v[0], 0))[0]) / hz, 1), v[1]] for k, v in d['threads'].items() if v[0] - old.get(k, (v[0], 0))[0] > 0}}
    s['procs'] = pr
    fo.write(json.dumps(s) + '\n'); fo.flush(); prev, pp = cur, cp

"""Consumo de la placa mientras se ven las líneas, una muestra por segundo. 100 = un núcleo; la placa tiene 4.

  python3 consumo.py ARCHIVO.jsonl ...    tabla comparativa (en el Mac o en la placa)
"""
import json,os,sys,threading,time
from pathlib import Path
GRUPOS={'anda_ar_linux':'app','anda_engine':'motor','ld-linux-aarch6':'motor','anda_tap':'tap'}     # como lab_run.Metrics
CALENTAR=5                                  # segundos iniciales que no cuentan

def _ticks():
    """(total, libre) de los cuatro núcleos."""
    v=list(map(int,Path('/proc/stat').read_text().split('\n',1)[0].split()[1:9]))
    return sum(v),v[3]+v[4]
def _proceso(pid):
    s=Path(f'/proc/{pid}/stat').read_text(); f=s[s.rindex(')')+2:].split()
    return s[s.index('(')+1:s.rindex(')')],int(f[11])+int(f[12])
def _num(ruta):
    try:
        return int(Path(ruta).read_text())
    except (OSError,ValueError):
        return 0

class Consumo(threading.Thread):
    def __init__(self,modo,carpeta,run,medidas,perfil=None):
        super().__init__(daemon=True); carpeta.mkdir(exist_ok=True)
        self.archivo=carpeta/f"{time.strftime('%Y%m%d_%H%M%S')}_{modo}.jsonl"; self.modo,self.run_dir,self.medidas,self.perfil=modo,run,medidas,perfil
        self.fin=threading.Event(); self.pids={}; self.buscado=-99
    def _buscar(self):
        """Quién es quién. Recorrer /proc cuesta: sólo cada 5 s."""
        if time.monotonic()-self.buscado<5:
            return
        self.buscado=time.monotonic(); p={os.getpid():'pantalla'}
        for d in os.listdir('/proc'):
            if d.isdigit() and int(d) not in p:
                try:
                    n=GRUPOS.get(_proceso(d)[0])
                    if not n:
                        orden=Path(f'/proc/{d}/cmdline').read_bytes()
                        n='nucleo' if b'trabajador.py' in orden else 'audio' if b'musica_ble.py' in orden else None
                    if n:
                        p[int(d)]=n
                except (OSError,ValueError):
                    pass
        self.pids=p
    def _leer(self):
        r={}
        for pid in self.pids:
            try:
                r[pid]=_proceso(pid)[1]
            except (OSError,ValueError):
                pass
        return time.monotonic(),_ticks(),r
    def run(self):
        hz=os.sysconf('SC_CLK_TCK'); self._buscar(); antes=self._leer(); t0=antes[0]; m0=self.medidas()
        zonas=list(Path('/sys/class/thermal').glob('thermal_zone*/temp'))
        with self.archivo.open('w') as f:
            f.write(json.dumps(dict(modo=self.modo,perfil=self.perfil,inicio=time.time()))+'\n')
            while not self.fin.wait(1):
                self._buscar(); h=self._leer(); dt=h[0]-antes[0]; cpu={}
                for pid,v in h[2].items():
                    if pid in antes[2]:
                        n=self.pids[pid]; cpu[n]=round(cpu.get(n,0)+100*(v-antes[2][pid])/hz/dt,1)
                tot,lib=h[1][0]-antes[1][0],h[1][1]-antes[1][1]; m=self.medidas(); d=m.fotogramas-m0.fotogramas
                r=dict(t=round(h[0]-t0,1),total=round(400*(1-lib/max(tot,1)),1),cpu=cpu,temp=max(map(_num,zonas),default=0)/1000,
                       mhz=_num('/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq')//1000)
                if d>0:
                    r.update(fps=round(d/dt,1),retardo=round((m.latencia_ms-m0.latencia_ms)/d,1),dibujo=round((m.codificar_ms-m0.codificar_ms)/d,1),tarde=m.tarde-m0.tarde,n=d)
                try:
                    s=json.loads((self.run_dir/'status.json').read_text()); r.update({k:s.get(k) for k in ('state','armed','losses','lines')})
                except (OSError,ValueError,TypeError):
                    pass
                f.write(json.dumps(r)+'\n'); f.flush(); antes,m0=h,m
    def terminar(self):
        self.fin.set(); self.join(3)
        print(tabla([self.archivo]),flush=True)

def q(v,p=.5):
    v=sorted(x for x in v if x is not None)
    return v[min(len(v)-1,int(p*len(v)))] if v else None
def resumen(archivo):
    l=[json.loads(x) for x in Path(archivo).read_text().splitlines() if x.strip()]
    r=[x for x in l[1:] if x['t']>CALENTAR]
    if not r:
        return None
    est=[x for x in r if x.get('state')]; n=sum(x.get('n',0) for x in r)
    g=lambda k:q([x.get('cpu',{}).get(k,0) for x in r])
    return dict(modo=l[0]['modo'],seg=len(r),anda=q([sum(x.get('cpu',{}).values()) for x in r]),total=q([x['total'] for x in r]),p95=q([x['total'] for x in r],.95),pantalla=g('pantalla'),app=g('app'),motor=g('motor'),
                nucleo=g('nucleo'),tap=g('tap'),audio=g('audio'),otros=q([x['total']-sum(x.get('cpu',{}).values()) for x in r]),fps=q([x.get('fps') for x in r]),retardo=q([x.get('retardo') for x in r]),retardo95=q([x.get('retardo') for x in r],.95),
                tarde=100*sum(x.get('tarde',0) for x in r)/n if n else None,temp=max(x['temp'] for x in r),mhz=min(x['mhz'] for x in r),
                seguim=100*sum(x['state']!='TRACKING_LOST' for x in est)/len(est) if est else None,
                perdidas=(est[-1].get('losses') or 0)-(est[0].get('losses') or 0) if est else None)
COLS=(('modo','modo'),('seg','s'),('anda','ANDA'),('total','placa'),('p95','p95'),('pantalla','pantalla'),('motor','motor'),('app','app'),('nucleo','núcleo'),('tap','tap'),('audio','audio'),('otros','otros'),('fps','img/s'),
      ('retardo','retardo'),('retardo95','ret.p95'),('tarde','tarde %'),('temp','°C'),('mhz','MHz mín'),('seguim','seguim.%'),('perdidas','pérdidas'))
def tabla(archivos):
    f=[r for r in map(resumen,archivos) if r]
    if not f:
        return '   (medición demasiado corta: hacen falta más de 6 segundos con líneas)'
    v=lambda x:'-' if x is None else x if isinstance(x,str) else f'{x:.0f}'
    return '\n'.join(' '.join(f'{c:>9}' for c in fila) for fila in [[t for _,t in COLS]]+[[v(r[k]) for k,_ in COLS] for r in f])+'\n   ANDA = suma de sus procesos; placa = todo. 100 = un núcleo, máximo 400. Retardo en ms.'
if __name__=='__main__':
    print(tabla(sys.argv[1:]))

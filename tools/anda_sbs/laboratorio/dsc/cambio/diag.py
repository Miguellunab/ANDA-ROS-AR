"""Cronología del EDID al volver de Full SBS a 2D. Gafas en la mesa."""
import sys,time,os,signal
import cambio
from cambio import *
ordenes=[x.split(':') for x in sys.argv[1].split(',')]   # código:segundos, o 'v' para emitir 1080p60 sin mirar el EDID
os.chdir(AQUI)
for s in (signal.SIGTERM,signal.SIGHUP): signal.signal(s,lambda *_:sys.exit(1))
t=Prueba.__new__(Prueba); t.perfil=t.estado=None; t.sbs=False; t.g=t.pan=None
try:
    t.__init__(); print(t.a_sbs(codificar(por_ojo('espera',ojo='i'))),flush=True); time.sleep(1); t.soltar_sbs()
    t0=time.monotonic(); ant=None
    for o,plazo in ordenes:
        plazo=float(plazo)
        if o=='v':
            m=timing(1920,1080,2000,1130); m.timing[1:3]=1952,1957; m.timing[6:8]=1089,1094
            im=LINEAS[t.lin]; t.pan.encender(m,im); a=time.monotonic()
            print(f'{a-t0:.2f} 1080p60 emitido',flush=True)
            try:
                t.estable(crc2d(im),4,plazo); print(f'{time.monotonic()-t0:.2f} CRC correcto',t.k.link(),flush=True); time.sleep(1)
            except RuntimeError as e: print(e,t.k.link(),flush=True)
        else: print(f'{time.monotonic()-t0:.2f} orden {o}',t.g.modo(int(o)),flush=True)
        f=time.monotonic()+plazo
        while time.monotonic()<f:
            t.pan.sondear(); v=((kms.DP/'status').read_text().strip(),dtd())
            if v!=ant: print(f'{time.monotonic()-t0:.2f}',v,flush=True); ant=v
            time.sleep(.03)
        print(f'{time.monotonic()-t0:.2f} modo',t.g.modo(1),flush=True)
finally:
    t.cerrar()

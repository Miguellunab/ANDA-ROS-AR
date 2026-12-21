"""Banco temporal, sin instalación ni cambios persistentes en el ANX7625."""
import argparse
import fcntl
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path
from PIL import Image
import kms
from nativo import enlace, paquetes, vivo
from prueba import Probe,modes,timing,dtd
from recuperar import recuperar, verificado
from puente import Bridge, configure, restore, mute, RX

def carina(code=None):
    name='status' if code is None else str(code)
    cmd=['./modo']+([] if code is None else [name])
    with open(name+'.log','wb') as log:
        p=subprocess.run(cmd,timeout=17,stdout=log,stderr=subprocess.STDOUT)
    for line in Path(name+'.log').read_text(errors='replace').splitlines():
        if line.startswith(('SDK ','Carina 0x')):
            print(line,flush=True)
    if code and p.returncode:
        raise RuntimeError('Fallo de Carina')

class BlankProbe(Probe):
    def write(self, img):
        # Probe.setup dibuja letras RGB antes del modeset. Sustituir por negro.
        self.mem[:self.pitch*self.height]=bytes(self.pitch*self.height)


def trial(args):
    ratio=args.ratio
    expected=paquetes.control(ratio,args.paquetes)
    pps,data=paquetes.frame('.',ratio)
    width=3840//ratio
    if args.temporal:
        vivo.baseline()
    else:
        enlace.check(0)
        enlace.arm(0)
    check=vivo.check if args.temporal else enlace.check
    img=Image.frombytes('RGB',(width,1080),data,'raw',args.order)
    modes['T']=timing(width,1080,1334 if ratio==3 else 2000,1130)
    m=modes['T']
    m.timing[1:3]=(1302,1306) if ratio==3 else (1952,1957)
    m.timing[6:8]=(1089,1094)
    if ratio==2:
        m.clock=135601
    screen=None
    try:
        carina(50)
        for _ in range(40):
            if dtd()==(3840,1080,271200):
                break
            time.sleep(.3)
        else:
            raise RuntimeError('Sin EDID Full SBS')
        if args.temporal:
            screen=BlankProbe('T')
        else:
            with enlace.transition(ratio,args.paquetes):
                screen=BlankProbe('T')
        b=Bridge()
        b.status()
        s=b.snapshot()
        name=f'backup/{time.time_ns()}.json'
        Path(name).write_text(json.dumps([[p,r,x.hex()] for (p,r),x in s.items()]))
        if s!=b.snapshot():
            raise RuntimeError('Estado del puente inestable')
        try:
            configure(b,s,pps,ratio)
            screen.verify()
            if args.temporal:
                irq=vivo.interrupts()
                vivo.load(10*ratio+args.paquetes)
            check(expected)
            Probe.write(screen,img)
            back=Image.frombytes('RGB',img.size,screen.mem[:screen.pitch*1080],'raw','BGRX',screen.pitch)
            if back.tobytes('raw',args.order)!=data:
                raise RuntimeError('Framebuffer alterado')
            print('Framebuffer verificado',len(data),'bytes',flush=True)
            time.sleep(.06)
            screen.verify()
            check(expected)
            if args.temporal and vivo.interrupts()!=irq:
                raise RuntimeError('Actividad IRQ DSI antes de habilitar vídeo')
            b.write(RX,0x28,0x20)
            for i in range(args.seconds):
                time.sleep(1)
                check(expected)
                screen.verify()
                if i in (0,2,5) or i%10==9:
                    b.status()
        finally:
            for sig in (signal.SIGTERM,signal.SIGHUP,signal.SIGINT):
                signal.signal(sig,signal.SIG_IGN)
            for attempt in range(3):
                try:
                    mute(b)
                    screen.mem[:screen.pitch*1080]=bytes(screen.pitch*1080)
                    time.sleep(.06)
                    if args.temporal:
                        vivo.unload()
                    restore(b,s)
                    break
                except Exception as err:
                    print(err,flush=True)
                    time.sleep(.25)
            else:
                raise RuntimeError('Revisar recuperación del puente')
    finally:
        try:
            try:
                if args.temporal:
                    vivo.unload()
            finally:
                if screen:
                    screen.close()
        finally:
            recuperar()
            if args.temporal:
                vivo.baseline()
            else:
                enlace.check(0)

if __name__=='__main__':
    os.chdir(Path(__file__).resolve().parent)
    parser=argparse.ArgumentParser()
    parser.add_argument('--ensayo-optico-en-banco',action='store_true',
                        help='Exclusivo banco sin usuario. Puede emitir ruido de colores.')
    parser.add_argument('--temporal',action='store_true')
    parser.add_argument('--paquetes',type=int,choices=(1,2),required=True)
    parser.add_argument('--ratio',type=int,choices=(2,3),default=3)
    parser.add_argument('--order',choices=('RGB','BGR'),default='RGB')
    parser.add_argument('--seconds',type=int,choices=range(2,6),default=3)
    args=parser.parse_args()
    if args.temporal and args.paquetes!=1:
        parser.error('Dos paquetes generan errores DSI. Usar sólo el barrido silenciado.')
    if args.temporal and args.seconds!=2:
        parser.error('El módulo temporal requiere --seconds 2')
    if not args.ensayo_optico_en_banco:
        parser.error('Salida desactivada. Usar generar.py para comprobar DSC sin emitir vídeo.')
    lock=open('.lock','w')
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    if not kms.connected() or not verificado() or subprocess.call(['pgrep','-x','anda_ar_linux'])==0:
        sys.exit('Se requiere 2D 1080p60, sin ANDA activo')
    os.close(kms.master())
    for sig in (signal.SIGTERM,signal.SIGHUP):
        signal.signal(sig,lambda *_:sys.exit(1))
    trial(args)

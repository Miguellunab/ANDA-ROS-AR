"""Comparación de transporte con ANX silenciado, sin modificar el modo Carina."""
from banco import (BlankProbe, Bridge, Image, RX, fcntl, kms, modes, mute, os,
                   paquetes, recuperar, signal, subprocess, sys, time, timing,
                   verificado, vivo)
from pathlib import Path


def sweep(ratio):
    width = 3840//ratio
    _,data = paquetes.frame('.',ratio)
    img = Image.frombytes('RGB',(width,1080),data)
    m = modes['T'] = timing(width,1080,1334 if ratio==3 else 2000,1130)
    m.timing[1:3] = (1302,1306) if ratio==3 else (1952,1957)
    m.timing[6:8] = (1089,1094)
    if ratio==2:
        m.clock=135601
    screen = BlankProbe('T')
    try:
        b=Bridge()
        av=b.read(RX,0x28)
        if av!=b'\x20' or b.read(RX,0x40)!=b'\x40':
            raise RuntimeError('Estado inicial inesperado')
        try:
            mute(b)
            if b.read(RX,0x28)!=b'\x10':
                raise RuntimeError('Sin silencio')
            from prueba import Probe
            Probe.write(screen,img)
            for count in (1,2):
                req=10*ratio+count
                screen.verify()
                print('Solicitud',req,flush=True)
                start=vivo.interrupts()
                try:
                    vivo.load(req)
                    vivo.check(paquetes.control(ratio,count))
                    time.sleep(.35)
                    b.status()
                finally:
                    vivo.unload()
                print('Delta IRQ DSI',vivo.interrupts()-start,flush=True)
                time.sleep(.45)
        finally:
            screen.write(None)
            time.sleep(.06)
            b.write(RX,0x28,av)
    finally:
        screen.close()


if __name__=='__main__':
    os.chdir(Path(__file__).resolve().parent)
    if sys.argv[1:]!=['--banco-sin-usuario']:
        sys.exit('Desactivado')
    lock=open('.lock','w')
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    if not kms.connected() or not verificado() or subprocess.call(['pgrep','-x','anda_ar_linux'])==0:
        sys.exit('Se requiere 2D 1080p60 sin ANDA')
    vivo.baseline()
    for sig in (signal.SIGTERM,signal.SIGHUP):
        signal.signal(sig,lambda *_:sys.exit(1))
    for ratio in (3,2):
        try:
            sweep(ratio)
        finally:
            recuperar()
            vivo.baseline()

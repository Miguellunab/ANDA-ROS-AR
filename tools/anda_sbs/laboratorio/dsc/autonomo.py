"""Full SBS desde la UNO Q sin Mac ni módulos de kernel. Imagen fija DSC vigilada con el CRC de las gafas.

Arranca en negro. La imagen sólo aparece cuando las gafas devuelven el CRC esperado del negro y se
silencia en cuanto el CRC de la imagen deja de coincidir.
"""
import argparse,fcntl,json,os,signal,subprocess,sys,time
from pathlib import Path
from PIL import Image
import kms
from banco import BlankProbe,carina
from medir import BORRADO,volver,informe
from nativo import vivo
from prueba import Probe,modes,timing,dtd
from puente import Bridge,configure,restore,mute,RX
from recuperar import verificado
from sink import Sink

def cargar(nombre):
    raw=Path(nombre+'.dsc').read_bytes()
    crc=tuple(json.loads(Path(nombre+'.json').read_text())['crc'])
    assert raw[:4]==b'DSCF' and len(raw)==132+3840*1080
    return raw[4:132],Image.frombytes('RGB',(1280,1080),raw[132:]),crc

def estable(k,crc,n,plazo):
    """Espera n lecturas seguidas con el CRC esperado."""
    t=time.time(); seguidas=0; ultimo=None
    while time.time()-t<plazo:
        for _,v in k.crc(2,.04):
            ultimo=v
            seguidas=seguidas+1 if v==crc else 0
        if seguidas>=n:
            return round(time.time()-t,2)
    raise RuntimeError(f'CRC no estable, esperado {crc}, último {ultimo}')

def mostrar(nombre,segundos):
    pps,negro,crc0=cargar('negro')
    pps2,img,crc=cargar(nombre)
    assert pps==pps2
    hs,he,ht=BORRADO['largo']
    m=modes['T']=timing(1280,1080,ht,1130)
    m.timing[1:3]=hs,he
    m.timing[6:8]=1089,1094
    screen=None
    try:
        carina(50)
        for _ in range(40):
            if dtd()==(3840,1080,271200):
                break
            time.sleep(.3)
        else:
            raise RuntimeError('Sin EDID Full SBS')
        screen=BlankProbe('T')
        b=Bridge(); k=Sink(b); s=b.snapshot()
        if s!=b.snapshot():
            raise RuntimeError('Puente inestable')
        Path('backup').mkdir(exist_ok=True)
        Path(f'backup/{time.time_ns()}.json').write_text(json.dumps([[p,r,x.hex()] for (p,r),x in s.items()]))
        irq=vivo.interrupts()
        malas=buenas=0
        try:
            configure(b,s,pps,3,antes=lambda:Probe.write(screen,negro),k=0x3d)
            b.write(RX,0x28,0x20)
            t0=estable(k,crc0,6,6)
            print('Negro DSC estable en',t0,'s',flush=True)
            Probe.write(screen,img)
            estable(k,crc,4,2)
            print('IMAGEN VISIBLE',nombre,crc,flush=True)
            fin=time.time()+segundos
            while time.time()<fin and not Path('fin').exists():
                screen.verify()
                bien=all(v==crc for _,v in k.crc(2,.05))
                buenas+=bien
                if not bien:
                    malas+=1
                    mute(b)
                    raise RuntimeError('La imagen dejó de coincidir. Silenciada.')
                if vivo.interrupts()!=irq:
                    raise RuntimeError('Errores DSI')
                time.sleep(.2)
        finally:
            for sig in (signal.SIGTERM,signal.SIGHUP,signal.SIGINT):
                signal.signal(sig,signal.SIG_IGN)
            informe(tipo='autonomo',img=nombre,buenas=buenas,malas=malas,irq=vivo.interrupts()-irq)
            for _ in range(4):
                try:
                    mute(b)
                    screen.mem[:screen.pitch*1080]=bytes(screen.pitch*1080)
                    time.sleep(.06)
                    restore(b,s)
                    break
                except Exception as err:
                    print('Reintento de restauración:',err,flush=True)
                    time.sleep(.25)
            else:
                raise RuntimeError('Revisar recuperación del puente')
    finally:
        Path('fin').unlink(missing_ok=True)
        if screen:
            screen.close()
        volver()

if __name__=='__main__':
    os.chdir(Path(__file__).resolve().parent)
    p=argparse.ArgumentParser()
    p.add_argument('imagen',nargs='?',default='ojos')
    p.add_argument('--segundos',type=int,default=10)
    p.add_argument('--banco-sin-usuario',action='store_true')
    a=p.parse_args()
    if not a.banco_sin_usuario:
        p.error('Modifica la salida de vídeo. Confirmar con --banco-sin-usuario.')
    lock=open('.lock','w')
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    if not kms.connected() or not verificado() or subprocess.call(['pgrep','-x','anda_ar_linux'],stdout=subprocess.DEVNULL)==0:
        sys.exit('Se requieren VITURE en 2D 1080p60 y ANDA cerrada')
    os.close(kms.master())
    for sig in (signal.SIGTERM,signal.SIGHUP):
        signal.signal(sig,lambda *_:sys.exit(1))
    mostrar(a.imagen,a.segundos)

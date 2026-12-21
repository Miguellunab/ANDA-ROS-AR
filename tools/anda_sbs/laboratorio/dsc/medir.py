"""Banco DSC medido con el CRC de las gafas. Puede emitir ruido. Gafas en la mesa, sin usuario."""
import argparse,fcntl,json,os,signal,subprocess,sys,time
from pathlib import Path
from PIL import Image
import kms
from banco import BlankProbe,carina
from nativo import paquetes,vivo
from prueba import Probe,modes,timing,dtd
from puente import Bridge,configure,restore,mute,RX
from recuperar import verificado,activo
from sink import Sink

BORRADO={'corto':(1302,1306,1334),'largo':(1339,1369,1468)}

def volver():
    """Carina no siempre termina en 60 Hz al primer intento. Alternar hasta comprobarlo."""
    for code in [49]+[51,49]*5:
        if verificado():
            print('2D 1080p60 verificado',dtd(),flush=True)
            return
        subprocess.run(['./modo',str(code)],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,timeout=17)
        for _ in range(14):
            time.sleep(.5)
            subprocess.run(['modetest','-M','msm','-c'],stdout=subprocess.DEVNULL)
            if verificado():
                break
        print('Carina',hex(code),dtd(),activo()[1:3],flush=True)
    raise RuntimeError('Sin 2D 1080p60. Reconecta las gafas.')

def informe(**kw):
    print(json.dumps(kw),flush=True)
    with open('medidas.jsonl','a') as f:
        f.write(json.dumps({'t':time.time(),**kw})+'\n')

def calibrar():
    """Imágenes 2D conocidas (negro, píxeles sueltos, patrón I/D) para deducir el CRC."""
    m=modes['T']=timing(1920,1080,2000,1130)
    m.timing[1:3]=1952,1957
    m.timing[6:8]=1089,1094
    if not (dtd()[2]==m.clock==135600):
        raise RuntimeError('Reloj 2D inesperado')
    s=BlankProbe('T')
    try:
        k=Sink(Bridge())
        informe(tipo='enlace',**k.link())
        def ver(nombre):
            time.sleep(.12)
            informe(tipo='crc2d',img=nombre,crc=k.crc(3),)
        ver('negro')
        n=1920*1080
        for back in (0,1,2,3,4,7,8,15):
            for val in (1,128):
                i=n-1-back
                y,x=divmod(i,1920)
                o=y*s.pitch+x*4
                s.mem[o:o+4]=bytes([0,0,val,0])
                ver(f'R{val}@-{back}')
                s.mem[o:o+4]=bytes(4)
        for i in (0,1,1919,1920):
            y,x=divmod(i,1920)
            o=y*s.pitch+x*4
            s.mem[o:o+4]=bytes([0,0,1,0])
            ver(f'R1@{i}')
            s.mem[o:o+4]=bytes(4)
        s.mem[:s.pitch*1080]=bytes([0,0,1,0])*n
        ver('R1 plano')
        Probe.write(s,Image.open('ojos.out.ppm').convert('RGB').crop((0,0,1920,1080)))
        ver('patron I')
        s.mem[:s.pitch*1080]=bytes(s.pitch*1080)
        ver('negro')
    finally:
        s.close()

def ensayo(a):
    expected=paquetes.control(3,1) if a.paquete else 0
    pps,data=paquetes.frame('.',3)
    vivo.baseline()
    img=Image.frombytes('RGB',(1280,1080),data,'raw',a.order)
    hs,he,ht=BORRADO[a.borrado]
    m=modes['T']=timing(1280,1080,ht,1130)
    m.timing[1:3]=hs,he
    m.timing[6:8]=1089,1094
    conf={'borrado':a.borrado,'paquete':a.paquete,'orden':a.order,'k':a.k,'tarde':a.tarde}
    screen=None
    try:
        if not a.crudo:
            carina(50)
            for _ in range(40):
                if dtd()==(3840,1080,271200):
                    break
                time.sleep(.3)
            else:
                raise RuntimeError('Sin EDID Full SBS')
        screen=BlankProbe('T')
        b=Bridge()
        k=Sink(b)
        s=b.snapshot()
        if s!=b.snapshot():
            raise RuntimeError('Puente inestable')
        Path(f'backup/{time.time_ns()}.json').write_text(json.dumps([[p,r,x.hex()] for (p,r),x in s.items()]))
        irq=vivo.interrupts()
        def emitir():
            screen.verify()
            if a.paquete:
                vivo.load(31)
                vivo.check(expected)
            Probe.write(screen,img)
            back=Image.frombytes('RGB',img.size,screen.mem[:screen.pitch*1080],'raw','BGRX',screen.pitch)
            if back.tobytes('raw',a.order)!=data:
                raise RuntimeError('Framebuffer alterado')
            time.sleep(.06)
            if vivo.interrupts()!=irq:
                raise RuntimeError('Errores DSI antes de habilitar vídeo')
        try:
            if a.crudo:
                # Los mismos bytes como RGB normal, sin DSC. Mide si Qualcomm los altera.
                emitir()
            elif a.tarde:
                configure(b,s,pps,3,k=a.k)
                emitir()
            else:
                configure(b,s,pps,3,antes=emitir,k=a.k)
            b.write(RX,0x28,0x20)
            b.status()
            r={}
            def linea():
                # Firma, contador, total H y reloj medidos por el transmisor, estado del enlace
                t0=time.time(); out=[]
                while time.time()-t0<a.segundos:
                    c=k.crc(2,.04)
                    tx=b.read(0x39,0x24,16)
                    out.append([round(time.time()-t0,2),c,tx.hex(),k.dpcd(0x202,4).hex()])
                    if vivo.interrupts()!=irq:
                        break
                for x in out[::max(1,len(out)//12)]:
                    print(x,flush=True)
                c=[tuple(y[1]) for x in out for y in x[1]]
                return {'lecturas':len(c),'frecuentes':[[list(v),c.count(v)] for v in sorted(set(c),key=c.count,reverse=True)[:4]]}
            for name,f in (('crc',linea),('paquetes',k.packets),
                           ('checksum',k.checksum),('enlace',k.link)):
                try:
                    r[name]=f()
                except (OSError,IOError) as err:
                    r[name]=str(err)
                if vivo.interrupts()!=irq:
                    break
            if a.paquete and not a.crudo:
                vivo.check(expected)   # el temporizador del módulo no debe haber vencido
            informe(tipo='crudo' if a.crudo else 'dsc',**conf,**r,irq=vivo.interrupts()-irq)
        finally:
            for sig in (signal.SIGTERM,signal.SIGHUP,signal.SIGINT):
                signal.signal(sig,signal.SIG_IGN)
            for _ in range(4):
                try:
                    mute(b)
                    screen.mem[:screen.pitch*1080]=bytes(screen.pitch*1080)
                    time.sleep(.06)
                    vivo.unload()
                    restore(b,s)
                    break
                except Exception as err:
                    print('Reintento de restauración:',err,flush=True)
                    time.sleep(.25)
            else:
                raise RuntimeError('Revisar recuperación del puente')
    finally:
        try:
            vivo.unload()
        finally:
            if screen:
                screen.close()
            volver()
            vivo.baseline()

if __name__=='__main__':
    os.chdir(Path(__file__).resolve().parent)
    p=argparse.ArgumentParser()
    p.add_argument('accion',choices=('volver','calibrar','dsc','crudo'))
    p.add_argument('--banco-sin-usuario',action='store_true')
    p.add_argument('--borrado',choices=BORRADO,default='largo')
    p.add_argument('--paquete',type=int,choices=(0,1),default=1,help='1 DSC nativo, 0 RGB888')
    p.add_argument('--order',choices=('RGB','BGR'),default='RGB')
    p.add_argument('--k',type=lambda x:int(x,0),default=0x3d)
    p.add_argument('--segundos',type=float,default=5)
    p.add_argument('--tarde',action='store_true',help='Orden anterior: reiniciar el receptor antes del DSC')
    a=p.parse_args()
    a.crudo=a.accion=='crudo'
    if not a.banco_sin_usuario:
        p.error('Modifica la salida de vídeo. Confirmar con --banco-sin-usuario.')
    lock=open('.lock','w')
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    if not kms.connected() or subprocess.call(['pgrep','-x','anda_ar_linux'],stdout=subprocess.DEVNULL)==0:
        sys.exit('Se requieren las VITURE y ANDA cerrada')
    for sig in (signal.SIGTERM,signal.SIGHUP):
        signal.signal(sig,lambda *_:sys.exit(1))
    if a.accion=='volver':
        os.close(kms.master())
        vivo.baseline()
        volver()
    elif not verificado():
        sys.exit('Comienza en 2D 1080p60. Usa volver.')
    elif a.accion=='calibrar':
        calibrar()
    else:
        ensayo(a)

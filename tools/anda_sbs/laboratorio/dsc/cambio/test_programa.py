"""Todas las teclas del programa con gafas y algoritmo simulados. El dibujo en vivo es el real, sin vídeo ni USB."""
import ctypes as c,os,pty,select,sys,time
import programa as g
from programa import lib,cambio

class Marcha:
    def __init__(s,comp): s.lanzada=False; s.run=None; s.dir=comp.dir; s.vive=True
    def lanzar(s,n,cm): s.lanzada=True; s.t=time.monotonic(); lib.pres_simular(c.c_void_p(s.dir),1)
    def viva(s): return s.vive
    def lista(s): return time.monotonic()-s.t>1.5
    def orden(s,**k): print('  [orden]',k)
    def cerrar(s):
        if s.lanzada: lib.pres_simular(None,0)
class Son:
    def nueva(s): print('  [voz] sesión nueva')
    def tic(s,run,suena): pass
    def callar(s,despedida=False): print('  [voz] callar',despedida)
class P(g.Programa):
    def __init__(s):
        s.son=None if s.solo else Son()
        s.comp=g.Compartida(); s.marcha=Marcha(s.comp); s.vista='m'; s.esperando=False; s.predicho=30; s.m50=True; s.negro=(None,(0,1,0)); s.casi2d=cambio.NEGRO_2D
        s.f={w:[c.create_string_buffer(w*4320) for _ in 'ab'] for w in (1280,1920)}
        class Pan: n=0; fd=-1; crtc=0; b={w:[(x,w*4,0) for x in l] for w,l in s.f.items()}
        Pan.voltear=lambda _,im: None; s.pan=Pan(); s.sbs=True
        class K: dpcd=lambda _,a,n: bytes((0x77,0,1))
        s.k=K()
    def a_sbs(s,img): s.sbs=True; s.crc=img[1]; return {'comprobada':2}
    def directo(s,im): assert im.size==(1920,1080); s.sbs=False; return {'comprobada':1.8}
    def estable(s,*a): pass
    def vigilar(s): pass
    def soltar_sbs(s): s.sbs=False
def hijo(args):
    g.Programa=P; cambio.Prueba.cerrar=lambda s: open('/tmp/cerrado','w').write('si'); cambio.kms.connected=lambda:True; cambio.kms.master=lambda:os.open('/dev/null',0)
    import recuperar; recuperar.verificado=lambda:True
    sys.argv=['programa',*args]; g.main()
def prueba(teclas,colgar=False,args=('perfil1','160')):
    if os.path.exists('/tmp/cerrado'): os.unlink('/tmp/cerrado')
    pid,fd=pty.fork()
    if not pid: hijo(args); os._exit(0)
    out=b''
    def lee(t):
        nonlocal out
        f=time.time()+t
        while time.time()<f:
            if select.select([fd],[],[],.1)[0]:
                try: out+=os.read(fd,9999)
                except OSError: return
    lee(2); os.write(fd,b'\n'); lee(2)
    for k,t in teclas: os.write(fd,k.encode()); lee(t)
    if colgar: os.close(fd)
    else: lee(3)
    print('salida',os.waitpid(pid,0)[1],'cierre hecho:',os.path.exists('/tmp/cerrado'),'restos:',[x for x in os.listdir('/dev/shm') if x.startswith('anda-pol')])
    if not colgar: print(out.decode().replace('\r',''))
est=g.ESTATURAS.read_text() if g.ESTATURAS.exists() else None
try:
    prueba([('r',.5),('n',1),('s',5),('2',1),('l',4),('1',.5),('s',2),('r',.5),('m',1),('s',2),('n',1),('l',2),('q',1)])
    prueba([('s',4)],True)
    prueba([('\n',3),('2',.5),('\n',2),('\n',3),('q',1)])      # Enter: menú → caminar → menú → caminar
    prueba([('1',1),('l',.5),('n',1),('m',1),('q',1)],args=('--solo-menu',))
    prueba([('\n',11),('h',9),('\n',1),('l',3),('q',1)],args=('perfil1','160','--modo','3d60'))      # consumo: 3D a 60, a 30 y 2D
finally:
    g.ESTATURAS.unlink(missing_ok=True)
    if est: g.ESTATURAS.write_text(est)

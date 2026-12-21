"""Recorre todas las teclas con unas gafas simuladas. No abre vídeo ni USB."""
import os,pty,signal,sys,time
import cambio

class P(cambio.Prueba):
    def __init__(self):
        self.m50=False; self.nuevas(); self.vista='l'; self.im2d('l')
        class Pan:
            def voltear(s,im): assert im.size==((1280,1080) if self.sbs else (1920,1080))
        self.pan=Pan()
    def a_sbs(self,img): assert img[0].size==(1280,1080); self.sbs=True; self.crc=img[1]; return {'comprobada':2}
    def directo(self,im): assert im.size==(1920,1080); self.sbs=False; return {'comprobada':1.8}
    def estable(self,*a): pass
    def vigilar(self): pass
    def cerrar(self): open('/tmp/cerrado','w').write('si')

def hijo(args):
    cambio.Prueba=P; cambio.kms.connected=lambda:True; cambio.kms.master=lambda:os.open('/dev/null',0)
    sys.path.insert(0,str(cambio.AQUI/'base'))
    import recuperar; recuperar.verificado=lambda:True
    sys.argv=['cambio.py','--banco-sin-usuario',*args]; cambio.main()

def prueba(teclas,colgar):
    try: os.unlink('/tmp/cerrado')
    except FileNotFoundError: pass
    pid,fd=pty.fork()
    if not pid:
        hijo(['perfil1']); os._exit(0)
    out=b''
    def lee(t):
        nonlocal out
        import select
        f=time.time()+t
        while time.time()<f:
            if select.select([fd],[],[],.1)[0]:
                try: out+=os.read(fd,9999)
                except OSError: return
    lee(3)
    for k in teclas: os.write(fd,k.encode()); lee(.7)
    if colgar: os.close(fd)
    else: lee(2)
    print(os.waitpid(pid,0)[1],'cierre hecho:',os.path.exists('/tmp/cerrado')); print(out.decode().replace('\r','') if not colgar else '')

prueba('mnm2slx1i0dsxm9?q',False)
prueba('m',True)

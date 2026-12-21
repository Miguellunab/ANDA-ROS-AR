"""Menú y algoritmo de ANDA, cada uno en 3D (por ojo, con el perfil del calibrador) y en 2D, sin reiniciar nada al cambiar.

  ./programa                  último perfil calibrado y su última estatura
  ./programa NOMBRE [CM]      ese perfil (estatura en centímetros)
  ./programa --solo-menu [NOMBRE]   sólo el menú, para enseñar los perfiles
  ./programa --comprobar      prueba del dibujo sin gafas ni vídeo

Usa la app de ANDA instalada sin modificarla (pantalla_falsa.c). Los perfiles se leen de ~/anda-perfiles cada vez.
"""
import argparse,ctypes as c,fcntl,json,mmap,os,re,select,shutil,signal,socket,subprocess as sp,sys,termios,time,tty
from pathlib import Path
from PIL import Image
import cambio
from sonido import Sonido
from consumo import Consumo
from cambio import AQUI,kms,lib,codificar,perfiles,por_ojo,crc2d,cal

LAB=Path.home()/'ANDA-LAB'
SESIONES=AQUI/'sesiones'
ESTATURAS=AQUI/'estaturas.json'
TAM=1<<20                                   # de sobra para `compartida`
VISTAS={'m':'MENÚ 3D','n':'MENÚ 2D','s':'ALGORITMO 3D','l':'ALGORITMO 2D'}
TRES='ms'
AYUDA='''
              3D con su perfil     2D normal
  MENÚ               m                 n
  ALGORITMO          s                 l

  Enter   del menú a caminar, y de caminar al menú
  h       líneas 3D a 60 o a 30 Hz
  r       volver a colocar las líneas (de pie, quieto y mirando al frente)
  q       salir (espera a que diga «Listo»)

  PERSONA   {perfiles}
'''
AYUDA_MENU='''
  m  menú 3D con el perfil     n  menú 2D normal     q  salir (espera a que diga «Listo»)

  PERSONA   {perfiles}
'''
class Medidas(c.Structure):
    _fields_=[(n,c.c_double) for n in 'fotogramas codificar_ms latencia_ms latencia_max_ms periodo_ms error franjas tarde'.split()]
lib.pres_perfil.argtypes=[c.c_int,c.c_int]+[c.c_double]*4
lib.pres_iniciar.argtypes=[c.c_void_p,c.c_int,c.c_uint32,c.c_uint32,c.c_uint32,c.c_void_p,c.c_void_p]+[c.c_int]*6
lib.pres_img.restype=lib.pres_dsc.restype=c.c_void_p

class Compartida:
    def __init__(self):
        self.ruta=Path(f'/dev/shm/anda-poligonos-{os.getpid()}')
        with self.ruta.open('wb') as f:
            f.truncate(TAM)
        with self.ruta.open('r+b') as f:
            self.mem=mmap.mmap(f.fileno(),TAM)
        self.dir=c.addressof(c.c_char.from_buffer(self.mem))
    def cerrar(self):
        self.ruta.unlink(missing_ok=True)

def perfil_activo(estado):
    e=estado or cal.default()
    for k,o in enumerate('id'):
        v=e[o]; lib.pres_perfil(k,e['ojo'] in ('ambos',o),v['x'],v['y'],v['escala'],v['giro'])

class Marcha:
    """El algoritmo de ANDA-LAB, precargado para que arranque rápido."""
    def __init__(self,comp):
        env=dict(re.findall(r'^([A-Z_]+)="?([^"#\n]*)',(LAB/'lab.env').read_text(),re.M)); self.env=env
        e=dict(os.environ,TZ=env.get('ZONA','America/Bogota'),PYTHONUNBUFFERED='1',ANDA_POLIGONOS=str(comp.ruta),
               PYTHONPATH=':'.join(str(LAB/'app/src'/p) for p in ('anda_ar_v03','anda_ar_v02','anda_ar_lines','anda_ar_perception')))
        self.run=None; self.buzon=b''; self.lanzada=False
        self.p=sp.Popen([env['PYTHON_BIN'],str(Path.home()/'anda-servicio/trabajador.py')],stdin=sp.PIPE,stdout=sp.PIPE,
                        stderr=open(AQUI/'marcha.log','wb'),env=e,start_new_session=True)
        os.set_blocking(self.p.stdout.fileno(),False)
    def lanzar(self,nombre,cm):
        ojos=f'{(cm-7)/100:.2f}'
        shutil.rmtree(SESIONES,ignore_errors=True); SESIONES.mkdir()      # sólo se guarda la última, para diagnóstico
        orden=dict(sesiones=str(SESIONES),perfil=re.sub(r'[^A-Za-z0-9]','',nombre or 'prueba')[:12] or 'prueba',prueba='menu',configs=[],
                   datos=dict(ojos_m=ojos,origen='programa 2D/3D'),
                   args=['--native',str(AQUI/'pantalla_sbs.sh'),'--tap',str(LAB/'bin/anda_tap'),'--engine',self.env['ENGINE'],
                         '--config',self.env['CONFIG'],'--eye-height',ojos,'--no-record'])
        self.p.stdin.write(json.dumps(orden).encode()+b'\n'); self.p.stdin.flush(); self.lanzada=True; self.t=time.monotonic()
    def viva(self):
        return self.p.poll() is None
    def lista(self):
        """Suelo y rumbo anclados: ya hay líneas que enseñar."""
        if not self.run:
            self.buzon+=self.p.stdout.read() or b''
            for l in self.buzon.split(b'\n')[:-1]:
                try:
                    self.run=Path(json.loads(l)['run'])
                except (ValueError,KeyError):
                    pass
        try:
            return bool(self.run and json.loads((self.run/'status.json').read_text()).get('armed'))
        except (OSError,ValueError):
            return False
    def orden(self,**kw):
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as s:
            s.sendto(json.dumps(kw).encode(),('127.0.0.1',50054))
    def cerrar(self):
        if self.p.poll() is None:
            if self.lanzada:
                self.p.send_signal(signal.SIGINT)
            else:
                self.p.stdin.close()
            try:
                self.p.wait(20)
            except sp.TimeoutExpired:
                # Sólo los procesos que nacieron de éste.
                hijos={int(x) for x in sp.run(['pgrep','-P',str(self.p.pid)],capture_output=True,text=True).stdout.split()}
                for x in hijos|{self.p.pid}:
                    try:
                        os.kill(x,signal.SIGKILL)
                    except OSError:
                        pass
                self.p.wait()

class Programa(cambio.Prueba):
    def __init__(self):
        from puente import Bridge
        from sink import Sink
        print('Preparando...',flush=True)
        self.pps=c.string_at(c.addressof(c.c_char.in_dll(lib,'dscr_pps')),128)
        casi=Image.new('RGB',(3840,1080)); casi.paste((0,8,0),(0,1072,6,1080))
        self.negro=codificar(casi); self.casi2d=casi.crop((0,0,1920,1080))
        if not self.solo:
            self.comp=Compartida(); self.marcha=Marcha(self.comp); self.son=Sonido(voz=False) if self.medir else Sonido()
        self.m50=cambio.dtd()==(3840,1080,271200)
        if not self.m50:
            self.g=cambio.Gafas()
        self.pan=cambio.Pantalla()
        self.b=Bridge(); self.k=Sink(self.b)
        self.vista='m'; self.esperando=False; self.predicho=30
        self.pan.encender(cambio.timing2d() if self.m50 else self._modo2d(),cambio.NEGRO_2D)
        time.sleep(.3)
        self.a_sbs(codificar(por_ojo('espera',self.estado)))
        if self.g:                                  # ANDA necesita la conexión USB; las gafas se quedan en modo por ojo
            self.g.cerrar(); self.g=None

    # ---- imágenes fijas
    def imagen(self,cual,tres):
        if tres:
            img=codificar(por_ojo(cual,self.estado))
            if not self.sbs:
                return self.a_sbs(img)['comprobada']
            self.pan.voltear(img[0]); self.crc=img[1]; self.estable(self.crc,2,2)
        else:
            im=cal.source(cual,'i',1080)
            if self.sbs:
                return self.directo(im)['comprobada']
            self.pan.voltear(im); self.crc=crc2d(im); self.estable(self.crc,2,2)

    # ---- líneas en vivo
    def vivo(self):
        return self.pres is not None
    def empezar(self,tres):
        w=1280 if tres else 1920
        if self.sbs!=tres:
            self.a_sbs(self.negro) if tres else self.directo(self.casi2d)
        from nativo import vivo
        self.irq=vivo.interrupts()
        perfil_activo(self.estado)
        (ma,pa,fa),(mb,pb,fb)=self.pan.b[w]
        lib.pres_cada(2 if tres and self.hz==30 else 1)
        self.refs=[c.c_char.from_buffer(x) for x in (ma,mb)]
        hilos,minimo=(2,0) if tres else (1,0)
        lib.pres_iniciar(self.comp.dir,self.pan.fd,self.pan.crtc,fa,fb,*(c.addressof(x) for x in self.refs),pa,pb,self.pan.n,int(tres),hilos,minimo)
        self.pres=tres; self.t_pres=time.monotonic(); self.crc=None
        if self.medir:
            self.consumo=Consumo(self.modo_actual(),AQUI/'resultados',self.marcha.run,lambda:self.medidas(False),self.perfil); self.consumo.start()
    def modo_actual(self):
        return '2d' if self.vista=='l' else f'3d{self.hz}'
    def medidas(self,cero=True):
        d=Medidas(); lib.pres_medidas(c.byref(d),int(cero)); return d
    def parar(self):
        if self.vivo():
            if self.consumo:
                self.consumo.terminar(); self.consumo=None
            d=self.medidas(); self.pan.n=lib.pres_parar(); tres=self.pres; self.pres=None; self.refs=None
            self.crc=(0,0,0)
            if d.fotogramas>10:
                n=d.fotogramas
                r=dict(vista='s' if tres else 'l',fps=round(1000*(n-1)/max(d.periodo_ms,1),1),codificar_ms=round(d.codificar_ms/n,1),
                       retardo_ms=round(d.latencia_ms/n,1),retardo_max_ms=round(d.latencia_max_ms,1),franjas=round(d.franjas/n))
                with open(AQUI/'medidas.jsonl','a') as f:
                    f.write(json.dumps({'t':time.time(),'perfil':self.perfil,**r})+'\n')
                print(f"   ({r['fps']:.0f} imágenes por segundo, {r['retardo_ms']:.0f} ms de retardo)",flush=True)

    # ---- teclas
    def decir(self,s):
        print(f"► {VISTAS[self.vista]}"+(f" · perfil: {self.perfil or 'ninguno'}" if self.vista in TRES else '')+s,flush=True)
    def orden(self,o):
        if self.solo and o not in 'mn':
            return print('Este comando sólo enseña el menú.',flush=True)
        if self.son and (o!='l' or self.medir):
            self.son.callar(o in 'mn')      # con la señal todavía en 2D
        self.parar(); self.vista=o; tres=o in TRES; self.esperando=False
        if o in 'mn':
            t=self.imagen('espera',tres)
            if self.marcha and self.marcha.lanzada:      # cada vuelta al menú termina la sesión: la siguiente persona ancla de nuevo
                self.marcha.cerrar(); self.marcha=Marcha(self.comp)
        else:
            if not self.marcha.viva():
                self.marcha=Marcha(self.comp)
            if not self.marcha.lanzada:
                self.marcha.lanzar(self.perfil,self.cm); self.son.nueva(); self.predicho=30
            if self.marcha.lista():
                t=None; self.empezar(tres)
            else:
                t=self.imagen('iniciando',tres); self.esperando=True
        self.decir(f'   ({t} s en negro)' if t else '')
        if self.esperando:
            print('  De pie, quieto y mirando al frente hasta que salgan las líneas.',flush=True)
    def elegir(self,n):
        todos=perfiles(); nombres=list(todos)
        if n>len(nombres):
            return print('No hay perfil',n,flush=True)
        self.perfil=nombres[n-1] if n else None; self.estado=todos.get(self.perfil)
        if self.vista in 'mn' and self.perfil in estaturas():
            self.cm=estaturas()[self.perfil]
        if self.vivo():
            perfil_activo(self.estado)
        elif self.sbs:
            self.imagen('iniciando' if self.esperando else 'espera',True)
        if not self.solo:
            print(f'  Estatura: {self.cm} cm',flush=True)
        self.decir('' if self.vista in TRES else f'   (el perfil {self.perfil or "ninguno"} se verá en 3D)')
    def ritmo(self):
        self.hz=90-self.hz; print(f'  Líneas 3D a {self.hz} Hz como máximo.',flush=True)
        if self.vivo() and self.vista=='s':
            self.parar(); self.empezar(True)
    def recolocar(self):
        if self.vista not in 'sl' or not self.marcha or not self.marcha.lanzada:
            return print('Primero entra al algoritmo con s o l.',flush=True)
        self.marcha.orden(cmd='recenter'); print('  Líneas recolocadas.',flush=True)

    def tic(self):
        """Varias veces por segundo."""
        h=time.monotonic()
        if self.vista in 'sl' and not self.marcha.viva():
            self.son.callar(); self.parar(); self.esperando=False
            print('El algoritmo se cerró solo. Pulsa s o l para volver a abrirlo.',flush=True)
            self.vista='m' if self.vista=='s' else 'n'; self.imagen('problema',self.vista=='m')
        elif self.esperando and self.marcha.lista():
            self.esperando=False; print('  Líneas colocadas, ya puede caminar.',flush=True); self.empezar(self.vista=='s')
        if self.son:
            self.son.tic(self.marcha.run,self.vista=='l' or self.medir and self.vista=='s')
        if h-self.visto<1:
            return
        self.visto=h
        if not self.vivo():
            return self.vigilar()
        d=self.medidas(False)
        if d.error:
            raise RuntimeError(f'La pantalla dejó de aceptar imágenes ({int(d.error)})')
        # Con imagen en movimiento no hay CRC esperado: se vigilan los errores del enlace.
        from nativo import vivo
        from puente import mute
        estado=self.k.dpcd(0x202,3)
        if vivo.interrupts()!=self.irq or estado[0]!=0x77 or not estado[2]&1:
            if self.sbs:
                mute(self.b)
            raise RuntimeError(f'La señal dejó de ser buena ({estado.hex()}). Silenciada.')
        if h-self.t_pres>2 and d.fotogramas>60:
            # ANDA predice la cabeza hasta que sale la luz: retardo medido, 8 ms de barrido y 5 de las gafas (lab_run.py).
            ms=min(80,max(15,d.latencia_ms/d.fotogramas+13))
            if abs(ms-self.predicho)>3:
                self.predicho=ms; self.marcha.orden(cmd='predict',ms=round(ms,1))

    def cerrar(self):
        for s in (signal.SIGTERM,signal.SIGHUP,signal.SIGINT):
            signal.signal(s,signal.SIG_IGN)
        try:
            if self.son:
                self.son.callar()
            if self.vivo():
                self.parar()
            if self.sbs:
                self.soltar_sbs()
        finally:
            try:
                if self.marcha:
                    self.marcha.cerrar()
                if self.comp:
                    self.comp.cerrar()
            finally:
                super().cerrar()

def estaturas():
    try:
        return json.loads(ESTATURAS.read_text())
    except (OSError,ValueError):
        return {}

def ultimo():
    try:
        return (cambio.PERFILES/'activo').read_text().strip()
    except OSError:
        return None

def comprobar(segundos=3):
    """Marcha simulada, sin gafas: tiempos, y la última imagen en vivo frente a la codificación completa."""
    comp=Compartida(); lib.pres_simular(c.c_void_p(comp.dir),1)
    try:
        for tres,hilos in ((0,1),(1,1),(1,2),(1,3),(1,4)):
            w=1280 if tres else 1920
            f=[c.create_string_buffer(w*4*1080) for _ in 'ab']
            for nombre,e in (('ninguno',None),*perfiles().items()):
                if not tres and e:
                    continue
                perfil_activo(e); cpu=time.process_time(); t=time.monotonic()
                lib.pres_iniciar(comp.dir,-1,0,0,0,*(c.addressof(x) for x in f),w*4,w*4,0,tres,hilos,0)
                time.sleep(segundos); lib.pres_congelar(1); time.sleep(.2)
                d=Medidas(); lib.pres_medidas(c.byref(d),0); cpu=time.process_time()-cpu; t=time.monotonic()-t; n=max(d.fotogramas,1)
                igual=''
                if tres:
                    im=Image.frombytes('RGB',(3840,1080),c.string_at(lib.pres_img(),3840*1080*4),'raw','BGRX')
                    assert im.getbbox(); ref=codificar(im)[0].tobytes()
                    assert ref==c.string_at(lib.pres_dsc(),3840*1080),'DSC distinto'
                    fb=Image.frombytes('RGB',(1280,1080),f[lib.pres_visible()].raw,'raw','BGRX',5120).tobytes(); assert fb==ref,'búfer distinto'
                    igual='bits iguales'
                    if os.environ.get('GUARDAR'):
                        im.save(f"/tmp/vivo-{nombre}.png")
                lib.pres_congelar(0); lib.pres_parar()
                print(f"{'3D' if tres else '2D'} {hilos} hilos {nombre:8} {1000*n/max(d.periodo_ms,1):4.0f} fps  dibujar+codificar {d.codificar_ms/n:5.1f} ms  retardo {d.latencia_ms/n:5.1f} (máx {d.latencia_max_ms:3.0f}) ms  franjas {d.franjas/n:4.0f}  CPU {100*cpu/t:3.0f} %  {igual}",flush=True)
    finally:
        lib.pres_simular(None,0); comp.cerrar()

def main():
    p=argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('perfil',nargs='?'); p.add_argument('estatura',nargs='?',type=int); p.add_argument('--comprobar',action='store_true'); p.add_argument('--solo-menu',action='store_true')
    p.add_argument('--modo',choices=('2d','3d60','3d30'),help='mide el consumo, con metrónomo y sin voz; Enter camina en ese modo')
    a=p.parse_args(); os.chdir(AQUI)
    if a.comprobar:
        return comprobar()
    todos=perfiles()
    if a.perfil and a.perfil.isdigit() and a.perfil not in todos and not a.estatura:
        a.perfil,a.estatura=None,int(a.perfil)          # sólo la estatura
    if a.perfil and a.perfil not in todos:
        sys.exit(f'No existe el perfil {a.perfil}. Hay: '+(', '.join(todos) or 'ninguno'))
    nombre=a.perfil or (ultimo() if ultimo() in todos else None)
    est=estaturas()
    cm=157 if a.solo_menu else a.estatura or est.get(nombre or '')
    if not cm:
        r=input(f'Estatura de {nombre or "la persona"} en cm [157]: ').strip(); cm=int(r) if r.isdigit() else 157
    if not 120<=cm<=220:
        sys.exit('La estatura debe estar entre 120 y 220 cm')
    if not a.solo_menu:
        ESTATURAS.write_text(json.dumps({**est,nombre or '':cm}))
    candados=[]
    for f in (AQUI/'.lock',Path.home()/'anda-calibrador/.lock'):
        if f.parent.exists():
            candados.append(f.open('w'))
            try:
                fcntl.flock(candados[-1],fcntl.LOCK_EX|fcntl.LOCK_NB)
            except BlockingIOError:
                sys.exit('Las gafas están ocupadas: cierra el calibrador o la otra prueba.')
    os.chdir(AQUI/'base')
    if not kms.connected():
        sys.exit('No detecto las gafas. Revisa el cable.')
    if sp.call(['pgrep','-x','anda_ar_linux'],stdout=sp.DEVNULL)==0:
        sys.exit('ANDA está en marcha. Detenla desde la app y vuelve a probar.')
    try:
        os.close(kms.master())
    except (RuntimeError,OSError):
        sys.exit('Otro programa está usando las gafas. Ciérralo primero.')
    input('Deja las gafas en la mesa y pulsa Enter. Te aviso cuando se puedan poner.')
    from recuperar import verificado
    if cambio.dtd()!=(3840,1080,271200) and not verificado():
        print('Las gafas no están a 60 Hz. Las preparo, tarda hasta medio minuto...',flush=True)
        from medir import volver
        try:
            volver()
        except RuntimeError:
            sys.exit('No lo conseguí. Desconecta y conecta las gafas, y vuelve a probar.')
    os.chdir(AQUI)
    for s in (signal.SIGTERM,signal.SIGHUP):
        signal.signal(s,lambda *_:sys.exit(1))
    antes=termios.tcgetattr(0) if sys.stdin.isatty() else None
    t=Programa.__new__(Programa); t.perfil=nombre; t.estado=todos.get(nombre); t.cm=cm
    t.solo=a.solo_menu; t.medir=bool(a.modo); t.hz=30 if a.modo=='3d30' else 60; t.consumo=None; t.son=None; t.sbs=False; t.g=t.pan=t.pres=t.marcha=t.comp=t.crc=None; t.visto=0; error=None
    try:
        t.__init__()
        def ayuda():
            print((AYUDA_MENU if t.solo else AYUDA).format(perfiles='   '.join(['0 ninguno']+[f'{i} {n}' for i,n in enumerate(perfiles(),1)])),flush=True)
            print(f"Perfil: {t.perfil or 'ninguno'}"+('' if t.solo else f', {t.cm} cm'),flush=True)
        ayuda(); print('Listo el menú: ya se pueden poner las gafas.',flush=True)
        if antes:
            tty.setcbreak(0); termios.tcflush(0,termios.TCIFLUSH)
        while True:
            if not select.select([0],[],[],.2)[0]:
                t.tic()
                continue
            k=os.read(0,1).decode(errors='replace').lower()
            if k in ('','q','\x04'):
                if k and t.son:
                    t.son.callar(t.vista=='l')
                break
            if k in '\r\n':
                k='m' if t.vista in 'sl' else 's' if a.modo in ('3d60','3d30') else 'l'
            if k in VISTAS:
                t.orden(k)
            elif k in '0123456789':
                t.elegir(int(k))
            elif k=='h' and not t.solo:
                t.ritmo()
            elif k=='r':
                t.recolocar()
            elif k.strip():
                ayuda()
            t.tic()
    except KeyboardInterrupt:
        pass
    except (RuntimeError,OSError) as err:
        error=err
    finally:
        try:
            if antes:
                termios.tcsetattr(0,termios.TCSADRAIN,antes)
            if error:
                print('\nSe detuvo:',error)
            print('Saliendo: quítate las gafas y espera, hasta medio minuto...',flush=True)
        except (OSError,termios.error):
            sys.stdout=sys.stderr=open(AQUI/'cierre.log','w')
        t.cerrar()
        print('Listo. Gafas como estaban.',flush=True)

if __name__=='__main__':
    main()

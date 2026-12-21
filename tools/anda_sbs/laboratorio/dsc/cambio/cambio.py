"""Prueba aislada: alternar desde la terminal entre el menú por ojo (Full SBS) y líneas al azar (1080p).

  python3 -B cambio.py --comprobar              sin tocar el vídeo
  python3 -B cambio.py --banco-sin-usuario [PERFIL]   la prueba, con un perfil del calibrador
No usa ni modifica ANDA. Mantiene abiertas la pantalla y la sesión USB para que no aparezca la consola entre cambios.
"""
import argparse,ctypes as c,fcntl,json,mmap,os,random,select,signal,subprocess,sys,termios,threading,time,tty
from pathlib import Path
from PIL import Image,ImageDraw
AQUI=Path(__file__).resolve().parent
sys.path[:0]=[str(AQUI/'base'),str(Path.home()/'anda-servicio')]
import kms
from kms import drm,ref,u32,u64,check
from limite import timing
import calibrar as cal
from calibrar import dtd

lib=c.CDLL(str(AQUI/'libdscr.so'))
NEGRO_2D=Image.new('RGB',(1920,1080))
PERFILES=Path.home()/'anda-perfiles'
AYUDA='''
  PERSONA   {perfiles}

  MENÚ      m  3D con su perfil     n  2D normal (como hoy)
  LÍNEAS    s  3D con su perfil     l  2D normal (como hoy)
            x  otras líneas al azar

  i / d     menú 3D sólo en el ojo izquierdo / derecho
  q         salir (espera a que diga «Listo»)
'''
VISTAS={'m':'MENÚ 3D','i':'MENÚ 3D, sólo ojo izquierdo','d':'MENÚ 3D, sólo ojo derecho','s':'LÍNEAS 3D',
        'n':'MENÚ 2D','l':'LÍNEAS 2D'}

def codificar(im):
    sal,crc=c.create_string_buffer(3840*1080),(c.c_uint16*3)()
    lib.dscr_imagen(im.tobytes('raw','BGRX'),sal,crc)
    return Image.frombytes('RGB',(1280,1080),sal.raw),tuple(crc)

def timing2d():
    """1080p60 a 148,5 MHz, 88/44/148: la señal con la que el audio no corta la IMU. La de las gafas (135,6 MHz) sí la corta."""
    m=timing(1920,1080,2200,1125,flags=0); m.timing[1:3]=2008,2052
    return m

def crc2d(im):
    crc=(c.c_uint16*3)(); lib.crc_rgb(im.tobytes(),1920*1080,crc)
    return tuple(crc)

def perfiles():
    """Los del calibrador, releídos cada vez. {nombre: estado}"""
    r={}
    for p in sorted(PERFILES.glob('*.json')):
        try:
            d=json.loads(p.read_text()); assert d['version']==1 and d['height']==1080
            r[p.stem]=cal.validate({**d['state'],'patron':'espera'})
        except (OSError,ValueError,KeyError,TypeError,AssertionError):
            print('Perfil ilegible, no se usa:',p.name)
    return r

_fuente,LINEAS=cal.source,{}
def _origen(patron,ojo,h):
    if patron in ('iniciando','problema') and patron not in LINEAS:
        _fuente('espera',ojo,h)             # deja pantalla.py en la ruta
        from pantalla import dibujar
        LINEAS[patron]=dibujar(patron,1920,h)
    return LINEAS.get(patron) or _fuente(patron,ojo,h)
cal.source=_origen

def por_ojo(patron,estado=None,ojo=None):
    """La misma transformación que el calibrador."""
    e={**(estado or cal.default()),'patron':patron}
    if ojo:
        e['ojo']=ojo
    return cal.render(e,1080)

def lineas():
    im=Image.new('RGB',(1920,1080)); d=ImageDraw.Draw(im)
    for _ in range(random.randint(2,5)):
        y,w,g,t=random.randint(330,980),random.randint(200,700),random.randint(8,30),random.randint(-25,25)
        x=960+random.randint(-150,150)
        d.polygon([(x-w,y-t-g),(x+w,y+t-g),(x+w,y+t+g),(x-w,y-t+g)],fill=(0,255,70))
    return im

def usb():
    """Número de dispositivo USB de las gafas. Si cambia, se han reiniciado."""
    return sorted((p.name,(p/'devnum').read_text().strip()) for p in Path('/sys/bus/usb/devices').iterdir()
                  if (p/'idVendor').exists() and (p/'idVendor').read_text().strip()=='35ca')

class Gafas:
    """Sesión USB única."""
    modos_iniciales=(49,)
    def __init__(self):
        self.p=subprocess.Popen(['./carina_vivo'],cwd=AQUI,stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                                stderr=open(AQUI/'sdk.log','wb'),start_new_session=True)
        self.r=[]; self.hay=threading.Condition()
        threading.Thread(target=self._leer,daemon=True).start()
        try:
            if self._esperar(15)[1] not in self.modos_iniciales:
                raise RuntimeError('Modo inicial de gafas incompatible')
        except BaseException:
            self.cerrar()
            raise
    def _leer(self):
        for l in self.p.stdout:
            if l.startswith(b'@I '):
                self.muestra(l)
            if l.startswith(b'@R '):
                with self.hay:
                    self.r.append(tuple(map(int,l.split()[1:]))); self.hay.notify()
    def muestra(self,linea):
        pass
    def _esperar(self,plazo):
        with self.hay:
            if not self.hay.wait_for(lambda:self.r,plazo):
                raise RuntimeError('Las gafas no responden por USB')
            return self.r.pop(0)
    def modo(self,n):
        self.p.stdin.write(b'%d\n'%n); self.p.stdin.flush()
        return self._esperar(8)
    def cerrar(self):
        try:
            self.p.stdin.close(); self.p.wait(12)
        except Exception:
            self.p.kill(); self.p.wait()

class Pantalla:
    """Un único descriptor DRM de principio a fin: la consola no reaparece entre modos."""
    def __init__(self):
        self.fd=kms.master()
        self.con=u32(int((kms.DP/'connector_id').read_text()))
        info=subprocess.check_output(['modetest','-M','msm','-p'],text=True)
        self.crtc=int(info.split('CRTCs:')[1].strip().splitlines()[1].split()[0])
        self.b={w:[self._bufer(w) for _ in range(2)] for w in (1280,1920)}
        self.n=0
    def _bufer(self,w):
        h,pitch,size,fb,off=u32(),u32(),u64(),u32(),u64()
        check(drm.drmModeCreateDumbBuffer(self.fd,w,1080,32,0,ref(h),ref(pitch),ref(size)))
        check(drm.drmModeAddFB(self.fd,w,1080,24,32,pitch,h,ref(fb)))
        check(drm.drmModeMapDumbBuffer(self.fd,h,ref(off)))
        m=mmap.mmap(self.fd,size.value,offset=off.value); m[:]=bytes(size.value)
        return m,pitch.value,fb.value
    def _pintar(self,im):
        """Siempre en el búfer que no se ve."""
        self.n^=1
        m,pitch,fb=self.b[im.width][self.n]
        m[:pitch*1080]=im.tobytes('raw','BGRX',pitch)
        return fb
    def sondear(self):
        """Relee el EDID. Devuelve los modos del conector."""
        p=drm.drmModeGetConnector(self.fd,self.con)
        if not p:
            return []
        try:
            return [kms.Mode.from_buffer_copy(m) for m in p.contents.modes[:p.contents.count]]
        finally:
            drm.drmModeFreeConnector(p)
    def encender(self,modo,im):
        fb=self._pintar(im)
        check(drm.drmModeSetCrtc(self.fd,self.crtc,fb,0,0,ref(self.con),1,ref(modo)))
    def voltear(self,im):
        """Cambio completo entre dos refrescos: nunca se ve un fotograma DSC a medio escribir."""
        fb=self._pintar(im)
        for _ in range(20):
            if not drm.drmModePageFlip(self.fd,self.crtc,fb,0,None):
                break
            time.sleep(.005)
        else:
            raise OSError(c.get_errno(),'Sin cambio de página')
        time.sleep(.04)
    def cerrar(self):
        for l in self.b.values():
            for m,_,_ in l:
                m.close()
        os.close(self.fd)

class Prueba:
    def __init__(self):
        from puente import Bridge
        from sink import Sink
        self.sbs=self.m50=False; self.s=None; self.crc=None; self.pan=self.g=None
        self.pps=c.string_at(c.addressof(c.c_char.in_dll(lib,'dscr_pps')),128)
        print('Preparando imágenes...',flush=True)
        # Marca casi invisible en una esquina: el CRC del negro puro es 0, igual que el de «sin imagen».
        casi=Image.new('RGB',(3840,1080)); ImageDraw.Draw(casi).rectangle((0,1072,5,1079),fill=(0,8,0))
        self.negro=codificar(casi); assert any(self.negro[1])
        self.g=Gafas()
        self.pan=Pantalla()
        self.b=Bridge(); self.k=Sink(self.b)
        self.nuevas(); self.vista='l'; im=self.im2d('l')
        self.pan.encender(self._modo2d(),im); self.crc=crc2d(im)
        time.sleep(.5)

    def _modo2d(self):
        for m in self.pan.sondear():
            if (m.timing[0],m.timing[5])==(1920,1080) and abs(m.clock*1000/(m.timing[3]*m.timing[8])-60)<1:
                return m
        return None

    def estable(self,crc,n,plazo):
        t=time.monotonic(); seg=0; v=None
        while time.monotonic()-t<plazo:
            try:
                for _,v in self.k.crc(2,.03):
                    seg=seg+1 if v==crc else 0
            except OSError as err:      # enlace todavía entrenando
                v=str(err); seg=0
            if seg>=n:
                return
        raise RuntimeError(f'La imagen no llega bien: esperado {crc}, último {v}')

    def _esperar_edid(self,cual,plazo):
        t=time.monotonic()
        while time.monotonic()-t<plazo:
            self.pan.sondear()
            if kms.connected() and dtd() and (dtd()==cual if len(cual)==3 else dtd()[:2]==cual):
                return True
            time.sleep(.05)
        return False

    def a_sbs(self,img):
        import struct
        from puente import PPS,RX,configure
        pasos={}; t0=time.monotonic()
        def marca(n): pasos[n]=round(time.monotonic()-t0,2)
        self.pan.voltear(NEGRO_2D)
        if not self.m50:
            pasos['ordenes']=self.cambiar(50,(3840,1080,271200)); self.m50=True
            marca('edid')
        m=timing(1280,1080,1468,1130); m.timing[1:3]=1339,1369; m.timing[6:8]=1089,1094
        self.pan.encender(m,Image.new('RGB',(1280,1080)))
        bien=0
        for _ in range(150):
            try:
                h=struct.unpack('<HHHHH',self.b.read(PPS,0x19,10)); ok=h==(1468,1280,59,30,99) and self.b.read(RX,0x28)==b'\x20'
            except OSError:
                ok=False
            bien=bien+1 if ok else 0
            if bien>=5:
                break
            time.sleep(.02)
        else:
            raise RuntimeError(f'Puente sin señal estable {h}')
        marca('señal')
        s=self.b.snapshot()
        if s!=self.b.snapshot():
            raise RuntimeError('Puente inestable')
        self.s=s
        for intento in range(1,5):
            self.sbs=True
            configure(self.b,s,self.pps,3,antes=lambda:self.pan.voltear(self.negro[0]),k=0x3d)
            self.b.write(RX,0x28,0x20)
            try:
                self.estable(self.negro[1],2,6)
                marca('dsc')
                self.pan.voltear(img[0]); self.crc=img[1]
                self.estable(img[1],2,2); marca('comprobada')
                break
            except RuntimeError as err:
                print('Sin señal DSC, se repite:',err,flush=True)
                self.soltar_sbs()
        else:
            raise RuntimeError('El menú no llega a las gafas')
        pasos['intentos']=intento
        return pasos

    def cambiar(self,code,edid,plazo=14):
        """Tras un cambio las gafas rechazan órdenes (-3) unos segundos: repetir hasta que la acepten."""
        t=time.monotonic(); n=0
        while time.monotonic()-t<plazo:
            rc=self.g.modo(code)[1]; n+=1
            if self._esperar_edid(edid,4.5 if rc==0 else .25):
                return n
        raise RuntimeError(f'Las gafas no pasan a {code}, EDID {dtd()}')

    def directo(self,im):
        """1080p60 corriente con las gafas todavía en Full SBS. Sin órdenes USB."""
        pasos={}; t0=time.monotonic()
        def marca(n): pasos[n]=round(time.monotonic()-t0,2)
        self.soltar_sbs(); marca('puente')
        self.pan.encender(timing2d(),im); self.crc=crc2d(im)
        marca('imagen')
        self.estable(self.crc,2,5); marca('comprobada')
        return pasos

    def soltar_sbs(self):
        from puente import mute,restore
        for i in range(4):
            try:
                # Ceros y no negro comprimido: sin descompresor, el DSC se vería como ruido.
                mute(self.b); self.pan.voltear(Image.new('RGB',(1280,1080))); restore(self.b,self.s)
                self.sbs=False
                return
            except Exception as err:
                print('Reintento al restaurar el puente:',err,flush=True); time.sleep(.2)
        raise RuntimeError('Revisar recuperación del puente')

    def nuevas(self):
        """Las mismas líneas en 2D y en 3D, para comparar."""
        LINEAS.clear(); self.lin=f'azar{time.monotonic_ns()}'; LINEAS[self.lin]=lineas()

    def im2d(self,o):
        return LINEAS[self.lin] if o=='l' else cal.source('espera','i',1080)

    def orden(self,o):
        u=usb(); t=time.monotonic(); cambio=None
        if o in 'nl':
            im=self.im2d(o)
            if self.sbs:
                cambio=self.directo(im)
            else:
                self.pan.voltear(im); self.crc=crc2d(im); self.estable(self.crc,2,2)
        else:
            img=codificar(por_ojo(self.lin if o=='s' else 'espera',self.estado,o if o in 'id' else None))
            if self.sbs:
                self.pan.voltear(img[0]); self.crc=img[1]; self.estable(self.crc,2,2)
            else:
                cambio=self.a_sbs(img)
        self.vista=o
        r={'vista':o,'perfil':self.perfil,'cambio_de_modo':cambio,'usb_reiniciado':usb()!=u,'total':round(time.monotonic()-t,2)}
        with open(AQUI/'cambios.jsonl','a') as f:
            f.write(json.dumps({'t':time.time(),**r})+'\n')
        quien='' if o in 'nl' else f" · perfil: {self.perfil or 'ninguno'}"
        print(f"► {VISTAS[o]}{quien}"+(f"   ({cambio['comprobada']} s en negro)" if cambio else '')+
              ('   ¡LAS GAFAS SE REINICIARON!' if r['usb_reiniciado'] else ''),flush=True)

    def elegir(self,n):
        todos=perfiles(); nombres=list(todos)
        if n>len(nombres):
            return print('No hay perfil',n,flush=True)
        self.perfil=nombres[n-1] if n else None; self.estado=todos.get(self.perfil)
        if self.sbs:
            self.orden(self.vista)
        else:
            print(f"Perfil: {self.perfil or 'ninguno'}. Se aplica en 3D: pulsa m o s.",flush=True)

    def vigilar(self):
        """En Full SBS una señal mala es ruido: se silencia."""
        if self.sbs:
            from puente import mute
            v=[x for _,x in self.k.crc(2,.04)]
            if any(x!=self.crc for x in v):
                v=[x for _,x in self.k.crc(3,.04)]
                if any(x!=self.crc for x in v):
                    mute(self.b)
                    raise RuntimeError(f'La imagen dejó de coincidir {v}. Silenciada.')

    def cerrar(self):
        for s in (signal.SIGTERM,signal.SIGHUP,signal.SIGINT):
            signal.signal(s,signal.SIG_IGN)
        try:
            if self.sbs:
                self.soltar_sbs()
        finally:
            if self.g:
                self.g.cerrar()
            if self.pan:
                self.pan.cerrar()
            from medir import volver
            os.chdir(AQUI/'base'); volver()

def comprobar():
    """Codificador, menú y CRC frente a la imagen validada con las gafas. Sin vídeo ni USB."""
    v=Path.home()/'anda-dsc-native/run.claude'
    img,crc=codificar(Image.open(v/'o.ppm').convert('RGB'))
    assert img.tobytes()==(v/'ojos.dsc').read_bytes()[132:] and list(crc)==json.loads((v/'ojos.json').read_text())['crc']
    assert c.string_at(c.addressof(c.c_char.in_dll(lib,'dscr_pps')),128)==(v/'ojos.dsc').read_bytes()[4:132]
    print('Codificador igual al validado, CRC',crc)
    LINEAS['x']=lineas()
    for n,e in (('sin perfil',None),*perfiles().items()):
        for patron in ('espera','x'):
            t=time.monotonic(); r=codificar(por_ojo(patron,e)); print(n,patron,r[1],f'{(time.monotonic()-t)*1e3:.0f} ms')
    print('USB',usb(),'EDID',dtd())

def main():
    p=argparse.ArgumentParser()
    p.add_argument('perfil',nargs='?')
    p.add_argument('--comprobar',action='store_true')
    p.add_argument('--banco-sin-usuario',action='store_true')
    a=p.parse_args()
    os.chdir(AQUI)
    if a.comprobar:
        return comprobar()
    if not a.banco_sin_usuario:
        p.error('Cambia la salida de vídeo. Gafas en la mesa y --banco-sin-usuario.')
    if a.perfil and a.perfil not in perfiles():
        sys.exit('No existe ese perfil. Hay: '+', '.join(perfiles()))
    lock=open('.lock','w')
    try:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:
        sys.exit('Las gafas están ocupadas: cierra el calibrador o la otra prueba.')
    os.chdir(AQUI/'base')
    from recuperar import verificado
    if not kms.connected():
        sys.exit('No detecto las gafas. Revisa el cable.')
    if subprocess.call(['pgrep','-x','anda_ar_linux'],stdout=subprocess.DEVNULL)==0:
        sys.exit('ANDA está en marcha. Detenla desde la app y vuelve a probar.')
    try:
        os.close(kms.master())
    except RuntimeError:
        sys.exit('Otro programa está usando las gafas (¿el calibrador?). Ciérralo primero.')
    if not verificado():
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
    t=Prueba.__new__(Prueba); t.perfil=a.perfil; t.estado=perfiles().get(a.perfil); t.sbs=False; t.g=t.pan=None
    try:
        t.__init__()
        def ayuda():
            print(AYUDA.format(perfiles='   '.join(['0 ninguno']+[f'{i} {n}' for i,n in enumerate(perfiles(),1)])),flush=True)
            print('Perfil ahora:',t.perfil or 'ninguno',flush=True)
        ayuda()
        if antes:
            tty.setcbreak(0)
        while True:
            if not select.select([0],[],[],1)[0]:
                t.vigilar()
                continue
            k=os.read(0,1).decode(errors='replace').lower()
            if k in ('','q','\x04'):
                break
            if k in VISTAS:
                t.orden(k)
            elif k in '0123456789':
                t.elegir(int(k))
            elif k=='x':
                t.nuevas(); t.orden(t.vista if t.vista in 'ls' else 's' if t.sbs else 'l')
            elif k.strip():
                ayuda()
    except KeyboardInterrupt:
        pass
    finally:
        # Si se cerró la ventana, escribir falla: que no impida devolver las gafas a 2D.
        try:
            if antes:
                termios.tcsetattr(0,termios.TCSADRAIN,antes)
            print('Saliendo, espera...',flush=True)
        except (OSError,termios.error):
            sys.stdout=sys.stderr=open(AQUI/'cierre.log','w')
        t.cerrar()
        print('Listo. Gafas como estaban.',flush=True)

if __name__=='__main__':
    main()

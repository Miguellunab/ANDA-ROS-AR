"""Calibrador por ojo en las gafas, con el teclado y por SSH. Un perfil por persona.

  ./calibrar                 calibrar (empieza con el último perfil usado)
  ./calibrar NOMBRE          calibrar empezando con ese perfil
  ./calibrar --lista         perfiles guardados
  ./calibrar --comprobar     autoprueba sin tocar el vídeo

Los perfiles quedan en ~/anda-perfiles/NOMBRE.json, con el formato de calibrar.py. `activo` guarda el nombre del último.
"""
import argparse,ctypes as c,fcntl,json,os,random,re,select,signal,subprocess,sys,termios,time,tty
from copy import deepcopy
from pathlib import Path
from PIL import Image
import cambio                       # añade base/ a la ruta de módulos
import calibrar as cal
import kms

AQUI=Path(__file__).resolve().parent
PERFILES=Path.home()/'anda-perfiles'
lib=cambio.lib
PASOS=[dict(px=1,escala=.005,giro=.1),dict(px=5,escala=.02,giro=.5),dict(px=20,escala=.05,giro=2)]
NOMBRES={'i':'IZQUIERDO','d':'DERECHO','ambos':'LOS DOS'}
FIGURAS={
 'fusion':"""CRUZ PARTIDA: el ojo izquierdo ve la raya acostada — y el derecho la raya parada |
   Pregunta: «¿hacia dónde hay que mover la raya parada para que quede en el centro de la acostada?»
   Pulsa esa flecha hasta que vea UNA cruz + dentro de UN solo círculo. Si la raya se ve inclinada, gírala con , o .
   Después pulsa m para que lea el menú.""",
 'espera':"""MENÚ DE ANDA. Pregunta: «¿lees todo, sin letras dobles?»
   Si sí: pulsa g y guarda. Si aún se ve doble: muévelo con las flechas aquí mismo, o pulsa m para volver a la cruz.""",
 'lineas':"""LÍNEAS de caminar. Pregunta: «¿cuántas líneas ves?» Deben ser 3.""",
 'cruz':"""CRUZ IGUAL en los dos ojos. Debe verse una sola, sin sombra ni doble.""",
 'id':"""LETRAS: I en el ojo izquierdo, D en el derecho. Sirve para saber qué ojo está viendo."""}
TECLAS='''  MOVER       flechas   (o letras: j izquierda, l derecha, o arriba, k abajo)
  GIRAR       ,  .          TAMAÑO  +  -          PASO  1 fino  2 medio  3 grande
  m           ver el menú de ANDA / volver a la cruz        f  otras figuras
  i  d  b     qué ojo mueves: izquierdo, derecho, los dos
  v           qué ojos ven imagen: los dos, sólo izquierdo, sólo derecho
  u  deshacer    0  poner a cero el ojo elegido
  g  guardar     c  cargar perfil     q  salir'''
TOKEN=re.compile(r'\x1b[\[O][0-9;]*([ABCD])|\x1b[\[O][0-9;]*[~A-Za-z]|\x1b|(.)',re.S)
FLECHA=dict(A=('y',-1),B=('y',1),C=('x',1),D=('x',-1))

LETRAS=dict(j='D',l='C',o='A',k='B')


def limpio(nombre):
    nombre=re.sub(r'\s+','_',nombre.strip())
    if not re.fullmatch(r'\w[\w-]{0,39}',nombre) or nombre=='activo':
        raise ValueError('Usa letras, números o guiones (máximo 40)')
    return nombre

def lista():
    return sorted(p.stem for p in PERFILES.glob('*.json'))

def activar(nombre):
    t=PERFILES/'activo.tmp'; t.write_text(nombre+'\n'); t.replace(PERFILES/'activo')

def guardar(nombre,estado):
    nombre=limpio(nombre); cal.validate(estado)
    PERFILES.mkdir(exist_ok=True,mode=0o700)
    t=PERFILES/(nombre+'.tmp')
    with t.open('w') as f:
        json.dump(dict(version=1,height=1080,state=estado),f,indent=2); f.flush(); os.fsync(f.fileno())
    t.replace(PERFILES/(nombre+'.json')); activar(nombre)
    return nombre

def cargar(nombre):
    nombre=limpio(nombre)
    d=json.loads((PERFILES/(nombre+'.json')).read_text())
    if not isinstance(d,dict) or d.get('version')!=1 or d.get('height')!=1080:
        raise ValueError('Perfil de otra versión o resolución')
    return nombre,cal.validate(d.get('state'))


class Control:
    """Estado y teclas. No sabe nada de las gafas, así se prueba sin ellas."""
    def __init__(self,nombre=None,estado=None):
        self.e=estado or {**cal.default(),'patron':'fusion'}
        self.nombre=nombre; self.guardado=deepcopy(self.e) if nombre else None
        self.ojo='d'; self.paso=1; self.antes=[]; self.aviso=''; self.pide=None; self.texto=''; self.fin=False

    def pendiente(self):
        """Cambios de calibración sin guardar. La figura no cuenta."""
        q=lambda s:{k:s[k] for k in ('i','d','ojo')}
        return q(self.e)!=q(self.guardado or cal.default())

    def probar(self,e):
        try:
            cal.validate(e)
        except ValueError as err:
            self.aviso=f'Tope: {err}'; return
        if e!=self.e:
            self.antes=self.antes[-199:]+[self.e]; self.e=e

    def sumar(self,campo,v):
        e=deepcopy(self.e)
        for o in (cal.EYES if self.ojo=='ambos' else (self.ojo,)):
            e[o][campo]=round(e[o][campo]+v,4)
        self.probar(e)

    def tecla(self,flecha,k):
        if self.pide:
            return self.escribir(k)
        self.aviso=''; p=PASOS[self.paso]; e=deepcopy(self.e)
        if flecha:
            campo,s=FLECHA[flecha]; return self.sumar(campo,s*p['px'])
        k=(k or '').lower()
        if k in LETRAS:
            return self.tecla(LETRAS[k],None)
        if k in ('+','=','-','_'):
            self.sumar('escala',p['escala']*(1 if k in '+=' else -1))
        elif k in (',','.'):
            self.sumar('giro',p['giro']*(1 if k=='.' else -1))
        elif k in ('i','d','b'):
            self.ojo='ambos' if k=='b' else k
        elif k in ('1','2','3'):
            self.paso=int(k)-1
        elif k=='v':
            orden=('ambos','i','d'); e['ojo']=orden[(orden.index(e['ojo'])+1)%3]; self.probar(e)
        elif k=='f':
            f=list(FIGURAS); e['patron']=f[(f.index(e['patron'])+1)%len(f)] if e['patron'] in f else f[0]; self.e=e
        elif k=='m':
            e['patron']='fusion' if e['patron']=='espera' else 'espera'; self.e=e
        elif k=='u':
            if self.antes:
                self.e={**self.antes.pop(),'patron':self.e['patron']}
        elif k=='0':
            for o in (cal.EYES if self.ojo=='ambos' else (self.ojo,)):
                e[o]=cal.default()[o]
            self.probar(e)
        elif k=='g':
            self.pide='guardar'; self.texto=''
        elif k=='c':
            if lista():
                self.pide='cargar'; self.texto=''
            else:
                self.aviso='Todavía no hay perfiles guardados'
        elif k in ('q','\x03','\x04'):
            if self.pendiente() and k=='q':
                self.pide='salir'; self.texto=''
            else:
                self.fin=True

    def escribir(self,k):
        if k is None or k=='\x03':
            self.pide=None; self.aviso='Cancelado'
        elif self.pide=='salir':
            self.pide=None
            if k.lower()=='s':
                self.fin=True
            elif k.lower()=='g':
                self.pide='guardar'; self.texto=''
        elif k in ('\r','\n'):
            que,t=self.pide,self.texto.strip(); self.pide=None
            try:
                if que=='guardar':
                    if t or self.nombre:
                        self.nombre=guardar(t or self.nombre,self.e); self.guardado=deepcopy(self.e)
                        self.aviso=f'Guardado: {self.nombre}'
                    else:
                        self.aviso='Falta el nombre'
                elif t:
                    l=lista()
                    if t not in l and t.isdigit() and 1<=int(t)<=len(l):
                        t=l[int(t)-1]
                    n,e=cargar(t); activar(n)
                    self.antes.append(self.e); self.e=e; self.nombre=n; self.guardado=deepcopy(e)
                    self.aviso=f'Cargado: {n}'
            except (ValueError,OSError) as err:
                self.aviso='No hay ningún perfil con ese nombre' if isinstance(err,FileNotFoundError) else str(err)
        elif k in ('\x7f','\x08'):
            self.texto=self.texto[:-1]
        elif k.isprintable():
            self.texto+=k

    def pantalla(self):
        e=self.e; p=PASOS[self.paso]
        def fila(o):
            v=e[o]; m='►' if self.ojo in (o,'ambos') else ' '
            ve='' if e['ojo'] in ('ambos',o) else '   (apagado)'
            return f" {m} {NOMBRES[o]:<10} horizontal {abs(v['x']):4.0f} {'→' if v['x']>0 else '←' if v['x']<0 else ' '}   vertical {abs(v['y']):4.0f} {'↓' if v['y']>0 else '↑' if v['y']<0 else ' '}   tamaño {v['escala']*100:6.1f} %   giro {v['giro']:+5.1f}°{ve}"
        l=['CALIBRADOR ANDA POR OJO',
           f"Perfil: {self.nombre or '(sin nombre)'}{'   * cambios sin guardar' if self.pendiente() else ''}",'',
           fila('i'),fila('d'),'',
           f"Mueves el ojo: {NOMBRES[self.ojo]}    Ven imagen: {NOMBRES[e['ojo']]}    Paso: {p['px']} px, {p['escala']*100:g} %, {p['giro']:g}°",
FIGURAS.get(e['patron'],e['patron']),'',TECLAS,'']
        if self.pide=='guardar':
            l.append(f"Nombre del perfil{f' [{self.nombre}]' if self.nombre else ''}, Enter guarda, Ctrl+C cancela: {self.texto}_")
        elif self.pide=='cargar':
            l+=['Perfiles: '+'   '.join(f'{i}) {n}' for i,n in enumerate(lista(),1)),
                f'Número o nombre, Enter carga, Ctrl+C cancela: {self.texto}_']
        elif self.pide=='salir':
            l.append('Hay cambios sin guardar.  g guardar   s salir sin guardar   otra tecla seguir')
        else:
            l.append(self.aviso)
        return '\x1b[H'+'\n'.join(x+'\x1b[K' for x in '\n'.join(l).split('\n'))+'\x1b[J'


def teclas(b):
    """Separa lo leído en pulsaciones. Devuelve también un final incompleto."""
    s=b.decode('utf-8','ignore'); resto=b''
    m=re.search(r'\x1b(?:[\[O][0-9;]*)?$',s)
    if m:
        resto=m[0].encode(); s=s[:m.start()]
    return [(m[1],m[2]) for m in TOKEN.finditer(s) if m[1] or m[2]],resto


class Salida(cambio.Prueba):
    """Full SBS en las gafas. El paso de modo, la vigilancia por CRC y el cierre son los de cambio.py."""
    sensor=None
    def __init__(self):
        from puente import Bridge
        from sink import Sink
        self.pps=c.string_at(c.addressof(c.c_char.in_dll(lib,'dscr_pps')),128)
        # Marca casi invisible: el CRC del negro puro es 0, igual que el de «sin imagen».
        casi=Image.new('RGB',(3840,1080)); casi.paste((0,8,0),(0,1072,6,1080))
        self.negro=cambio.codificar(casi)
        self.m50=cambio.dtd()==(3840,1080,271200)      # ya estaban en modo por ojo: no hace falta ninguna orden USB
        if not self.m50 or self.sensor:
            self.g=(self.sensor or cambio.Gafas)()
        self.pan=cambio.Pantalla()
        self.b=Bridge(); self.k=Sink(self.b); self.t=0
        m=cambio.timing(1920,1080,2000,1130); m.timing[1:3]=1952,1957; m.timing[6:8]=1089,1094
        self.pan.encender(m if self.m50 else self._modo2d(),cambio.NEGRO_2D)
        time.sleep(.3)

    def empezar(self,e):
        img=componer(e)
        crc=suma(); return self.a_sbs((Image.frombytes('RGB',(1280,1080),c.string_at(lib.cal_datos(),3840*1080)),crc))

    def mostrar(self,e):
        componer(e)
        time.sleep(max(0,self.t+.036-time.monotonic()))    # el búfer oculto ya dejó de verse
        self.pan.n^=1
        m,pitch,fb=self.pan.b[1280][self.pan.n]
        lib.cal_fb((c.c_char*len(m)).from_buffer(m),pitch)
        for _ in range(40):
            if not kms.drm.drmModePageFlip(self.pan.fd,self.pan.crtc,fb,0,None):
                break
            time.sleep(.004)
        else:
            raise OSError(c.get_errno(),'Sin cambio de página')
        self.t=time.monotonic(); self.crc=None

    def vigilar(self):
        if self.crc is None:
            self.crc=suma(); time.sleep(.04)
        super().vigilar()


class Aguanta:
    """Si se cierra la ventana al salir, escribir falla: que no impida devolver las gafas a 2D."""
    def __init__(self,f): self.f=f
    def write(self,t):
        try:
            self.f.write(t); self.f.flush()
        except (OSError,ValueError):
            pass
        return len(t)
    def flush(self): pass


lib.cal_datos.restype=c.c_void_p
def componer(e):
    return lib.cal_cuadro(cal.render(e,1080).tobytes('raw','BGRX'))

def suma():
    r=(c.c_uint16*3)(); lib.cal_crc(r); return tuple(r)


def bucle(control,salida):
    """Agrupa las pulsaciones acumuladas en un solo fotograma: mantener una flecha no deja cola."""
    sys.stdout.write('\x1b[2J'+control.pantalla()); sys.stdout.flush()
    resto=b''; visto=time.monotonic()
    while not control.fin:
        if not select.select([0],[],[],.5)[0]:
            if resto:
                resto=b''
            if time.monotonic()-visto>1:
                salida.vigilar(); visto=time.monotonic()
            continue
        b=os.read(0,256)
        if not b:
            return
        antes=control.e
        l,resto=teclas(resto+b)
        for t in l:
            control.tecla(*t)
            if control.fin:
                return
        if control.e!=antes:
            salida.mostrar(control.e)
        sys.stdout.write(control.pantalla()); sys.stdout.flush()


def comprobar():
    """Codifica estados al azar por el camino rápido y los compara con el codificador completo."""
    random.seed(7); t=[]
    for n in range(40):
        e=cal.default(); e['patron']=list(FIGURAS)[n%5]; e['ojo']=('ambos','i','d')[n%3]
        for o in cal.EYES:
            e[o]=dict(x=random.randint(-400,400),y=random.randint(-250,250),escala=random.uniform(.5,1.5),giro=random.uniform(-20,20))
        componer(e)
        img,crc=cambio.codificar(cal.render(e,1080))
        fb=c.create_string_buffer(1280*4*1080); lib.cal_fb(fb,5120)
        assert Image.frombytes('RGB',(1280,1080),fb.raw,'raw','BGRX',5120).tobytes()==img.tobytes() and suma()==crc,e
    for f in FIGURAS:
        e={**cal.default(),'patron':f}; componer(e); d=[]
        for i in range(12):
            e['d']['x']+=5; a=time.monotonic(); im=cal.render(e,1080); b=time.monotonic(); raw=im.tobytes('raw','BGRX')
            x=time.monotonic(); k=lib.cal_cuadro(raw); y=time.monotonic(); lib.cal_fb(fb,5120); z=time.monotonic()
            d.append((b-a,x-b,y-x,z-y,z-a))
        print(f'{f:8} {k:3} cortes  ms dibujar/convertir/codificar/copiar/total',*(round(sorted(v)[6]*1e3,1) for v in zip(*d)))
    print('40 estados al azar: iguales al codificador completo')

def main(asistente=None):
    p=argparse.ArgumentParser(description=asistente.__doc__ if asistente else __doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('perfil',nargs='?'); p.add_argument('--lista',action='store_true'); p.add_argument('--comprobar',action='store_true')
    if asistente:
        asistente.opciones(p)
    a=p.parse_args(); os.chdir(AQUI)
    if a.comprobar:
        return comprobar()
    if a.lista:
        for n in lista():
            print(n)
        return
    if not sys.stdin.isatty():
        sys.exit('Hace falta un terminal: usa ssh -t')
    nombre=a.perfil
    if not asistente and not nombre and (PERFILES/'activo').exists():
        nombre=(PERFILES/'activo').read_text().strip()
    try:
        control=Control(*cargar(nombre)) if nombre else Control()
    except (ValueError,OSError):
        if a.perfil:
            sys.exit(f'No se puede abrir el perfil {a.perfil}. Hay: '+(', '.join(lista()) or 'ninguno'))
        control=Control()
    if asistente:
        asistente.preparar(a,control)
    cerrojos=[]
    for f in {AQUI/'.lock',Path.home()/'anda-calibrador/.lock',Path.home()/'anda-menu-prueba/.lock'}:   # la otra prueba usa las mismas gafas
        if f.parent.exists():
            cerrojos.append(f.open('w'))
            try:
                fcntl.flock(cerrojos[-1],fcntl.LOCK_EX|fcntl.LOCK_NB)
            except BlockingIOError:
                sys.exit('Las gafas están ocupadas por otra prueba de ANDA')
    os.chdir(AQUI/'base')
    from recuperar import verificado
    if not kms.connected():
        sys.exit('No detecto las gafas. Revisa el cable.')
    if subprocess.call(['pgrep','-x','anda_ar_linux'],stdout=subprocess.DEVNULL)==0:
        sys.exit('ANDA está en marcha. Detenla desde la app y vuelve a probar.')
    try:
        os.close(kms.master())
    except (RuntimeError,OSError):
        sys.exit('Otro programa está usando las gafas (¿la prueba del menú?). Ciérralo primero.')
    input('Quítate las gafas mientras cambia la imagen (unos segundos). Pulsa Enter para empezar.')
    if cambio.dtd()!=(3840,1080,271200) and not verificado():
        print('Las gafas no están a 60 Hz. Las preparo, tarda hasta medio minuto...',flush=True)
        from medir import volver
        os.chdir(AQUI/'base')
        try:
            volver()
        except RuntimeError:
            sys.exit('No lo conseguí. Desconecta y conecta las gafas, y vuelve a probar.')
    os.chdir(AQUI)
    for s in (signal.SIGTERM,signal.SIGHUP):
        signal.signal(s,lambda *_:sys.exit(1))
    tc=termios.tcgetattr(0); t=Salida.__new__(Salida); t.sbs=False; t.g=t.pan=None; t.crc=None; error=None
    try:
        t.__init__()
        t.empezar(control.e)
        print('Mantén las gafas fuera de los oídos durante la prueba de sonido.' if asistente else 'Listo, ya te las puedes poner.',flush=True)
        tty.setraw(0,termios.TCSADRAIN); a2=termios.tcgetattr(0); a2[1]|=termios.OPOST; termios.tcsetattr(0,termios.TCSADRAIN,a2)
        if asistente:
            asistente.ejecutar(a,control,t)
        else:
            bucle(control,t)
    except KeyboardInterrupt:
        pass
    except (RuntimeError,OSError) as err:
        error=err
    finally:
        sys.stdout=Aguanta(sys.stdout)
        try:
            termios.tcsetattr(0,termios.TCSADRAIN,tc)
        except termios.error:       # se cortó el SSH
            pass
        if error:
            print('\nSe detuvo:',error)
        print('\nQuítate las gafas: volviendo a la imagen normal, puede tardar más de un minuto. No cierres la ventana.',flush=True)
        t.cerrar()
        print('Listo.',flush=True)
    if error:
        sys.exit(1)

if __name__=='__main__':
    main()

#!/usr/bin/env python3
"""Calibración sentada de ANDA. Cada mitad se transforma y recorta por separado."""
import argparse
import io
import struct
from copy import deepcopy
from functools import lru_cache
import fcntl
import json
import math
import os
from pathlib import Path
import re
import select
import signal
import subprocess
import sys
import time

from PIL import Image, ImageDraw, ImageFont
import kms

ROOT = Path(__file__).resolve().parent
PROFILES = ROOT/'perfiles'
LIMITS = dict(x=(-400,400), y=(-250,250), escala=(.5,1.5), giro=(-20,20))
EYES = ('i','d')
PATTERNS = ('cruz','id','fusion','menu','espera','lineas','negro')
MODES = {0x31:1080,0x33:1080,0x34:1080,0x41:1200,0x43:1200,0x44:1200}
HELP = """ver | ojo i/d/ambos | patron cruz/id/fusion/menu/espera/negro
set i x -8 y 2 escala 0.98 giro -0.5 | sumar d x 1 | sumar i y -1
reset [i/d] | guardar nombre | cargar nombre | lista | ayuda | salir
X positivo derecha, Y positivo abajo (px), giro horario en grados. Solo sentado."""


def default():
    return dict(i=dict(x=0,y=0,escala=1,giro=0),d=dict(x=0,y=0,escala=1,giro=0),
                ojo='ambos',patron='id')


def validate(s):
    if not isinstance(s,dict) or s.keys()!=default().keys() or s['ojo'] not in (*EYES,'ambos') or s['patron'] not in PATTERNS:
        raise ValueError('Estado inválido')
    for eye in EYES:
        values = s[eye]
        if not isinstance(values,dict) or values.keys()!=LIMITS.keys():
            raise ValueError('Parámetros inválidos')
        for k,(lo,hi) in LIMITS.items():
            if type(values[k]) not in (float,int) or not lo <= values[k] <= hi:
                raise ValueError(f'{k} fuera de [{lo},{hi}]')
    return s


def command(state, line, height):
    s = deepcopy(state)
    args = line.split()
    if not args:
        return s
    op,*a = args
    if op in ('set','sumar') and len(a)>=3 and len(a)%2 and a[0] in EYES:
        v = s[a[0]]
        for key,num in zip(a[1::2],a[2::2]):
            if key not in LIMITS:
                raise ValueError(key)
            v[key] = float(num) + (v[key] if op=='sumar' else 0)
    elif op in ('ojo','patron') and len(a)==1:
        s[op] = a[0]
    elif op=='reset' and not a:
        s = default()
    elif op=='reset' and len(a)==1 and a[0] in EYES:
        s[a[0]] = default()[a[0]]
    elif op in ('guardar','cargar') and len(a)==1 and re.fullmatch('[a-zA-Z0-9_-]{1,64}',a[0]):
        path = PROFILES/(a[0]+'.json')
        if op=='guardar':
            PROFILES.mkdir(exist_ok=True,mode=0o700)
            tmp = path.with_suffix('.tmp')
            tmp.write_text(json.dumps(dict(version=1,height=height,state=s),indent=2))
            tmp.replace(path)
            print('Guardado',path)
        else:
            data = json.loads(path.read_text())
            if not isinstance(data,dict) or data.get('version')!=1 or data.get('height')!=height:
                raise ValueError('Versión o resolución incompatible')
            s = data.get('state')
    elif op=='lista':
        print(' '.join(sorted(p.stem for p in PROFILES.glob('*.json'))))
    elif op=='ayuda':
        print(HELP)
    elif op!='ver':
        raise ValueError('Comando inválido. Escribe ayuda')
    return validate(s)


@lru_cache(maxsize=6)
def source(pattern,eye,h):
    if pattern=='espera':
        sys.path.insert(0,str(Path.home()/'anda-servicio'))
        import pantalla
        return pantalla.dibujar('espera',1920,h)
    im = Image.new('RGB',(1920,h))
    d = ImageDraw.Draw(im)
    x,y = 960,h//2
    green = '#46ff8c'
    def label(dy,text,size,color='white'):
        font = ImageFont.truetype('DejaVuSans-Bold.ttf',size)
        d.text((x,y+dy),text,font=font,anchor='mm',fill=color)
    if isinstance(pattern,tuple):
        texto,tamano=pattern
        label(0,texto,tamano)
    elif pattern=='menu':
        label(-160,'ANDA',76,green)
        for i,t in enumerate(['Calibración','Perfiles','Volver']):
            dy = i*85-40
            if not i:
                d.rounded_rectangle((x-235,y+dy-35,x+235,y+dy+35),18,outline=green,width=3)
            label(dy,t,36)
    elif pattern=='lineas':
        for dy,half,g in ((-60,230,7),(90,330,11),(290,460,17)):
            d.rectangle((x-half,y+dy-g,x+half,y+dy+g),fill='#00ff46')
    elif pattern=='id':
        label(0,'I' if eye=='i' else 'D',105,green)
        label(105,'IZQUIERDO' if eye=='i' else 'DERECHO',32)
    elif pattern in ('cruz','fusion'):
        d.ellipse((x-80,y-80,x+80,y+80),outline=green,width=3)
        if pattern=='cruz' or eye=='i':
            d.line((x-58,y,x+58,y),'white',3)
        if pattern=='cruz' or eye=='d':
            d.line((x,y-58,x,y+58),'white',3)
        for a in (-420,420):
            for b in (-235,235):
                d.ellipse((x+a-10,y+b-10,x+a+10,y+b+10),outline='white',width=3)
    return im


@lru_cache(maxsize=8)
def tile(pattern,eye,h,scale,deg,dx,dy):
    im = source(pattern,eye,h)
    box = im.getbbox()
    if not box:
        return None
    if (scale,deg,dx,dy)==(1,0,0,0):
        return im.crop(box),box[0],box[1]
    angle = math.radians(deg)
    a,b = math.cos(angle),math.sin(angle)
    corners = [(x-960,y-h/2) for x in box[::2] for y in box[1::2]]
    xs = [960+dx+scale*(a*x-b*y) for x,y in corners]
    ys = [h/2+dy+scale*(b*x+a*y) for x,y in corners]
    left,top = math.floor(min(xs))-2, math.floor(min(ys))-2
    size = (math.ceil(max(xs))-left+2,math.ceil(max(ys))-top+2)
    x,y = 960+dx-left,h/2+dy-top
    a,b = a/scale,b/scale
    matrix = (a,b,960-a*x-b*y,-b,a,h/2+b*x-a*y)
    return im.transform(size,Image.Transform.AFFINE,matrix,Image.Resampling.BILINEAR),left,top


def render(s,h):
    result = Image.new('RGB',(3840,h))
    for index,eye in enumerate(EYES):
        if s['ojo'] not in ('ambos',eye):
            continue
        v = s[eye]
        x,y = math.floor(v['x']),math.floor(v['y'])
        part = tile(s['patron'],eye,h,v['escala'],v['giro'],v['x']-x,v['y']-y)
        if part:
            im,left,top = part
            x,y = x+left,y+top
            box = (max(0,-x),max(0,-y),min(im.width,1920-x),min(im.height,h-y))
            if box[0]<box[2] and box[1]<box[3]:
                result.paste(im.crop(box),(1920*index+x+box[0],y+box[1]))
    return result


def sdk(target):
    # Algunos arranques de Carina revierten a 0x31. Enviar siempre la orden.
    proc = subprocess.run([str(ROOT/'modo'),str(target)],cwd=ROOT,
                          stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=16)
    (ROOT/'ultimo-sdk.log').write_bytes(proc.stdout)
    if proc.returncode:
        raise RuntimeError('Falló Carina. Consulta ~/anda-sbs/ultimo-sdk.log')
    print(f'Carina aceptó 0x{target:02x}',flush=True)


def dtd():
    edid = (kms.DP/'edid').read_bytes()
    if len(edid)<128 or b'VITURE' not in edid or sum(edid[:128])%256:
        return None
    b = edid[54:72]
    return (b[2]+((b[4] & 240)<<4), b[5]+((b[7] & 240)<<4),
            int.from_bytes(b[:2],'little')*10)


def restore(target):
    for attempt in range(2):
        try:
            sdk(target)
            kms.wait_dp(1920,MODES[target])
            time.sleep(1)
            status = subprocess.check_output(['modetest','-M','msm','-p'],text=True)
            line = status.split('CRTCs:')[1].strip().splitlines()[1]
            if f'(1920x{MODES[target]})' in line:
                print('2D verificado',line)
                return
            raise RuntimeError('CRTC inesperado '+line)
        except (RuntimeError,subprocess.SubprocessError):
            if attempt:
                raise
            time.sleep(1)


class Remote:
    def __init__(self):
        self.pipe = sys.stdout.buffer
        sys.stdout = sys.stderr

    def show(self,image):
        buf = io.BytesIO()
        image.save(buf,format='PNG',compress_level=2)
        payload = buf.getvalue()
        self.pipe.write(struct.pack('>I',len(payload))+payload)
        self.pipe.flush()

    def verify(self):
        pass


def terminal(screen,h):
    state = default()
    print(HELP)
    while True:
        img = render(state,h)
        if screen:
            screen.show(img)
        else:
            img.save(ROOT/'preview.png')
        print(state)
        while True:
            print('anda> ',end='',flush=True)
            if sys.stdin.isatty() and screen:
                while not select.select([sys.stdin],[],[],1)[0]:
                    screen.verify()
            line = sys.stdin.readline()
            if not line or line.strip() in ('salir','2d','q'):
                return
            try:
                new = command(state,line,h)
            except (ValueError,OSError,OverflowError) as err:
                print(err)
                continue
            if new!=state:
                state = new
                break
            print(state)


def stop(*_):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('modo',choices=['full','preview','mac','2d','estado'])
    parser.add_argument('alto',type=int,choices=[1080,1200],default=1080,nargs='?')
    parser.add_argument('--diagnostico',action='store_true',help='Permite probar KMS directo aun si puede requerir reconexión')
    args = parser.parse_args()
    if args.modo=='full' and not args.diagnostico:
        parser.error('El UNO Q rechaza Full SBS. Usa mac.sh. Para repetir la prueba de hardware añade --diagnostico.')
    h = args.alto
    if args.modo=='estado':
        print('EDID (ancho, alto, kHz)',dtd(), 'KMS', (kms.DP/'modes').read_text().split())
        print(subprocess.check_output(['modetest','-M','msm','-p'],text=True).splitlines()[3:5])
        return
    lock = open(ROOT/'.lock','w')
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    if args.modo=='mac':
        if sys.stdout.isatty():
            raise RuntimeError('Ejecuta mac.sh desde el Mac')
        return terminal(Remote(),h)
    if args.modo=='preview':
        return terminal(None,h)
    if subprocess.run(['pgrep','-x','anda_ar_linux'],stdout=subprocess.DEVNULL).returncode==0:
        raise RuntimeError('Hay una sesión ANDA activa')
    os.close(kms.master())
    if args.modo=='2d':
        return restore(0x31 if h==1080 else 0x41)
    original = dtd()
    if not original or original[:2] not in ((1920,1080),(1920,1200)):
        raise RuntimeError('Conecta las VITURE en 2D o ejecuta ./calibrar.py 2d')
    target = 0x31 if original[1]==1080 else 0x41
    signals = (signal.SIGHUP,signal.SIGTERM,signal.SIGINT)
    for sig in signals:
        signal.signal(sig,stop)
    screen = None
    try:
        sdk(0x32 if h==1080 else 0x42)
        for _ in range(30):
            if dtd()==(3840,h,120*(h+50)*2):
                break
            time.sleep(.2)
        else:
            raise RuntimeError(f'EDID SBS no confirmado: {dtd()}')
        print('EDID SBS',dtd())
        kms.wait_dp(3840,h)
        screen = kms.Screen(h)
        terminal(screen,h)
    finally:
        for sig in signals:
            signal.signal(sig,signal.SIG_IGN)
        if screen:
            screen.close()
        restore(target)


if __name__=='__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
    except (OSError,RuntimeError,subprocess.SubprocessError) as error:
        sys.exit(str(error))

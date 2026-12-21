import subprocess
import sys
import os
os.chdir(os.path.dirname(os.path.abspath(__file__)))
import time
from pathlib import Path
from PIL import Image, ImageChops
from calibrar import render, default

def run(src,op):
    Path('lista.txt').write_text(src+'\n')
    t=time.monotonic()
    with open(f'modelo-{op}.log','w') as log:
        subprocess.run(['ref/source/dsc','-F',cfg,f'-OFUNCTION {op}'],
                       stdout=log,stderr=subprocess.STDOUT,check=True)
    print(src, time.monotonic()-t,flush=True)

if len(sys.argv)>1 and sys.argv[1]=='12':
    Path('doce.cfg').write_text(Path('imagen.cfg').read_text().replace('8bpc_8bpp','8bpc_12bpp'))
    cfg='doce.cfg'
    name='doce'
    width=1920
else:
    cfg='imagen.cfg'
    name='ojos'
    width=1280
im=render(default(),1080)
im.save(name+'.ppm')
run(name+'.ppm',1)
raw=Path(name+'.dsc').read_bytes()
assert raw[:4]==b'DSCF' and len(raw)==132+width*3*1080
pps=raw[4:132]
print(pps.hex(),flush=True)
assert pps[:16]==bytes.fromhex('11000089108004380f00000807800780' if width==1280 else '1100008910c004380f00000807800b40')
Path(name+'.pps').write_bytes(pps)
Path(name+'.stream').write_bytes(raw[132:])
run(name+'.dsc',2)
out=Image.open(name+'.out.ppm')
for x in (0,1920):
    box=(x,0,x+1920,1080)
    a,b=im.crop(box),out.crop(box)
    err=ImageChops.difference(a,b)
    print(x,err.getextrema())
    assert sum(err.convert('L').getdata())<1920*1080
    assert b.getbbox() and max(b.convert('L').getdata())>200
out.resize((960,270)).save(name+'-decodificado.png')

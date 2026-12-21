"""Recupera 2D 1080p60 incluso si la lectura USB ya indica 0x31."""
import os
import subprocess
import time
from pathlib import Path
from calibrar import dtd
import kms

def activo():
    info = subprocess.check_output(['modetest','-M','msm','-p'],text=True)
    return info.split('CRTCs:')[1].strip().splitlines()[2].split()

def verificado():
    mode = activo()
    edid = dtd()
    return bool(edid and edid[:2]==(1920,1080) and mode[1]=='1920x1080' and
                abs(float(mode[2])-60)<1 and edid[2] in (135600,148500))

def recuperar():
    if subprocess.call(['pgrep','-x','anda_ar_linux'])==0:
        raise RuntimeError('Sesión ANDA activa')
    os.close(kms.master())
    for code in [51,49,51,49]:
        if verificado():
            break
        if not kms.connected():
            raise RuntimeError('Sin VITURE')
        with open(f'vuelta-{code}.log','wb') as log:
            try:
                p = subprocess.run(['./modo',str(code)],stdout=log,stderr=subprocess.STDOUT,timeout=16)
                print('Carina',hex(code),'rc',p.returncode,flush=True)
            except subprocess.TimeoutExpired:
                print('Timeout SDK',flush=True)
        time.sleep(4)
        subprocess.run(['modetest','-M','msm','-c'],stdout=subprocess.DEVNULL)
        print('EDID',dtd(),'CRTC',activo(),flush=True)
    if not verificado():
        raise RuntimeError('No se recuperó 1080p60. Reconecta físicamente las gafas.')
    print('2D verificado',dtd(),activo())

if __name__=='__main__':
    os.chdir(Path(__file__).resolve().parent)
    recuperar()

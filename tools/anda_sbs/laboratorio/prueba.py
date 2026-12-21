"""Pruebas aisladas de salida SBS. Solo UNO Q + Luma Ultra, en reposo."""
import os
import fcntl
from pathlib import Path
from recuperar import recuperar, verificado
import sys
import time
import signal
import mmap
import subprocess
from PIL import Image, ImageDraw, ImageFont
import kms
from kms import drm, ref, u32, u64, check
from limite import timing
from calibrar import dtd, terminal

# Valores de DRM_MODE_FLAG_3D_SIDE_BY_SIDE_HALF y FULL del UAPI.
HALF,FULL = 8<<14,4<<14
modes = {
    'A': timing(1920,1080,2200,1125,flags=5|HALF),
    'B': timing(1920,540,2200,562),
    'C': timing(2048,576,2240,625),
    'D': timing(2048,1080,2200,1125,flags=5|HALF),
    'E': timing(1920,600,2000,625),
    'F': timing(1920,1080,2200,1125,flags=5|FULL),
    'G': timing(1920,1080,2200,1125,90,5|HALF),
    'H': timing(1920,540,2200,562,flags=5|FULL),
    'J': timing(1920,540,2200,563,120,5|HALF),
    'K': timing(1280,1080,1334,1130),
    'Z': timing(1920,1080,2200,1125)
}
modes['K'].timing[1:3]=[1302,1306]
modes['Z'].timing[1:3]=[2152,2168]

class Probe(kms.Screen):
    def __init__(self,key):
        self.mode = modes[key]
        self.key = key
        self.width,self.height = self.mode.timing[0],self.mode.timing[5]
        self.mem = None
        self.fd = kms.master()
        try:
            self.setup()
        except BaseException:
            self.close()
            raise

    def setup(self):
        fd,w,h = self.fd,self.width,self.height
        if not kms.connected():
            raise RuntimeError('No se detecta VITURE')
        check(drm.drmSetClientCap(fd,2,1))
        connector = u32(int((kms.DP/'connector_id').read_text()))
        info = subprocess.check_output(['modetest','-M','msm','-p'],text=True)
        self.crtc = int(info.split('CRTCs:')[1].strip().splitlines()[1].split()[0])
        handle,pitch,size,fb,offset = u32(),u32(),u64(),u32(),u64()
        check(drm.drmModeCreateDumbBuffer(fd,w,h,32,0,ref(handle),ref(pitch),ref(size)))
        check(drm.drmModeAddFB(fd,w,h,24,32,pitch,handle,ref(fb)))
        check(drm.drmModeMapDumbBuffer(fd,handle,ref(offset)))
        self.mem = mmap.mmap(fd,size.value,offset=offset.value)
        self.pitch,self.fb = pitch.value,fb.value
        img = Image.new('RGB',(w,h))
        d = ImageDraw.Draw(img)
        for x,eye,color in [(w//4,'I','#5ef699'),(w*3//4,'D','#77ccff')]:
            d.text((x,h//2),self.key+' '+eye,anchor='mm',fill=color,
                   font=ImageFont.truetype('DejaVuSans-Bold.ttf',min(h//5,130)))
        self.write(img)
        check(drm.drmModeSetCrtc(fd,self.crtc,fb,0,0,ref(connector),1,ref(self.mode)))
        time.sleep(1)
        self.verify()
        self.report()

    def report(self):
        ptr = drm.drmModeGetCrtc(self.fd,self.crtc)
        if not ptr:
            raise RuntimeError('Sin CRTC')
        try:
            m = ptr.contents.mode
            print(self.key,m.name,m.clock,hex(m.flags),list(m.timing),'EDID',dtd(),flush=True)
        finally:
            drm.drmModeFreeCrtc(ptr)

    def write(self,img):
        self.mem[:self.height*self.pitch]=img.tobytes('raw','BGRX',self.pitch)

    def show(self,img):
        self.verify()
        self.write(img.resize((self.width,self.height),Image.Resampling.BILINEAR))


def main():
    os.chdir(Path(__file__).resolve().parent)
    lock = open('.lab.lock','w')
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    if not kms.connected() or subprocess.call(['pgrep','-x','anda_ar_linux'])==0:
        raise RuntimeError('Conecta VITURE y cierra la sesión ANDA')
    os.close(kms.master())
    if not verificado():
        raise RuntimeError('Comienza en 2D 1080')
    sdk = subprocess.Popen(['./carina'],stdin=subprocess.PIPE,stdout=open('sdk.log','w'),text=True,start_new_session=True)
    screen = None
    try:
        for command in sys.stdin:
            cmd = command.strip()
            if cmd=='fin':
                break
            if cmd=='cal' and screen:
                terminal(screen,1080)
            elif cmd in ('B','H','J'):
                print('Desactivado por errores de enlace DSI')
            elif cmd in modes:
                if screen:
                    screen.close()
                    screen = None
                try:
                    screen = Probe(cmd)
                except (OSError,RuntimeError) as err:
                    print(cmd,err)
                sdk.stdin.write('9\n')
                sdk.stdin.flush()
            elif cmd in ('1','49','50','51','65','66','9'):
                sdk.stdin.write(cmd+'\n')
                sdk.stdin.flush()
                time.sleep(4 if cmd!='9' else .5)
                print('EDID',dtd())
            else:
                print('A/C/D/E/F/G/K/Z, cal, 1/49/50/51/65/66/9, fin')
    finally:
        for sig in (signal.SIGHUP,signal.SIGINT,signal.SIGTERM):
            signal.signal(sig,signal.SIG_IGN)
        if screen:
            screen.close()
        try:
            sdk.stdin.close()
        except BrokenPipeError:
            pass
        try:
            sdk.wait(timeout=18)
        except subprocess.TimeoutExpired:
            sdk.kill()
            sdk.wait()
        time.sleep(2)
        recuperar()

if __name__=='__main__':
    for sig in (signal.SIGTERM,signal.SIGHUP):
        signal.signal(sig,lambda *_:sys.exit(1))
    main()

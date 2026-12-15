"""Patrón KMS para diagnóstico manual. El cierre del fd devuelve fbcon."""
import ctypes as c
import mmap
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from PIL import Image, ImageDraw, ImageFont

u32, u64 = c.c_uint32, c.c_uint64
ref = c.byref
drm = c.CDLL('libdrm.so.2', use_errno=True)


class Mode(c.Structure):
    _fields_ = [('clock',u32), ('timing',c.c_uint16*10), ('refresh',u32),
                ('flags',u32), ('kind',u32), ('name',c.c_char*32)]


class Crtc(c.Structure):
    _fields_ = [(n,u32) for n in 'id fb x y w h valid'.split()] + [('mode',Mode)]


def check(rc):
    if rc:
        raise OSError(c.get_errno(),f'DRM rc={rc}')


def stop(*_):
    raise SystemExit(1)


def bars(label, seconds, mode, sound):
    dp = Path('/sys/class/drm/card0-DP-1')
    if b'VITURE' not in (dp/'edid').read_bytes():
        sys.exit('VITURE ausente')
    connector = u32(int((dp/'connector_id').read_text()))
    enc = subprocess.check_output(['modetest','-M','msm','-e'],text=True)
    crtc_id, = [int(line.split()[1]) for line in enc.splitlines()
                if 'DSI' in line and line.split()[0].isdigit()]
    fd = os.open('/dev/dri/card0',os.O_RDWR)
    if drm.drmIsMaster(fd) != 1:
        sys.exit('DRM ocupado')
    drm.drmModeGetCrtc.restype = c.POINTER(Crtc)
    old = drm.drmModeGetCrtc(fd,crtc_id).contents
    if not old.valid or (old.w,old.h) != (1920,1080):
        sys.exit('Modo inicial inesperado')
    m = Mode.from_buffer_copy(old.mode)
    if mode != 'edid':
        front,sync = map(int,mode.split(','))
        if not 8 <= front <= 240 or not 6 <= sync <= 100 or front+sync>272:
            sys.exit('porches inválidos')
        m.timing[1:3] = (1920+front,1920+front+sync)
        m.flags = m.kind = 0
        m.name = b'custom1920x1080'
    handle,pitch,size,fb,offset = u32(),u32(),u64(),u32(),u64()
    check(drm.drmModeCreateDumbBuffer(fd,1920,1080,32,0,ref(handle),ref(pitch),ref(size)))
    check(drm.drmModeAddFB(fd,1920,1080,24,32,pitch,handle,ref(fb)))
    check(drm.drmModeMapDumbBuffer(fd,handle,ref(offset)))
    mem = mmap.mmap(fd,size.value,offset=offset.value)
    img = Image.new('RGB',(1920,1080))
    draw = ImageDraw.Draw(img)
    for i,col in enumerate(['#bbbbbb','#b6a900','#00baca','#00ad60','#b348ab','#c23830','#294ebc','#222735']):
        draw.rectangle((240*i,0,240*i+239,1079),fill=col)
    draw.rounded_rectangle((480,235,1440,845),50,fill='#10141b')
    font = lambda n: ImageFont.truetype('DejaVuSans-Bold.ttf',n)
    draw.text((760,510),label,font=font(340),anchor='mm',fill='white')
    draw.text((1150,400),'ANDA',font=font(75),anchor='mm',fill='#63e5de')
    mem[:1080*pitch.value] = img.tobytes('raw','BGRX',pitch.value)
    clock = Image.new('RGB',(460,180),'#10141b')
    digits = ImageFont.truetype('DejaVuSansMono-Bold.ttf',115)
    def update(t):
        d = ImageDraw.Draw(clock)
        d.rectangle((0,0,460,180),fill='#10141b')
        d.text((230,90),f'{t//60:02}:{t%60:02}',font=digits,anchor='mm',fill='white')
        data = clock.tobytes('raw','BGRX')
        for j in range(180):
            k = (500+j)*pitch.value+920*4
            mem[k:k+1840] = data[j*1840:(j+1)*1840]
    update(0)
    proc = None
    try:
        check(drm.drmModeSetCrtc(fd,crtc_id,fb,0,0,ref(connector),1,ref(m)))
        time.sleep(3)
        print(label,mode,subprocess.check_output(['modetest','-M','msm','-p'],text=True).splitlines()[4],flush=True)
        if sound:
            proc = subprocess.Popen([sys.executable,str(Path(__file__).with_name('anda_audio.py')),
                                     'tono','--hz','660','--seconds',str(seconds)])
        start = time.monotonic()
        for tick in range(1,seconds+1):
            time.sleep(max(0,start+tick-time.monotonic()))
            update(tick)
            if proc and proc.poll() is not None and tick < seconds:
                raise RuntimeError('audio interrumpido')
        if proc and proc.wait(timeout=5):
            raise RuntimeError('falló audio')
    finally:
        if proc and proc.poll() is None:
            proc.terminate()
            proc.wait(timeout=4)
        os.close(fd)


if __name__ == '__main__':
    for sig in (signal.SIGTERM,signal.SIGHUP):
        signal.signal(sig,stop)
    bars(sys.argv[1],int(sys.argv[2]),sys.argv[3],'--mute' not in sys.argv)

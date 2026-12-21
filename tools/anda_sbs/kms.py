"""Salida KMS de la UNO Q, basada en el diagnóstico de audio DP de ANDA."""
import ctypes as c
import mmap
import os
from pathlib import Path
import subprocess
import time

DP = Path('/sys/class/drm/card0-DP-1')
u32, u64 = c.c_uint32, c.c_uint64
ref = c.byref
drm = c.CDLL('libdrm.so.2', use_errno=True)


class Mode(c.Structure):
    _fields_ = [('clock',u32), ('timing',c.c_uint16*10), ('refresh',u32),
                ('flags',u32), ('kind',u32), ('name',c.c_char*32)]


class Crtc(c.Structure):
    _fields_ = [(n,u32) for n in 'id fb x y w h valid'.split()] + [('mode',Mode)]


class Connector(c.Structure):
    _fields_ = [(n,u32) for n in 'id enc type index state w h sub count'.split()] + [
        ('modes',c.POINTER(Mode))]


drm.drmModeGetConnector.restype = c.POINTER(Connector)
drm.drmModeGetCrtc.restype = c.POINTER(Crtc)


def check(rc):
    if rc:
        err = c.get_errno()
        raise OSError(err, f'DRM rc={rc} {os.strerror(err)}')


def connected():
    return (DP/'status').read_text().strip() == 'connected' and b'VITURE' in (DP/'edid').read_bytes()


def wait_dp(width, height):
    for _ in range(40):
        if connected() and f'{width}x{height}' in (DP/'modes').read_text().splitlines():
            return
        time.sleep(.25)
    raise RuntimeError(f'DP no ofrece {width}x{height}. Modos: '+(DP/'modes').read_text())


def master():
    fd = os.open('/dev/dri/card0',os.O_RDWR)
    if drm.drmIsMaster(fd) != 1:
        os.close(fd)
        raise RuntimeError('DRM ocupado. Cierra la sesión de ANDA.')
    return fd


class Screen:
    def __init__(self, height):
        self.width = 3840
        self.height = height
        self.fd = master()
        self.mem = None
        try:
            self.setup()
        except BaseException:
            self.close()
            raise

    def setup(self):
        fd, height = self.fd, self.height
        connector = u32(int((DP/'connector_id').read_text()))
        ptr = drm.drmModeGetConnector(fd,connector)
        if not ptr:
            raise RuntimeError('Sin conector')
        try:
            modes = ptr.contents.modes[:ptr.contents.count]
            mode = next((Mode.from_buffer_copy(m) for m in modes
                         if (m.timing[0],m.timing[5]) == (3840,height)
                         and abs(m.clock*1000/(m.timing[3]*m.timing[8])-60)<1
                         and not m.flags & 16), None)
        finally:
            drm.drmModeFreeConnector(ptr)
        if mode is None:
            raise RuntimeError('No hay temporización SBS progresiva de 60 Hz')
        info = subprocess.check_output(['modetest','-M','msm','-p'],text=True)
        self.crtc = int(info.split('CRTCs:')[1].strip().splitlines()[1].split()[0])
        handle,pitch,size,fb,offset = u32(),u32(),u64(),u32(),u64()
        check(drm.drmModeCreateDumbBuffer(fd,self.width,height,32,0,ref(handle),ref(pitch),ref(size)))
        check(drm.drmModeAddFB(fd,self.width,height,24,32,pitch,handle,ref(fb)))
        check(drm.drmModeMapDumbBuffer(fd,handle,ref(offset)))
        self.mem = mmap.mmap(fd,size.value,offset=offset.value)
        self.pitch, self.fb = pitch.value, fb.value
        print('KMS', mode.clock, 'kHz', list(mode.timing), flush=True)
        check(drm.drmModeSetCrtc(fd,self.crtc,fb,0,0,ref(connector),1,ref(mode)))
        time.sleep(.4)
        self.verify()

    def verify(self):
        state = drm.drmModeGetCrtc(self.fd,self.crtc)
        if not state:
            raise RuntimeError('Sin CRTC')
        try:
            s = state.contents
            if not connected() or not s.valid or (s.w,s.h,s.fb) != (self.width,self.height,self.fb):
                raise RuntimeError('Se perdió la salida SBS')
        finally:
            drm.drmModeFreeCrtc(state)

    def show(self, image):
        self.verify()
        self.mem[:self.height*self.pitch] = image.tobytes('raw','BGRX',self.pitch)

    def close(self):
        if self.mem is not None:
            self.mem.close()
        os.close(self.fd)  # lastclose devuelve fbcon

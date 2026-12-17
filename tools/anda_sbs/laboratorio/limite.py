"""Barrido DRM atómico TEST_ONLY sobre el CRTC activo de la UNO Q."""
import ctypes as c
import os
import re
import subprocess
from kms import Mode, drm, u32, ref, master, connected, check

def timing(w,h,ht,vt,rate=60,flags=5):
    m = Mode()
    m.timing[:] = [w,w+32,w+48,ht,0,h,h+4,h+9,vt,0]
    m.clock = round(ht*vt*rate/1000)
    m.flags = flags
    m.refresh = rate
    m.name = f'{w}x{h}'.encode()
    return m

def test(fd,crtc,prop,m):
    blob = u32()
    check(drm.drmModeCreatePropertyBlob(fd,ref(m),c.sizeof(m),ref(blob)))
    drm.drmModeAtomicAlloc.restype = c.c_void_p
    req = c.c_void_p(drm.drmModeAtomicAlloc())
    try:
        if drm.drmModeAtomicAddProperty(req,crtc,prop,c.c_uint64(blob.value))<0:
            raise RuntimeError('MODE_ID')
        rc = drm.drmModeAtomicCommit(fd,req,0x100 | 0x400,None)
        print(m.name.decode(),m.refresh,m.clock,hex(m.flags),'TEST_ONLY',rc,c.get_errno() if rc else 0)
    finally:
        drm.drmModeAtomicFree(req)
        drm.drmModeDestroyPropertyBlob(fd,blob)

if __name__=='__main__':
    if not connected():
        raise SystemExit('Sin VITURE')
    fd = master()
    try:
        check(drm.drmSetClientCap(fd,3,1))
        info = subprocess.check_output(['modetest','-M','msm','-a','-p'],text=True)
        crtc = int(info.split('CRTCs:')[1].strip().splitlines()[1].split()[0])
        prop = int(re.search(r'(\d+) MODE_ID:',info)[1])
        for w in [1920,2000,2048,2049,2056,2112]:
            test(fd,crtc,prop,timing(w,1080,2200,1125))
        for hz in [30,60,90,100,110,120]:
            test(fd,crtc,prop,timing(2048,1080,2200,1125,hz))
        for f in [4,8]:
            test(fd,crtc,prop,timing(1920,1080,2200,1125,flags=5|(f<<14)))
    finally:
        os.close(fd)

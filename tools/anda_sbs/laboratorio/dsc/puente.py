"""ANX7625 del UNO Q. Solo registros volátiles de vídeo y lectura del enlace."""
import ctypes as c
import fcntl
import os
import struct
from pathlib import Path

RX,PHY,PPS,TX,LINK = 0x3f,0x42,0x2a,0x39,0x38
# Workaround de cambio de página del driver Linux.
dummy={RX:0x39,PHY:0x7f,PPS:0,TX:0,LINK:0xd1}
regions=[(RX,0x25,2),(RX,0x28,1),(RX,0x40,1),(RX,0x50,10),(RX,0x81,1),
         (PHY,0x0f,1),(PHY,0x1b,1),(PHY,0x1e,6),(PHY,0x2a,2),(PHY,0x33,1),
         (PHY,0x3e,2),(TX,0x12,17)]+[(PPS,i,16) for i in range(128,256,16)]
class Msg(c.Structure):
    _fields_=[('addr',c.c_uint16),('flags',c.c_uint16),('size',c.c_uint16),('data',c.c_void_p)]
class Transfer(c.Structure):
    _fields_=[('msgs',c.POINTER(Msg)),('count',c.c_uint32)]

class Bridge:
    def __init__(self):
        if Path('/sys/bus/i2c/devices/1-0058/driver').resolve().name!='anx7625':
            raise RuntimeError('Puente incorrecto')
        self.fd=os.open('/dev/i2c-1',os.O_RDWR)

    def transfer(self,page,reg,payload=b'',n=0):
        parts=[bytes([dummy[page],0]),bytes([reg])+payload]
        if n:
            parts.append(bytes(n))
        buffers=[c.create_string_buffer(b) for b in parts]
        msgs=(Msg*len(parts))(*(Msg(page,int(i==2),len(b),c.addressof(buffers[i]))
                               for i,b in enumerate(parts)))
        if fcntl.ioctl(self.fd,0x0707,Transfer(msgs,len(parts)))!=len(parts):
            raise IOError('Transferencia I2C parcial')
        return buffers[-1].raw[:n]

    def read(self,p,r,n=1):
        return self.transfer(p,r,n=n)

    def write(self,p,r,b):
        if isinstance(b,int):
            b=bytes([b])
        if not any(p==page and start<=r and r+len(b)<=start+n for page,start,n in regions):
            raise ValueError('Registro fuera del conjunto de vídeo')
        self.transfer(p,r,b)

    def snapshot(self):
        return {(p,r):self.read(p,r,n) for p,r,n in regions}

    def status(self):
        print('RX clk',int.from_bytes(self.read(RX,0x25,2),'little'),
              'AV',self.read(RX,0x28).hex(),'DSC',self.read(RX,0x40).hex(),
              'DSI',struct.unpack('<HHHHH',self.read(PPS,0x19,10)),
              'TX',struct.unpack('<HHHHH',self.read(TX,0x19,10)),
              'DP',self.read(LINK,0xa0,2).hex(),flush=True)

if __name__=='__main__':
    b=Bridge()
    b.status()
    for (p,r),v in b.snapshot().items():
        print(hex(p),hex(r),v.hex())

def mute(b):
    av=b.read(RX,0x28)[0]
    b.write(RX,0x28,(av&~0x20)|0x10)

def latch(b,ctrl,pll,lane):
    import time
    b.write(PHY,0x2b,pll&~2)
    b.write(PHY,0x2b,pll)
    b.write(PHY,0x2a,ctrl&~0x18)
    time.sleep(.002)
    b.write(PHY,0x2a,ctrl)
    b.write(PHY,0xf,0)
    b.write(PHY,0xf,lane)
    time.sleep(.02)

def restore(b,s):
    mute(b)
    b.write(RX,0x40,s[RX,0x40])
    for key,value in s.items():
        if key not in [(RX,0x28),(RX,0x40),(PHY,0x0f),(PHY,0x2a),(PHY,0x2b)]:
            b.write(*key,value)
    latch(b,s[PHY,0x2a][0],s[PHY,0x2a][1],s[PHY,0xf][0])
    b.write(RX,0x28,s[RX,0x28])
    check=b.snapshot()
    missing=[key for key in s if s[key]!=check[key]]
    if missing:
        raise RuntimeError(f'Diferencias al restaurar {missing}')
    print('Restauración exacta de los registros de vídeo',flush=True)

def configure(b,s,pps,ratio,antes=None,k=0x37):
    # Analogix DSI_DSC_Configuration. Mantener los bits reservados del firmware.
    h=struct.unpack('<HHHHH',b.read(PPS,0x19,10))
    if h not in ((1334,1280,22,4,28),(1468,1280,59,30,99),(2000,1920,32,5,43)) or h[1]*ratio!=3840:
        raise RuntimeError(f'DSI inesperado {h}')
    if s[RX,0x40]!=b'\x40' or s[RX,0x28]!=b'\x20' or s[PHY,15]!=b'\x80':
        raise RuntimeError('Estado inicial inesperado')
    mute(b)
    v=struct.pack('<HHBBB',1130,1080,9,5,36)
    b.write(TX,0x12,v)
    b.write(TX,0x19,struct.pack('<5H',*(i*ratio for i in h)))
    # El borrado corto se corrige al EDID. El largo sale tal cual lo fuerza Analogix.
    salida=(4404,3840,177,90,297) if h[0]==1468 else (4000,3840,64,10,86)
    out=bytearray(struct.pack('<5H',*salida))
    for i in (5,7,9):
        out[i]|=s[RX,0x50][i]&0xf0
    b.write(RX,0x50,out)
    b.write(PHY,0x3e,struct.pack('<H',h[0]-h[1]))
    b.write(RX,0x81,(s[RX,0x81][0]&63)|((5-ratio)<<6))
    for i in range(0,128,16):
        b.write(PPS,0x80+i,pps[i:i+16])
    if b''.join(b.read(PPS,128+i,16) for i in range(0,128,16))!=pps:
        raise RuntimeError('PPS no verificado')
    b.write(RX,0x40,0x41)
    # 27 MHz * M / N / 2. Mantener N y redondear M (24 bits).
    khz=298590 if h[0]==1468 else 271200
    n=0x0b4000
    m=round(khz*2*n/27000)
    b.write(RX,0x25,struct.pack('<H',khz//1000))
    b.write(PHY,0x1e,m.to_bytes(3,'big')+n.to_bytes(3,'big'))
    b.write(PHY,0x1b,k)
    b.write(PHY,0x33,(s[PHY,0x33][0]&15)|0x10)
    if antes:
        # Analogix reinicia el receptor MIPI con los paquetes DSC ya presentes.
        antes()
    latch(b,s[PHY,0x2a][0],s[PHY,0x2a][1],0x80)
    # El banco habilita vídeo después de verificar DSI y framebuffer.

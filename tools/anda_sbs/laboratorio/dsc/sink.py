"""Observación sin cámara: paquetes DSI que recibe el ANX7625 y CRC de la imagen en las gafas.

El receptor DisplayPort de las VITURE calcula un CRC por canal de cada fotograma (DPCD TEST_SINK).
Nada de esto modifica la imagen.
"""
import collections
import time
from puente import PHY,RX

def _ecc(h):
    # ECC Hamming de la cabecera DSI (MIPI DSI, apéndice de ECC). 24 bits, LSB primero.
    d=[(h[i//8]>>(i%8))&1 for i in range(24)]
    g=[(0,1,2,4,5,7,10,11,13,16,20,21,22,23),(0,1,3,4,6,8,10,12,14,17,20,21,22,23),
       (0,2,3,5,6,9,11,12,15,18,20,21,22),(1,2,3,7,8,9,13,14,15,19,20,21,23),
       (4,5,6,7,8,9,16,17,18,19,20,22,23),(10,11,12,13,14,15,16,17,18,19,21,22,23)]
    return sum((sum(d[i] for i in p)&1)<<n for n,p in enumerate(g))

class Sink:
    def __init__(self,bridge):
        self.b=bridge

    def _reg(self,r,v):
        self.b.transfer(RX,r,bytes([v]))

    def _aux(self,addr,n,op,value=None):
        b=self.b
        self._reg(0x27,((n-1)<<4)|op)
        self._reg(0x11,addr&255)
        self._reg(0x12,addr>>8&255)
        self._reg(0x13,(b.read(RX,0x13)[0]&0xf0)|(addr>>16&15))
        if value is not None:
            self._reg(0x15,value)
        self._reg(0x14,b.read(RX,0x14)[0]|0x10)
        for _ in range(100):
            time.sleep(.002)
            c=b.read(RX,0x14)[0]
            if not c&0x10:
                break
        if c&0x1f:
            raise IOError(f'AUX {c:#x}')

    def dpcd(self,addr,n=1):
        self._aux(addr,n,9)
        return self.b.read(RX,0x15,n)

    def crc(self,n=4,wait=.06):
        """Lista de (contador, (R,G,B)). Un valor estable indica imagen estable."""
        out=[]
        self._aux(0x270,1,8,1)
        try:
            for _ in range(n):
                time.sleep(wait)
                d=self.dpcd(0x240,8)
                out.append((d[6]&15,tuple(int.from_bytes(d[i:i+2],'little') for i in (0,2,4))))
        finally:
            self._aux(0x270,1,8,0)
        return out

    def link(self):
        return {'bw_lanes':self.dpcd(0x100,2).hex(),'estado':self.dpcd(0x202,4).hex()}

    def packets(self,n=200):
        """Cabeceras con ECC válido, muestreadas sin sincronía. DT → veces."""
        c=collections.Counter()
        for _ in range(n):
            h=self.b.read(PHY,0x67,4)
            if any(h) and _ecc(h)==h[3]:
                c[h[:3].hex()]+=1
        return dict(c.most_common(8))

    def checksum(self):
        """Error de checksum HS desde la última limpieza (0x31 bit 7)."""
        v=self.b.read(PHY,0x2d)[0]
        self.b.transfer(PHY,0x2d,bytes([v|0x80]))  # bit autolimpiable
        time.sleep(.1)
        return self.b.read(PHY,0x31)[0]>>7

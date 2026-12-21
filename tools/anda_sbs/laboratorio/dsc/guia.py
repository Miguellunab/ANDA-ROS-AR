"""Referencia 2D para posicionar la cámara del banco sobre una sola lente."""
from banco import Probe, Path, dtd, fcntl, modes, timing, verificado, vivo, time, Image, os
os.chdir(Path(__file__).resolve().parent)
from PIL import ImageDraw
lock=open('.lock','w')
fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
if not verificado() or dtd()[2]!=135600:
    raise SystemExit('Se requiere 2D con reloj 135600')
m=modes['X']=timing(1920,1080,2000,1130)
m.timing[1:3]=1952,1957
m.timing[6:8]=1089,1094
print(vivo.interrupts())
class Cross(Probe):
    def write(self,img):
        im=Image.new('RGB',(1920,1080))
        d=ImageDraw.Draw(im)
        d.ellipse((660,240,1260,840),outline='#44aa88',width=19)
        d.line((570,540,1350,540),fill='#cccccc',width=24)
        d.line((960,150,960,930),fill='#cccccc',width=24)
        d.rectangle((885,465,1035,615),fill='#ff9900')
        super().write(im)
s=Cross('X')
try:
    for i in range(900):
        if Path('fin-cruz').exists():
            Path('fin-cruz').unlink()
            break
        time.sleep(.15)
finally:
    s.close()

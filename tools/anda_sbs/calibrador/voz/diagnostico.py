"""Monitor interactivo de la IMU. Sin cambios de modo, audio ni perfiles."""
import fcntl
import math
from pathlib import Path
import select
import sys
import time
from asistente import Sensor
from lectura import Gesto

class Monitor(Sensor):
    modos_iniciales = (49,50,51)

def main():
    locks = []
    for nombre in ('anda-voz','anda-calibrador','anda-menu-prueba'):
        ruta = Path.home()/nombre/'.lock'
        if ruta.parent.exists():
            locks.append(ruta.open('a'))
            fcntl.flock(locks[-1], fcntl.LOCK_EX | fcntl.LOCK_NB)
    s = Monitor()
    try:
        inicio = time.monotonic()
        ultimo = inicio
        g = Gesto()
        serie = []
        historial = []
        print('IMU lista. n/s marca bloque, d resume, q cierra.')
        while time.monotonic()-inicio < 300:
            if select.select([0],[],[],.04)[0]:
                k = sys.stdin.readline().strip()
                if not k or k == 'q':
                    break
                if k == 'd':
                    print('Muestras cada 50 ms', [(round(t-inicio,2),*[round(x,2) for x in v]) for t,v in historial[::5] if math.hypot(*v)>.10])
                else:
                    print('Bloque',k)
                    historial.clear()
                    g=Gesto()
            while s.datos:
                t,v = s.datos.popleft()
                serie.append(v)
                historial.append((t,v))
                eje = g.recibir(t,v)
                if eje:
                    print('ACEPTADO',round(t-inicio,2),g.motivo)
            ahora = time.monotonic()
            if ahora-ultimo >= 1:
                print(round(ahora-inicio),len(serie),'picos',*[round(max(col,key=abs),3) for col in zip(*serie)],'estado',g.motivo)
                ultimo = ahora
                serie.clear()
    finally:
        s.cerrar()

if __name__ == '__main__':
    main()

"""Prueba sentada de lectura con voz y gestos. Ejecutar con ssh -t."""
from collections import deque
from copy import deepcopy
import os
from pathlib import Path
import select
import subprocess as sp
import sys
from time import monotonic

import calibrador as base
from lectura import Gesto, respuesta, afinidad, ensayo, POSICIONES, FRASES

AQUI = Path(__file__).resolve().parent
CARD = 'ArduinoImolaHPH'


class Sensor(base.cambio.Gafas):
    modos_iniciales = (49, 50)

    def __init__(self):
        self.datos = deque(maxlen=200)
        super().__init__()

    def muestra(self, linea):
        try:
            t, x, y, z = map(float, linea.split()[1:5])
            self.datos.append((t, (x, y, z)))
        except ValueError:
            pass


def opciones(p):
    p.add_argument('--volumen', type=int, choices=range(9), default=8)
    p.add_argument('--teclado', action='store_true', help='El acompañante responde s/n')
    p.add_argument('--banco', action='store_true', help='Sin persona. Prueba breve de audio, IMU y vídeo')


def preparar(a, control):
    base.Salida.sensor = Sensor
    control.e.update(ojo='ambos', patron=('ANDA', 78))
    for clave in FRASES:
        if not (AQUI/'audio'/(clave+'.pcm')).is_file():
            sys.exit('Falta audio. Reinstala el asistente.')
    mixer = sp.check_output(['amixer','-c',CARD,'scontents'], text=True)
    rutas = [s.split("'")[1] for s in mixer.split('Simple mixer control ')[1:]
             if "Mixer MultiMedia1'" in s and '[on]' in s]
    if rutas != ['SEC_MI2S_RX Audio Mixer MultiMedia1'] or not any(
            b'VITURE' in f.read_bytes() for f in Path('/sys/class/drm').glob('card*-DP-*/edid')):
        sys.exit('No se confirmó la ruta de sonido VITURE.')
    print(f'Volumen de prueba {a.volumen}/8. Primera escucha sin llevar las gafas puestas.')


class Salir(Exception):
    pass


class Sesion:
    def __init__(self, salida, teclado):
        self.salida = salida
        self.sensor = salida.g
        self.teclado = teclado
        self.visto = monotonic()
        self.ejes = {}

    def tecla(self):
        if monotonic()-self.visto >= 1:
            self.salida.vigilar()
            self.visto = monotonic()
        if self.sensor.p.poll() is not None:
            raise RuntimeError('Sesión USB interrumpida')
        if select.select([0], [], [], .025)[0]:
            b = os.read(0, 64).lower()
            if not b or any(k in b for k in (b'q', b'\x03', b'\x04', b'\x1b')):
                raise Salir
            return b

    def hablar(self, clave):
        print(FRASES[clave], flush=True)
        with sp.Popen(['aplay','-q','-D','hw:'+CARD+',0','-t','raw','-f','S24_LE',
                       '-c2','-r48000','-F20000','-B100000', str(AQUI/'audio'/(clave+'.pcm'))]) as proc:
            try:
                while proc.poll() is None:
                    self.tecla()
            finally:
                if proc.poll() is None:
                    proc.kill()
        if proc.returncode:
            raise RuntimeError('No se pudo reproducir la voz en las gafas')

    def preguntar(self, clave):
        while True:
            self.hablar(clave)
            gesto = Gesto()
            inicio = ultimo = monotonic()
            self.sensor.datos.clear()
            print('Esperando respuesta…   r repetir   q salir   t pasar a teclado', flush=True)
            while True:
                k = self.tecla()
                if k == b'r':
                    break
                if k == b't':
                    self.teclado = True
                    print('Teclado activo. Usa s / n.', flush=True)
                    if clave in ('si', 'no'):
                        return
                if self.teclado:
                    if k in (b's', b'n'):
                        return k == b's'
                    continue
                if monotonic()-ultimo > 2:
                    raise RuntimeError('Sin IMU. Reintenta con --teclado.')
                while self.sensor.datos:
                    t, giro = self.sensor.datos.popleft()
                    if t < inicio or monotonic()-t > .45:
                        continue
                    ultimo = monotonic()
                    eje = gesto.recibir(t, giro)
                    if eje is None:
                        continue
                    if clave in ('si','no'):
                        if clave == 'no' and afinidad(eje, self.ejes['si']) > .48:
                            print('Los gestos se parecen. Repite el no o pulsa t.', flush=True)
                            break
                        self.ejes[clave] = eje
                        print('Gesto aprendido', clave, flush=True)
                        return
                    valor = respuesta(eje, **self.ejes)
                    if valor is not None:
                        print('Detectado', 'sí' if valor else 'no', flush=True)
                        return valor
                    print('Gesto ambiguo. Repite.', flush=True)
                else:
                    continue
                break

    def probar(self, original):
        for clave in ('si','no'):
            if not self.teclado:
                self.preguntar(clave)
        for i, (dx, dy) in enumerate(POSICIONES):
            if i and not self.preguntar('seguir'):
                return
            estado = deepcopy(original)
            estado['d']['x'] += dx
            estado['d']['y'] += dy
            estado['patron'] = 'menu'
            base.cal.validate(estado)
            print('Posición relativa del ojo derecho', dx, dy, flush=True)
            self.salida.mostrar({**estado, 'patron': ('MESA', 68)})
            if not self.preguntar('leer'):
                self.salida.mostrar({**estado, 'patron':'negro'})
                continue
            for palabra, audio, correcto in ensayo():
                self.salida.mostrar({**estado, 'patron':(palabra, 36)})
                if self.preguntar(audio) != correcto:
                    print('La respuesta no coincide con el texto.', flush=True)
                    break
            else:
                self.salida.mostrar(estado)
                if self.preguntar('menu'):
                    return estado
            self.salida.mostrar({**estado, 'patron':'negro'})


def ejecutar(a, control, salida):
    sesion = Sesion(salida, a.teclado)
    try:
        previo = salida.g.modo(60)[1]
        if previo not in range(9) or salida.g.modo(61+a.volumen)[1] != a.volumen:
            raise RuntimeError('No se pudo verificar el volumen')
        print(f'Volumen verificado {a.volumen}/8. q interrumpe en cualquier momento.', flush=True)
        salida.g.datos.clear()
        sesion.hablar('inicio')
        print('Muestras IMU recientes', len(salida.g.datos), flush=True)
        if a.banco:
            if not salida.g.datos:
                raise RuntimeError('Sin muestras de la IMU')
            for patron in [('CASA',36), 'menu', 'negro']:
                salida.mostrar({**control.e, 'patron':patron})
                salida.vigilar()
            print('Banco correcto. Falta confirmar la escucha.', flush=True)
            return
        print('Con la persona sentada y las gafas puestas, pulsa espacio. r repite el sonido.', flush=True)
        while True:
            k = sesion.tecla()
            if k == b' ':
                break
            if k == b'r':
                sesion.hablar('inicio')
        resultado = sesion.probar(control.e)
        salida.mostrar({**control.e,'patron':'negro'})
        sesion.hablar('fin' if resultado else 'parar')
        if resultado:
            print('Lectura confirmada. g guarda una copia de prueba, q descarta.', flush=True)
            while sesion.tecla() != b'g':
                pass
            from datetime import datetime
            from json import dump
            ruta = Path.home()/'anda-perfiles'/datetime.now().strftime('voz_%Y%m%d_%H%M%S.json')
            ruta.parent.mkdir(exist_ok=True, mode=0o700)
            with ruta.open('x') as f:
                dump(dict(version=1,height=1080,state=resultado), f, indent=2)
            print('Guardado sin activar', ruta, flush=True)
    except Salir:
        print('Prueba cancelada.', flush=True)


if __name__ == '__main__':
    base.main(sys.modules[__name__])

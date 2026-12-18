"""Lógica independiente del SDK. Giroscopio Carina en rad/s y reloj monotónico."""
from math import hypot, isfinite
from random import sample

FRASES = {
    'entendido': 'Entendido.',
    'inicio': 'Prueba de sonido de Anda. Si el volumen molesta, pida bajar el volumen.',
    'si': 'Permanezca sentado. Practiquemos. Cuando termine de hablar, diga sí con la cabeza y vuelva al centro.',
    'no': 'Ahora diga no con la cabeza y vuelva al centro.',
    'leer': '¿Puede leer esta palabra con comodidad, sin verla doble?',
    'seguir': '¿Quiere probar otra posición?',
    'menu': '¿Puede leer todo el menú con comodidad, sin ver doble?',
    'fin': 'Terminamos. Puede quitarse las gafas.',
    'parar': 'Paremos aquí. Quítese las gafas y pida ayuda.',
}
PALABRAS = ('CASA', 'CAMA', 'PATO', 'PALO', 'LUNA', 'LUPA')
for palabra in PALABRAS:
    FRASES[palabra] = '¿La palabra dice ' + palabra.lower() + '?'

# Desplazamientos relativos discretos. No acumular cambios entre intentos.
POSICIONES = ((0, 0), (4, 0), (-4, 0), (0, 2), (0, -2))


def ensayo():
    # Un acierto por sí y otro por no, con palabras nuevas de tamaño de menú.
    a, b = sample(range(3), 2)
    pruebas = []
    for grupo, esperado in ((a, True), (b, False)):
        texto, otra = sample(PALABRAS[2*grupo:2*grupo+2], 2)
        pruebas.append((texto, texto if esperado else otra, esperado))
    return sample(pruebas, 2)


def afinidad(a, b):
    return abs(sum(x*y for x, y in zip(a, b)))


class Gesto:
    """Exige reposo, excursión y retorno. El eje se aprende en los dos ensayos."""
    def __init__(self):
        self.t = None
        self.reposo = 0
        self.inicio = None
        self.vector = (0., 0., 0.)
        self.pico = self.vector
        self.vuelta = 0

    def recibir(self, t, giro):
        dt = t-self.t if self.t is not None else 0
        if not 0 < dt < .075 or not all(map(isfinite, giro)):
            self.__init__()
            self.t = t
            return
        self.t = t
        velocidad = hypot(*giro)
        if self.inicio is None:
            if velocidad < .12:
                self.reposo += dt
                return
            if self.reposo < .12:
                self.reposo = 0
                return
            self.inicio = t
        self.vector = tuple(x+v*dt for x, v in zip(self.vector, giro))
        distancia = hypot(*self.vector)
        if distancia > hypot(*self.pico):
            self.pico = self.vector
        amplitud = hypot(*self.pico)
        duracion = t-self.inicio
        if duracion > 4.5 or amplitud > .78 or velocidad > 6:
            self.__init__()
            return
        if distancia < max(.04, amplitud*.55) and velocidad < .18:
            self.vuelta += dt
            if self.vuelta >= .14:
                pico = self.pico
                self.__init__()
                if amplitud >= .07 and duracion >= .36:
                    return tuple(x/amplitud for x in pico)
        else:
            self.vuelta = 0


def respuesta(eje, si, no):
    a, b = afinidad(eje, si), afinidad(eje, no)
    if max(a, b) >= .8 and abs(a-b) > .3:
        return a > b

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
    """Dos recorridos de signo opuesto en un mismo eje de las Luma Ultra.

    X para asentir, Z para negar, según medición en la UNO Q. No depende de
    volver al ángulo inicial ni de mantener inmóviles los tres ejes.
    """
    def __init__(self):
        self.t = None
        self.eje = None
        self.bloqueo = 0
        self.motivo = 'esperando movimiento'

    def iniciar(self, t, eje, signo):
        self.eje = eje
        self.signo = signo
        self.inicio = self.ultimo = t
        self.ida = self.vuelta = 0.
        self.tida = self.tvuelta = 0.

    def recibir(self, t, giro):
        dt = t-self.t if self.t is not None else 0
        self.t = t
        if not 0 < dt < .075 or not all(map(isfinite, giro)):
            self.eje = None
            self.motivo = 'inicio o salto de muestras'
            return
        if t < self.bloqueo:
            return
        eje = max((0,2), key=lambda i: abs(giro[i]))
        v = giro[eje]
        dominante = abs(v) >= 1.35*hypot(*(x for i,x in enumerate(giro) if i!=eje))
        if self.eje is not None and (t-self.ultimo > .38 or t-self.inicio > 2.8):
            self.eje = None
            self.motivo = 'sin inversión clara'
        if abs(v) < .135 or not dominante:
            return
        signo = 1 if v > 0 else -1
        if self.eje != eje:
            if self.eje is not None and abs(v) < .45 and t-self.ultimo < .15:
                return
            self.iniciar(t,eje,signo)
        self.ultimo = t
        if signo != self.signo and (self.ida < .085 or self.tida < .12):
            self.iniciar(t,eje,signo)
        if signo == self.signo:
            if self.tvuelta > .06:
                self.iniciar(t,eje,signo)
            self.ida += abs(v)*dt
            self.tida += dt
            if self.ida > .95 or (self.ida > .75 and self.tida > .9):
                self.eje = None
                self.bloqueo = t + .4
                self.motivo = "giro prolongado"
                return
            self.motivo = 'esperando giro en sentido contrario'
            return
        self.vuelta += abs(v)*dt
        self.tvuelta += dt
        self.motivo = 'retorno corto'
        if self.tvuelta >= .105 and self.vuelta >= max(.065, min(.18, self.ida*.45)):
            self.bloqueo = t + .95
            self.eje = None
            self.motivo = 'sí' if eje == 0 else 'no'
            return tuple(float(self.signo if i == eje else 0) for i in range(3))


def respuesta(eje, si, no):
    a, b = afinidad(eje, si), afinidad(eje, no)
    if max(a, b) >= .8 and abs(a-b) > .3:
        return a > b

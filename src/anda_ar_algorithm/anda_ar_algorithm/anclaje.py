"""Anclaje del corredor observado de anda_sim (fase 2B)."""

from dataclasses import dataclass
from math import atan2, cos, degrees, floor, radians, sin

import numpy as np

from .corredor import CELDA, Estilo, trazar
from .entorno import Celda


UMBRAL_GIRO = 20.0
UMBRAL_LATERAL = 0.64
ESCALON = 0.045


def suavizar(fraccion):
    t = max(0.0, min(1.0, fraccion))
    return t * t * (3.0 - 2.0 * t)


@dataclass
class Marca:
    id: int
    mundo: tuple
    local: np.ndarray
    fila: int
    inicio: float
    entrada: float
    retiro: float | None = None
    salida: float = 0.0
    opacidad_retiro: float = 1.0

    def encaja(self, local, limites, entorno, avance, grosor):
        if (self.local[0, 1] < local[0, 1] - 0.002
                or self.local[1, 1] > local[1, 1] + 0.002):
            # Un cambio entre centros vecinos no obliga a sustituir la marca
            # si todavía cabe dentro de la misma franja transitable.
            if (abs(self.local[:, 1].mean() - local[:, 1].mean()) > CELDA + 1e-6
                    or not limites[0] <= self.local[0, 1] <= self.local[1, 1] <= limites[1]):
                return False
        extremos = np.asarray(self.mundo)
        xy = extremos[:, :2]
        ancho = self.local[1, 1] - self.local[0, 1]
        if entorno.mapa.clasificar(xy.mean(axis=0), avance, grosor, ancho) != Celda.LIBRE:
            return False
        alturas = entorno.superficie.altura(xy)
        return np.max(abs(alturas - extremos[:, 2])) <= 0.045

    def opacidad(self, ahora):
        if self.retiro is not None and ahora >= self.retiro:
            return self.opacidad_retiro * (
                1.0 - suavizar((ahora - self.retiro) / self.salida) if self.salida else 0.0)
        if ahora < self.inicio:
            return 0.0
        return suavizar((ahora - self.inicio) / self.entrada) if self.entrada else 1.0


class Trayecto:
    def __init__(self, origen, rumbo, lateral=0.0):
        self.origen = origen.copy()
        self.rumbo = rumbo
        self.lateral = lateral
        angulo = radians(rumbo)
        c, s = cos(angulo), sin(angulo)
        self.ejes = np.array([[c, -s], [s, c]])
        self.marcas = []

    def local(self, puntos):
        return np.einsum('...i,ij->...j', puntos[..., :2] - self.origen[:2], self.ejes)

    def candidatas(self, entorno, posicion, estilo):
        # Mueve la ventana por múltiplos de la separación sin alterar su fase.
        frente = self.local(posicion)[0]
        fila = floor(frente / estilo.separacion)
        base = self.origen[:2] + self.ejes @ [fila * estilo.separacion, self.lateral]
        marcas, ruta = trazar(entorno, base, *self.ejes.T, estilo, posicion)
        candidatas = {}
        for mundo, (limite_a, limite_b) in marcas:
            local = self.local(np.asarray(mundo))
            indice = round((local[0, 0] + CELDA / 2) / estilo.separacion)
            candidatas[indice] = (mundo, local, (limite_a + self.lateral, limite_b + self.lateral))
        return candidatas, ruta

    def conservar(self, candidatas, entorno, estilo):
        self.marcas = [
            marca for marca in self.marcas
            if marca.fila in candidatas and marca.encaja(
                *candidatas[marca.fila][1:], entorno, self.ejes[:, 0], estilo.grosor)
        ]


class Anclaje:
    def __init__(self, estilo=Estilo()):
        self.estilo = estilo
        self.siguiente_id = 0
        self.reiniciar()

    def reiniciar(self):
        self.trayecto = None
        self.retirados = []
        self.sentido_giro = 0
        self.ultimo_giro_alto = None
        self.pausa_giro = None
        self.tiempo_giro = 0.0
        self.ruta = []

    def actualizar(self, entorno, posicion, frente, captura, ahora, ajustes):
        rumbo = degrees(atan2(frente[1], frente[0]))
        if self.trayecto is None:
            self.trayecto = Trayecto(posicion, rumbo)

        self.purgar_retiradas(ahora)
        for retirado in self.retirados:
            candidatas, _ = retirado.candidatas(entorno, posicion, self.estilo)
            retirado.conservar(candidatas, entorno, self.estilo)

        actual = self.trayecto
        candidatas, ruta = actual.candidatas(entorno, posicion, self.estilo)
        nuevo = None
        if self.confirmar_giro(rumbo, captura, ajustes):
            giro = Trayecto(posicion, rumbo)
            candidatas_giro, ruta_giro = giro.candidatas(entorno, posicion, self.estilo)
            if candidatas_giro:
                self.renovar(giro, candidatas_giro, entorno, ahora, ajustes)
                nuevo, ruta = giro, ruta_giro
                self.sentido_giro = 0
                self.ultimo_giro_alto = None
                self.tiempo_giro = 0.0

        lado = actual.local(posicion)[1]
        if nuevo is None and abs(lado - actual.lateral) >= UMBRAL_LATERAL:
            lateral = floor(lado / CELDA + 0.5) * CELDA
            paralelo = Trayecto(actual.origen, actual.rumbo, lateral)
            candidatas_paralelo, ruta_paralelo = paralelo.candidatas(entorno, posicion, self.estilo)
            if candidatas_paralelo:
                self.renovar(paralelo, candidatas_paralelo, entorno, ahora, ajustes, actual.marcas)
                nuevo, ruta = paralelo, ruta_paralelo

        if nuevo is None:
            self.renovar(actual, candidatas, entorno, ahora, ajustes, actual.marcas)
        else:
            # Solo se funden marcas que siguen respaldadas por el corredor actual.
            actual.conservar(candidatas, entorno, self.estilo)
            self.adoptar(nuevo, ahora, ajustes)
        self.ruta = ruta

    def confirmar_giro(self, rumbo, ahora, ajustes):
        delta = (rumbo - self.trayecto.rumbo + 180.0) % 360.0 - 180.0
        sentido = 1 if delta > 0 else -1
        if self.sentido_giro and abs(delta) >= 180 - UMBRAL_GIRO:
            sentido = self.sentido_giro
        if abs(delta) <= ajustes.zona_muerta_deg or sentido != self.sentido_giro:
            self.tiempo_giro = 0.0
            self.ultimo_giro_alto = None
            self.pausa_giro = None
        if abs(delta) <= UMBRAL_GIRO:
            if self.ultimo_giro_alto is not None:
                self.pausa_giro = ahora
            self.ultimo_giro_alto = None
            return False
        if self.pausa_giro is not None:
            if ahora - self.pausa_giro > 0.18:
                self.tiempo_giro = 0.0
            self.pausa_giro = None
        if self.ultimo_giro_alto is not None:
            intervalo = ahora - self.ultimo_giro_alto
            self.tiempo_giro = self.tiempo_giro + intervalo if 0 < intervalo <= 0.36 else 0.0
        self.sentido_giro = sentido
        self.ultimo_giro_alto = ahora
        return self.tiempo_giro >= ajustes.espera_giro_ms / 1000

    def renovar(self, trayecto, candidatas, entorno, ahora, ajustes, reutilizables=()):
        anteriores = {marca.fila: marca for marca in reutilizables}
        entrada = ajustes.entrada_ms / 1000
        seguras = []
        nuevas = 0
        for fila, (mundo, local, limites) in candidatas.items():
            anterior = anteriores.get(fila)
            if anterior is not None and anterior.encaja(
                    local, limites, entorno, trayecto.ejes[:, 0], self.estilo.grosor):
                seguras.append(anterior)
                continue
            if anterior is None:
                inicio = ahora + nuevas * min(ESCALON, entrada)
                nuevas += 1
            else:
                inicio = anterior.inicio
            seguras.append(Marca(self.siguiente_id, mundo, local, fila, inicio, entrada))
            self.siguiente_id += 1
        trayecto.marcas = seguras

    def adoptar(self, nuevo, ahora, ajustes):
        conservadas = {marca.id for marca in nuevo.marcas}
        self.trayecto.marcas = [m for m in self.trayecto.marcas if m.id not in conservadas]
        salida = ajustes.salida_ms / 1000
        for indice, marca in enumerate(self.trayecto.marcas):
            retiro = ahora + indice * min(ESCALON, salida)
            marca.opacidad_retiro = marca.opacidad(retiro)
            marca.retiro = retiro
            marca.salida = salida
        if self.trayecto.marcas:
            self.retirados.append(self.trayecto)
        self.trayecto = nuevo

    def purgar_retiradas(self, ahora):
        for trayecto in self.retirados:
            trayecto.marcas = [m for m in trayecto.marcas if ahora < m.retiro + m.salida]
        self.retirados = [t for t in self.retirados if t.marcas]

    def visibles(self, ahora):
        self.purgar_retiradas(ahora)
        actuales = [] if self.trayecto is None else self.trayecto.marcas[:self.estilo.cantidad]
        salientes = (m for trayecto in self.retirados for m in trayecto.marcas)
        fundidos = [(m, m.opacidad(ahora)) for m in salientes]
        fundidos.sort(key=lambda par: (par[1], par[0].retiro), reverse=True)
        activos = [(m, m.opacidad(ahora)) for m in actuales]
        for marca, opacidad in activos + fundidos[:self.estilo.cantidad]:
            if opacidad > 0.0:
                yield marca.id, marca.mundo, opacidad

"""Selección del corredor observado de anda_sim (fase 2B)."""

from dataclasses import dataclass
from math import isfinite

import numpy as np

from .entorno import Celda


CELDA = 0.16
FILAS = 32
COLUMNAS = 40
EJE = COLUMNAS // 2
DESPLAZAMIENTOS = (np.indices((FILAS, COLUMNAS)).transpose(1, 2, 0) + [0.5, 0.5 - EJE]) * CELDA


@dataclass(frozen=True)
class Estilo:
    grosor: float = 0.067
    longitud: float = 3.2
    separacion: float = 0.64
    cantidad: int = 8

    def __post_init__(self):
        if (not all(isfinite(v) and v > 0 for v in (self.grosor, self.longitud, self.separacion))
                or self.separacion < CELDA
                or not isinstance(self.cantidad, int) or self.cantidad < 1):
            raise ValueError("Las dimensiones y la cantidad deben ser válidas para la rejilla")

    @property
    def margen(self):
        return self.grosor / 2


def tramos(celdas):
    return np.flatnonzero(np.diff(np.r_[False, celdas, False])).reshape(-1, 2)


def elegir_trayecto(libres, ocupadas, alturas, comienzo):
    """Busca la ruta continua más larga sobre centros con ancho de paso."""
    centro_fila, centro_lateral = comienzo / CELDA + [0, EJE]
    centros = np.lib.stride_tricks.sliding_window_view(
        np.pad(libres, ((0, 0), (1, 1))), 3, axis=1).all(axis=2)
    saltos = abs(np.diff(alturas, axis=1)) > 0.05
    centros[:, 1:-1] &= ~(saltos[:, :-1] | saltos[:, 1:])
    costes = np.full(COLUMNAS, np.inf)
    padres = np.full((FILAS, COLUMNAS), -1, dtype=int)
    columnas = np.arange(COLUMNAS)
    ultima = fin = None
    for fila in range(max(0, int(centro_fila)), FILAS):
        if ultima is None:
            proximos = abs(columnas + 0.5 - centro_lateral) <= 1.6
            costes = np.where(centros[fila] & proximos, abs(columnas + 0.5 - centro_lateral),
                              np.inf)
            if not np.isfinite(costes).any():
                centrales = abs(columnas + 0.5 - centro_lateral) <= 0.95
                if ocupadas[fila, centrales].any() or fila - centro_fila > 17:
                    break
                continue
        else:
            relleno = np.pad(costes, 1, constant_values=np.inf)
            opciones = np.stack((relleno[1:-1], relleno[:-2] + 0.65, relleno[2:] + 0.65))
            previa = np.pad(alturas[fila - 1], 1, constant_values=np.inf)
            alturas_previas = np.stack((previa[1:-1], previa[:-2], previa[2:]))
            opciones[abs(alturas_previas - alturas[fila]) > 0.055] = np.inf
            elegido = opciones.argmin(axis=0)
            padres[fila] = columnas + np.array([0, -1, 1])[elegido]
            preferencia = 0.07 * abs(columnas + 0.5 - centro_lateral)
            costes = np.where(centros[fila], opciones[elegido, columnas] + preferencia, np.inf)
            if not np.isfinite(costes).any():
                break
        ultima, fin = fila, int(costes.argmin())
    if ultima is None:
        return []
    camino = []
    for fila in range(ultima, -1, -1):
        camino.append((fila, fin))
        fin = padres[fila, fin]
        if fin < 0:
            break
    return camino[::-1]


def trazar(entorno, origen, avance, lateral, estilo, inicio):
    """Devuelve extremos y límites confirmados de cada marca, junto con la ruta."""
    inicio_local = (inicio[:2] - origen) @ np.column_stack((avance, lateral))
    xy = origen + DESPLAZAMIENTOS[..., :1] * avance + DESPLAZAMIENTOS[..., 1:] * lateral
    estado = np.asarray(entorno.mapa.clasificar(xy, avance, CELDA, CELDA))
    alturas = np.asarray(entorno.superficie.altura(xy), dtype=float)
    if np.shape(estado) != xy.shape[:-1] or alturas.shape != xy.shape[:-1]:
        raise ValueError("El mapa y la superficie deben conservar la forma de la rejilla")
    ocupadas = estado == Celda.OCUPADA
    libres = (estado == Celda.LIBRE) & np.isfinite(alturas)
    alturas = np.where(libres, alturas, np.nan)
    camino = elegir_trayecto(libres, ocupadas, alturas, inicio_local)
    if len(camino) < 3:
        return [], []
    ruta = [xy[fila, col] for fila, col in camino]

    distancias = np.arange(estilo.separacion - CELDA / 2, FILAS * CELDA, estilo.separacion)
    filas = {int(d / CELDA + 1e-8): d for d in distancias if d > inicio_local[0]}
    marcas = []
    for fila, columna in camino:
        distancia = filas.get(fila)
        if distancia is None or len(marcas) >= estilo.cantidad:
            continue
        offset = distancia - fila * CELDA
        seguras = libres[fila].copy()
        margen = estilo.margen + 0.051
        if offset < margen and fila > 0:
            seguras &= libres[fila - 1]
        if CELDA - offset < margen and fila + 1 < FILAS:
            seguras &= libres[fila + 1]
        tramo = next(((a, b) for a, b in tramos(seguras) if a <= columna < b), None)
        if tramo is None:
            continue
        bajo, alto = tramo
        saltos = np.flatnonzero(abs(np.diff(alturas[fila, bajo:alto])) > 0.05) + bajo + 1
        bajo = max((c for c in saltos if c <= columna), default=bajo)
        alto = min((c for c in saltos if c > columna), default=alto)
        mitad = min(estilo.longitud / 2, 0.74 + 0.40 * distancia)
        medio = (columna + 0.5 - EJE) * CELDA
        margen_bajo = margen + (0.035 if bajo > 0 and ocupadas[fila, bajo - 1] else 0.0)
        margen_alto = margen + (0.035 if alto < COLUMNAS and ocupadas[fila, alto] else 0.0)
        limite_a = (bajo - EJE) * CELDA + margen_bajo
        limite_b = (alto - EJE) * CELDA - margen_alto
        a = max(limite_a, medio - mitad)
        b = min(limite_b, medio + mitad)
        if b - a < 0.12:
            continue
        huella = origen + distancia * avance + np.array([a, b])[:, None] * lateral
        centro = huella.mean(axis=0)
        if entorno.mapa.clasificar(centro, avance, estilo.grosor, b - a) != Celda.LIBRE:
            continue
        z = np.asarray(entorno.superficie.altura(huella))
        if z.shape != (2,):
            raise ValueError("La superficie debe devolver una cota por extremo")
        if np.isfinite(z).all():
            extremos = tuple((*punto, float(altura)) for punto, altura in zip(huella, z))
            marcas.append((extremos, (limite_a, limite_b)))
    return marcas, ruta

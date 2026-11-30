"""Entradas métricas del planificador, independientes del transporte y los sensores."""

from dataclasses import dataclass
from enum import IntEnum
from typing import Protocol

import numpy as np


class Celda(IntEnum):
    DESCONOCIDA = -1
    LIBRE = 0
    OCUPADA = 100


class MapaEntorno(Protocol):
    def clasificar(
        self, centros_xy: np.ndarray, avance_xy: np.ndarray, largo_m: float, ancho_m: float,
    ) -> np.ndarray:
        """Clasifica rectángulos en XY con el largo paralelo a avance y ancho perpendicular.

        OCUPADA si algún bloqueo confirmado intersecta la huella. LIBRE si toda
        la huella tiene suelo transitable confirmado. DESCONOCIDA en otro caso.
        Devuelve centros_xy.shape[:-1], incluyendo las celdas fuera del mapa.
        """
        ...


class Superficie(Protocol):
    def altura(self, xy: np.ndarray) -> np.ndarray:
        """Devuelve cotas Z en metros con forma xy.shape[:-1], o NaN donde se ignoran."""
        ...


@dataclass(frozen=True)
class Entorno:
    marco: str
    sello_s: float
    mapa: MapaEntorno
    superficie: Superficie


@dataclass(frozen=True)
class Pose:
    marco: str
    sello_s: float
    posicion: tuple[float, float, float]
    frente: tuple[float, float, float]
    valida: bool = True

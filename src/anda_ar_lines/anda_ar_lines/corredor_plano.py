"""Generador de geometría 3D en mundo para las líneas virtuales de ANDA."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import List

import numpy as np


@dataclass(frozen=True)
class EstiloLineas:
    """Parámetros geométricos de las líneas de ANDA (compatibles con Simulacion-ANDA)."""

    grosor_m: float = 0.067
    longitud_m: float = 3.2
    separacion_m: float = 0.64
    cantidad: int = 8
    inicio_m: float = 0.56
    lateral_m: float = 0.0
    elevacion_m: float = 0.0
    rumbo_deg: float = 0.0


@dataclass(frozen=True)
class LineaMundo:
    """Representación 3D inmutable de una línea virtual anclada en el marco del mundo."""

    id: int
    inicio: np.ndarray
    fin: np.ndarray
    grosor_m: float
    esquinas_mundo: np.ndarray
    opacidad: float = 1.0


def generar_lineas_mundo(estilo: EstiloLineas) -> List[LineaMundo]:
    """Genera las líneas rectangulares 3D en coordenadas constantes del mundo.

    Convención del mundo (`marker_0` sobre suelo):
    - `Z = elevacion_m` es el plano del suelo (+Z hacia arriba).
    - Con `rumbo_deg = 0`: avance en `+Y` y ancho lateral en `+X`.
    - Valores positivos de `rumbo_deg` rotan el corredor en sentido antihorario en XY.
    """
    rad = math.radians(float(estilo.rumbo_deg))
    avance = np.array([-math.sin(rad), math.cos(rad), 0.0], dtype=np.float64)
    lateral = np.array([math.cos(rad), math.sin(rad), 0.0], dtype=np.float64)
    elev = np.array([0.0, 0.0, float(estilo.elevacion_m)], dtype=np.float64)

    half_len = float(estilo.longitud_m) / 2.0
    half_g = float(estilo.grosor_m) / 2.0

    lineas: List[LineaMundo] = []
    for k in range(int(estilo.cantidad)):
        dist = float(estilo.inicio_m) + k * float(estilo.separacion_m)
        centro = dist * avance + float(estilo.lateral_m) * lateral + elev
        inicio = centro - half_len * lateral
        fin = centro + half_len * lateral
        esquinas = np.array(
            [
                inicio - half_g * avance,
                fin - half_g * avance,
                fin + half_g * avance,
                inicio + half_g * avance,
            ],
            dtype=np.float64,
        )
        lineas.append(
            LineaMundo(
                id=k,
                inicio=inicio,
                fin=fin,
                grosor_m=float(estilo.grosor_m),
                esquinas_mundo=esquinas,
                opacidad=1.0,
            )
        )
    return lineas

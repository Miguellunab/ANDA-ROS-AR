"""Estima la dirección de avance con la pose óptica y el corredor observado."""

from collections import deque
from math import cos, radians

import numpy as np


class RumboEstimado:
    def __init__(self):
        self.poses = deque()
        self.ultima_marcha = None
        self.vector_marcha = None

    def actualizar(self, origen, frente, sello, ruta):
        vista = frente[:2]
        norma = np.linalg.norm(vista)
        vista = vista / norma if norma > 1e-6 else np.zeros(2)
        xy = origen[:2].copy()
        if self.poses and not 0 < sello - self.poses[-1][0] <= 0.55:
            self.poses.clear()
            self.ultima_marcha = None
        self.poses.append((sello, xy))
        while sello - self.poses[0][0] > 0.85:
            self.poses.popleft()
        anterior, inicio = self.poses[0]
        avance = xy - inicio
        distancia = np.linalg.norm(avance)
        if sello - anterior >= 0.25 and distancia >= 0.22:
            self.vector_marcha = avance / distancia
            self.ultima_marcha = sello
        if self.ultima_marcha is not None and sello - self.ultima_marcha <= 0.75:
            return self.vector_marcha, 'desplazamiento'

        if len(ruta) >= 8 and np.linalg.norm(ruta[0] - xy) <= 2.0:
            geometria = np.mean(ruta[-3:], axis=0) - np.mean(ruta[:3], axis=0)
            largo = np.linalg.norm(geometria)
            if largo >= 0.85 and (geometria @ vista) / largo >= cos(radians(32)):
                return 0.45 * vista + 0.55 * geometria / largo, 'corredor'
        return vista, 'mirada'

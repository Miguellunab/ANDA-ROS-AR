"""API del algoritmo de marcas ancladas."""

from dataclasses import dataclass
from math import isfinite

import numpy as np

from .anclaje import Anclaje
from .corredor import Estilo
from .entorno import Entorno, Pose
from .rumbo import RumboEstimado


@dataclass(frozen=True)
class Ajustes:
    zona_muerta_deg: float = 10.0
    espera_giro_ms: float = 400.0
    entrada_ms: float = 300.0
    salida_ms: float = 380.0
    caducidad_ms: float = 350.0
    fuente_rumbo: str = "auto"

    def __post_init__(self):
        tiempos = (self.espera_giro_ms, self.entrada_ms, self.salida_ms, self.caducidad_ms)
        if (not all(isfinite(v) and v >= 0 for v in tiempos) or self.caducidad_ms == 0
                or not 0 <= self.zona_muerta_deg < 20
                or self.fuente_rumbo not in ("auto", "mirada")):
            raise ValueError("Ajustes de anclaje inválidos")


@dataclass(frozen=True)
class Linea:
    id: int
    marco: str
    extremos: tuple[tuple[float, float, float], tuple[float, float, float]]
    grosor_m: float
    opacidad: float


class MotorLineas:
    """Procesa capturas ordenadas y presenta los anclajes en el marco del mapa."""

    def __init__(self, estilo: Estilo = Estilo(), ajustes: Ajustes = Ajustes()):
        self._estilo = estilo
        self._ajustes = ajustes
        self._anclaje = Anclaje(estilo)
        self.reiniciar()

    def reiniciar(self) -> None:
        """Abre una sesión nueva. El llamador descarta observaciones de la anterior."""
        self._ultimo_sello = None
        self._invalidar()

    def _invalidar(self):
        self._anclaje.reiniciar()
        self._rumbo = RumboEstimado()
        self._vigencia = None
        self._marco = None
        self._sello_entorno = None

    def actualizar(
        self, pose: Pose, entorno: Entorno | None, presentacion_s: float | None = None,
    ) -> tuple[Linea, ...]:
        ahora = pose.sello_s if presentacion_s is None else presentacion_s
        if not isfinite(pose.sello_s) or not isfinite(ahora) or pose.sello_s > ahora:
            raise ValueError("Los sellos deben ser finitos y la pose debe preceder a su presentación")

        self._caducar(ahora)
        if self._ultimo_sello is not None and pose.sello_s <= self._ultimo_sello:
            return self.visibles(ahora)
        self._ultimo_sello = pose.sello_s

        if not pose.valida or entorno is None or not pose.marco or pose.marco != entorno.marco:
            self._invalidar()
            return ()
        if not isfinite(entorno.sello_s) or entorno.sello_s > ahora:
            self._invalidar()
            return ()
        if self._marco == pose.marco and entorno.sello_s < self._sello_entorno:
            return self.visibles(ahora)

        vigencia = min(pose.sello_s, entorno.sello_s) + self._ajustes.caducidad_ms / 1000
        posicion = np.asarray(pose.posicion, dtype=float)
        frente = np.asarray(pose.frente, dtype=float)
        if (ahora >= vigencia or posicion.shape != (3,) or frente.shape != (3,)
                or not np.isfinite(posicion).all() or not np.isfinite(frente).all()):
            self._invalidar()
            return ()
        if self._marco != pose.marco:
            self._invalidar()

        if self._ajustes.fuente_rumbo == "auto":
            frente, _ = self._rumbo.actualizar(posicion, frente, pose.sello_s, self._anclaje.ruta)
        if np.linalg.norm(frente[:2]) < 1e-6:
            if self._anclaje.trayecto is None:
                return ()
            frente = self._anclaje.trayecto.ejes[:, 0]

        self._anclaje.actualizar(entorno, posicion, frente, pose.sello_s, ahora, self._ajustes)
        self._vigencia = vigencia
        self._marco = pose.marco
        self._sello_entorno = entorno.sello_s
        return self.visibles(ahora)

    def _caducar(self, ahora):
        if self._vigencia is not None and ahora >= self._vigencia:
            self._invalidar()

    def visibles(self, ahora_s: float) -> tuple[Linea, ...]:
        """Devuelve el conjunto visible completo con la opacidad al tiempo indicado."""
        if not isfinite(ahora_s):
            raise ValueError("El tiempo de presentación debe ser finito")
        self._caducar(ahora_s)
        return tuple(Linea(id_marca, self._marco, mundo, self._estilo.grosor, opacidad)
                     for id_marca, mundo, opacidad in self._anclaje.visibles(ahora_s))

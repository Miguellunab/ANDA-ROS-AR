"""Escenarios métricos sintéticos sin nodos, cámara ni simulador en ejecución."""

from dataclasses import dataclass, replace
from math import cos, radians, sin

import numpy as np
import pytest

from anda_ar_algorithm import Ajustes, Celda, Entorno, Estilo, MotorLineas, Pose


@dataclass(frozen=True)
class MapaSintetico:
    suelo: tuple = ((-9.0, -9.0), (9.0, 9.0))
    obstaculos: tuple = ()
    huecos: tuple = ()

    def clasificar(self, centros_xy, avance_xy, largo_m, ancho_m):
        lateral = np.array([-avance_xy[1], avance_xy[0]])
        ejes = np.vstack([np.eye(2), avance_xy, lateral])
        radios = abs(ejes @ avance_xy) * largo_m / 2 + abs(ejes @ lateral) * ancho_m / 2
        inferior, superior = np.asarray(self.suelo)
        confirmado = ((centros_xy - radios[:2] >= inferior - 1e-9)
                      & (centros_xy + radios[:2] <= superior + 1e-9)).all(axis=-1)
        estado = np.where(confirmado, Celda.LIBRE, Celda.DESCONOCIDA)
        for zona, tipo in [(z, Celda.DESCONOCIDA) for z in self.huecos] + [
            (z, Celda.OCUPADA) for z in self.obstaculos
        ]:
            inferior, superior = np.asarray(zona)
            centro = (inferior + superior) / 2
            radio = abs(ejes) @ ((superior - inferior) / 2)
            interseca = (abs((centros_xy - centro) @ ejes.T) < radios + radio - 1e-9).all(axis=-1)
            estado = np.where(interseca, tipo, estado)
        return estado


@dataclass(frozen=True)
class SuperficieSintetica:
    base: float = 0.0
    pendiente_x: float = 0.0
    escalon_x: float = np.inf
    desconocida_x: float = np.inf

    def altura(self, xy):
        x = xy[..., 0]
        z = self.base + self.pendiente_x * x + 0.12 * (x >= self.escalon_x)
        return np.where(x < self.desconocida_x, z, np.nan)


def captura(t, *, x=0.0, y=0.0, rumbo=0, mapa=None, superficie=None, marco="marker_0",
            sello_entorno=None):
    angulo = radians(rumbo)
    pose = Pose(marco, t, (x, y, 1.65), (cos(angulo), sin(angulo), -0.35))
    entorno = Entorno(marco, t if sello_entorno is None else sello_entorno,
                      mapa or MapaSintetico(), superficie or SuperficieSintetica())
    return pose, entorno


def instantaneo(**ajustes):
    return MotorLineas(ajustes=Ajustes(entrada_ms=0, salida_ms=0, **ajustes))


def profundidad(lineas):
    return [linea.extremos[0][0] for linea in lineas]


def por_id(lineas):
    return {linea.id: linea.extremos for linea in lineas}


def test_geometria_y_fase_de_referencia_en_suelo_plano():
    motor = instantaneo()
    inicial = motor.actualizar(*captura(1.0))

    assert profundidad(inicial) == pytest.approx(np.arange(8) * 0.64 + 0.56)
    for linea, x in zip(inicial, profundidad(inicial)):
        mitad = min(1.6, 0.74 + 0.4 * x)
        np.testing.assert_allclose(linea.extremos, [(x, -0.08 - mitad, 0), (x, -0.08 + mitad, 0)])
        assert (linea.marco, linea.grosor_m, linea.opacidad) == ("marker_0", 0.067, 1.0)

    estable = motor.actualizar(*captura(1.1, x=0.05, y=0.012, rumbo=5))
    assert por_id(estable) == por_id(inicial)

    avanzado = motor.actualizar(*captura(1.2, x=0.70))
    assert profundidad(avanzado) == pytest.approx(np.arange(8) * 0.64 + 1.20)
    assert por_id(avanzado[:7]) == por_id(inicial[1:])

    regreso = motor.actualizar(*captura(1.3, x=0.10))
    assert profundidad(regreso) == pytest.approx(profundidad(inicial))
    assert por_id(regreso[1:]) == por_id(inicial[1:])
    assert regreso[0].id > avanzado[-1].id


def test_recentrado_lateral_preserva_fase_y_las_marcas_que_encajan():
    motor = instantaneo(fuente_rumbo="mirada")
    piso = MapaSintetico(suelo=((-9.0, -0.96), (9.0, 0.96)))
    inicial = motor.actualizar(*captura(1.0, mapa=piso))
    desplazado = motor.actualizar(*captura(1.1, y=0.67, mapa=piso))

    assert profundidad(desplazado) == pytest.approx(profundidad(inicial))
    assert set(por_id(inicial)) & set(por_id(desplazado))
    for linea in desplazado:
        if linea.id in por_id(inicial):
            assert linea.extremos == por_id(inicial)[linea.id]

    ampliado = motor.actualizar(*captura(1.2, y=1.60))
    assert profundidad(ampliado) == pytest.approx(profundidad(inicial))
    assert ampliado[0].extremos[1][1] > desplazado[0].extremos[1][1]


@pytest.mark.parametrize("rumbo", [35, 90])
def test_rumbo_en_marco_mundial_y_estilo_configurable(rumbo):
    estilo = Estilo(grosor=0.08, longitud=1.0, separacion=0.50, cantidad=4)
    motor = MotorLineas(estilo, Ajustes(entrada_ms=0, fuente_rumbo="mirada"))
    pose, entorno = captura(1.0, x=-1.0, y=2.0, rumbo=rumbo)
    avance = np.asarray(pose.frente[:2])
    lineas = motor.actualizar(pose, entorno)
    assert len(lineas) == 4
    for i, linea in enumerate(lineas):
        a, b = np.asarray(linea.extremos)[:, :2]
        assert (a - pose.posicion[:2]) @ avance == pytest.approx(0.42 + i * 0.50)
        assert (b - a) @ avance == pytest.approx(0.0)
        assert np.linalg.norm(b - a) == pytest.approx(1.0)
        assert linea.grosor_m == 0.08


def test_rumbo_auto_conserva_la_marcha_aunque_cambie_la_mirada():
    motor = instantaneo(espera_giro_ms=0)
    inicial = motor.actualizar(*captura(1.0))
    motor.actualizar(*captura(1.1, x=0.10))
    motor.actualizar(*captura(1.2, x=0.20))
    motor.actualizar(*captura(1.3, x=0.30, rumbo=90))
    resultado = motor.actualizar(*captura(1.45, x=0.48, rumbo=90))
    assert por_id(resultado) == por_id(inicial)


def test_giro_sostenido_y_fundido_con_revalidacion_del_corredor_saliente():
    motor = MotorLineas(ajustes=Ajustes(caducidad_ms=1000, fuente_rumbo="mirada"))
    assert motor.actualizar(*captura(1.0)) == ()
    inicial = motor.visibles(1.39)
    assert 0 < inicial[-1].opacidad < inicial[0].opacidad == 1.0
    inicial = motor.visibles(1.70)
    for t in (1.75, 1.85, 1.95, 2.05, 2.15):
        assert por_id(motor.actualizar(*captura(t, rumbo=90))) == por_id(inicial)

    motor.actualizar(*captura(2.25, rumbo=90))
    mezcla = motor.visibles(2.4)
    anteriores = [m for m in mezcla if m.id in por_id(inicial)]
    nuevas = [m for m in mezcla if m.id not in por_id(inicial)]
    assert anteriores and nuevas and any(0 < m.opacidad < 1 for m in anteriores)
    assert all(a[1] == pytest.approx(b[1]) for a, b in (m.extremos for m in nuevas))

    mapa = MapaSintetico(obstaculos=(((0.20, -3.0), (0.24, 3.0)),))
    resultado = motor.actualizar(*captura(2.41, rumbo=90, mapa=mapa))
    assert resultado
    assert not set(por_id(resultado)) & set(por_id(inicial))


def test_obstaculo_fino_entre_lineas_cierra_el_horizonte_y_no_recupera_mapa_antiguo():
    motor = instantaneo()
    inicial = motor.actualizar(*captura(1.0))
    mapa = MapaSintetico(obstaculos=(((1.46, -8), (1.50, 8)),))
    limitado = motor.actualizar(*captura(1.1, mapa=mapa))
    assert por_id(limitado) == por_id(inicial[:2])
    viejo = motor.actualizar(*captura(1.2, sello_entorno=1.05))
    assert por_id(viejo) == por_id(limitado)

    liberado = motor.actualizar(*captura(1.3))
    assert profundidad(liberado) == pytest.approx(profundidad(inicial))
    assert por_id(liberado[:2]) == por_id(limitado)
    assert not set(por_id(liberado[2:])) & set(por_id(inicial))


def test_obstaculo_lateral_recorta_la_marca_y_conserva_el_corredor_continuo():
    motor = instantaneo()
    inicial = motor.actualizar(*captura(1.0))
    mapa = MapaSintetico(obstaculos=(((1.12, 0.48), (1.27, 2.1)),))
    lineas = motor.actualizar(*captura(1.1, mapa=mapa))
    assert profundidad(lineas) == pytest.approx(profundidad(inicial))
    assert lineas[0].id == inicial[0].id
    assert lineas[1].id != inicial[1].id
    assert lineas[1].extremos[1][1] < 0.48


def test_desconocido_corta_corredor_y_una_zona_ciega_inicial_no_bloqueada_se_tolera():
    motor = instantaneo()
    hueco = MapaSintetico(huecos=(((1.44, -8), (1.76, 8)),))
    assert profundidad(motor.actualizar(*captura(1.0, mapa=hueco))) == pytest.approx([0.56, 1.2])

    ciego = MapaSintetico(suelo=((0.64, -1.0), (5.5, 1.0)))
    despues = motor.actualizar(*captura(1.1, mapa=ciego))
    assert profundidad(despues)[0] == pytest.approx(1.2)

    bloqueo_inicial = replace(ciego, obstaculos=(((0.22, -0.25), (0.27, 0.25)),))
    assert motor.actualizar(*captura(1.2, mapa=bloqueo_inicial)) == ()
    desconocido = replace(ciego, suelo=((6.0, -1.0), (9.0, 1.0)))
    assert motor.actualizar(*captura(1.3, mapa=desconocido)) == ()


def test_rampa_salto_y_altura_desconocida():
    motor = instantaneo()
    rampa = SuperficieSintetica(base=0.2, pendiente_x=0.10)
    inicial = motor.actualizar(*captura(1.0, superficie=rampa))
    assert len(inicial) == 8
    for linea in inicial:
        for x, _, z in linea.extremos:
            assert z == pytest.approx(0.2 + 0.10 * x)

    escalon = replace(rampa, escalon_x=1.45)
    lineas_escalon = motor.actualizar(*captura(1.1, superficie=escalon))
    assert por_id(lineas_escalon) == por_id(inicial[:2])

    invalida = replace(rampa, desconocida_x=2.05)
    antes_del_borde = motor.actualizar(*captura(1.2, superficie=invalida))
    assert profundidad(antes_del_borde) == pytest.approx([0.56, 1.20, 1.84])

    elevada = replace(rampa, base=0.28)
    nuevas = motor.actualizar(*captura(1.3, superficie=elevada))
    assert len(nuevas) == len(inicial)
    assert not set(por_id(nuevas)) & set(por_id(antes_del_borde))


def test_sellos_marco_seguimiento_y_reinicio_de_sesion():
    motor = instantaneo()
    pose, entorno = captura(1.0, sello_entorno=0.88)
    inicial = motor.actualizar(pose, entorno, presentacion_s=1.10)
    assert inicial and motor.visibles(1.22)
    assert motor.visibles(1.24) == ()
    assert motor.actualizar(pose, entorno, presentacion_s=1.24) == ()

    actual = motor.actualizar(*captura(1.25))
    assert actual[0].id > inicial[-1].id
    pose, entorno = captura(1.3)
    assert motor.actualizar(pose, replace(entorno, marco="otro")) == ()
    assert motor.actualizar(*captura(1.35))
    pose, _ = captura(1.4)
    assert motor.actualizar(replace(pose, valida=False), None) == ()
    assert motor.actualizar(*captura(1.38), presentacion_s=1.45) == ()
    nuevo_marco = motor.actualizar(*captura(1.45, x=2.0, marco="odom"))
    assert all(m.marco == "odom" for m in nuevo_marco)
    assert profundidad(nuevo_marco)[0] == pytest.approx(2.56)
    motor.reiniciar()
    assert motor.visibles(0.0) == ()
    nueva_sesion = motor.actualizar(*captura(0.0))
    assert nueva_sesion[0].id > nuevo_marco[-1].id


def test_frente_vertical_conserva_el_eje_y_revalida_con_obstaculos():
    motor = instantaneo()
    pose, entorno = captura(1.0)
    assert motor.actualizar(replace(pose, frente=(0, 0, -1)), entorno) == ()
    inicial = motor.actualizar(*captura(1.1))
    pared = MapaSintetico(obstaculos=(((1.46, -8.0), (1.50, 8.0)),))
    pose, entorno = captura(1.2, mapa=pared)
    assert por_id(motor.actualizar(replace(pose, frente=(0, 0, -1)), entorno)) == por_id(inicial[:2])

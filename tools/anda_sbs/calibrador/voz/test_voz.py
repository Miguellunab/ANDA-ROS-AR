"""En la UNO Q, sin abrir las gafas ni los perfiles."""
import math
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import asistente as a
from lectura import Gesto, respuesta, ensayo, PALABRAS


def detectar(serie):
    g = Gesto()
    eventos = []
    for i, valor in enumerate([0]*30 + serie + [0]*40):
        eje = g.recibir(i*.01, (valor, 0, 0))
        if eje:
            eventos.append(eje)
    return eventos


class Prueba(unittest.TestCase):
    def test_ida_vuelta(self):
        self.assertEqual(detectar([.6]*25+[-.6]*25), [(1.,0.,0.)])
        self.assertEqual(detectar([-.22]*70+[.22]*70), [(-1.,0.,0.)])

    def test_no_antes_de_terminar_la_voz(self):
        sensor = SimpleNamespace(datos=a.deque())
        sesion = a.Sesion(SimpleNamespace(g=sensor), False)
        sesion.ejes['si'] = (1,0,0)
        locuciones = []

        def hablar(clave):
            locuciones.append(clave)
            if clave == 'no':
                # Negación completa a ambos lados mientras aún se oye «vuelva al centro».
                serie = [0]*30 + [.8]*30 + [-.8]*60 + [.8]*30 + [0]*35
                for i, v in enumerate(serie):
                    sensor.datos.append((a.monotonic()-2.8+i*.01, (0,0,v)))

        with patch.object(sesion, 'hablar', side_effect=hablar), \
             patch.object(sesion, 'tecla', side_effect=[None]):
            sesion.preguntar('no')
        self.assertEqual(locuciones, ['no','entendido'])
        self.assertEqual(abs(sesion.ejes["no"][2]), 1.)

    def test_retorno_impreciso(self):
        self.assertEqual(detectar([.5]*40+[-.5]*21), [(1.,0.,0.)])

    def test_no_sin_pausa_en_el_centro(self):
        g = Gesto()
        serie = [-1.3]*41 + [2.5]*40 + [-2.7]*38
        eventos = [g.recibir(i*.01, (.12,.18,v)) for i,v in enumerate(serie)]
        self.assertEqual([i for i,e in enumerate(eventos) if e], [51])
        self.assertEqual(eventos[51], (0.,0.,-1.))

    def test_inclinacion_lateral(self):
        g = Gesto()
        for i,v in enumerate([1.]*30+[-1.]*30):
            self.assertIsNone(g.recibir(i*.01, (.12,v,.15)))

    def test_ruido(self):
        for serie in ([0]*500, [.5]*25, [1.5]*6+[-1.5]*6,
                      [.38*math.sin(i*.31) for i in range(500)], [.8]*100+[-.8]*100):
            self.assertFalse(detectar(serie))

    def test_corte(self):
        g = Gesto()
        for i, v in enumerate([0]*30+[.6]*25+[-.6]*25+[0]*40):
            self.assertIsNone(g.recibir(i*.01+(i>=55), (v,0,0)))

    def test_ejes(self):
        ejes = ((1,0,0),(0,1,0))
        self.assertTrue(respuesta((-1,0,0), *ejes))
        self.assertFalse(respuesta((0,1,0), *ejes))
        self.assertIsNone(respuesta((.71,.71,0), *ejes))

    def test_lectura(self):
        for _ in range(50):
            serie = ensayo()
            self.assertEqual({r for _,_,r in serie}, {True,False})
            for texto, audio, esperado in serie:
                self.assertIn(texto, PALABRAS)
                self.assertEqual(texto == audio, esperado)

    def test_cambio(self):
        fotos = []
        sesion = a.Sesion(SimpleNamespace(g=None,mostrar=fotos.append), True)
        original = a.base.cal.default()
        with patch.object(sesion, 'preguntar', side_effect=[False,True,True,True,False,True]), \
             patch.object(a,'ensayo',return_value=[('CASA','CASA',True),('PATO','PALO',False)]):
            estado = sesion.probar(original)
        self.assertEqual(estado['d']['x'],4)
        self.assertEqual(original['d']['x'],0)
        self.assertEqual(fotos[-1]['patron'],'menu')
        self.assertEqual(fotos[1]['patron'],'negro')

    def test_no_aprobar_por_decir_si(self):
        sesion = a.Sesion(SimpleNamespace(g=None,mostrar=lambda e: None), True)
        with patch.object(sesion,'preguntar',return_value=True):
            self.assertIsNone(sesion.probar(a.base.cal.default()))

    def test_letras(self):
        for p in PALABRAS:
            img = a.base.cal.render({**a.base.cal.default(),'patron':(p,36)},1080)
            self.assertTrue(img.crop((0,0,1920,1080)).getbbox())
            self.assertEqual(img.crop((0,0,1920,1080)).tobytes(),img.crop((1920,0,3840,1080)).tobytes())


if __name__ == '__main__':
    unittest.main()

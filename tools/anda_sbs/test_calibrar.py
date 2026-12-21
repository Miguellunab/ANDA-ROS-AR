import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
import calibrar as a


class Tests(unittest.TestCase):
    def test_profile(self):
        with tempfile.TemporaryDirectory() as folder, patch.object(a,'PROFILES',Path(folder)):
            s = a.default()
            for op in ['set i x -2 y 5 escala 0.95 giro 2','sumar i x 1','ojo d','guardar P1']:
                s = a.command(s,op,1080)
            self.assertEqual(s['i']['x'],-1)
            self.assertEqual(a.command(a.default(),'cargar P1',1080),s)
            self.assertEqual(a.command(s,'reset',1080),a.default())
            self.assertRaises(ValueError,a.command,s,'cargar P1',1200)

    def test_invalid(self):
        for op in ('guardar ../otro','set i x nan','set d escala 0','ojo x','sumar d y 251'):
            self.assertRaises(ValueError,a.command,a.default(),op,1080)

    def test_mono(self):
        for h in (1080,1200):
            for eye in a.EYES:
                s = a.command(a.default(),'ojo '+eye,h)
                s = a.command(s,'patron cruz',h)
                s = a.command(s,'set '+eye+' x 400 y 250 giro 18 escala 1.5',h)
                img = a.render(s,h)
                other = 1920 if eye=='i' else 0
                self.assertIsNone(img.crop((other,0,other+1920,h)).getbbox())
                self.assertEqual(img.getpixel((1920-other+1360,h//2+250)),(255,255,255))

    def test_directions(self):
        s = a.command(a.default(),'patron fusion',1080)
        s = a.command(s,'set i x -10 y 3',1080)
        img = a.render(s,1080)
        self.assertEqual(img.getpixel((900,543)),(255,255,255))
        self.assertEqual(img.getpixel((2880,490)),(255,255,255))
        self.assertEqual(img.getpixel((2830,540)),(0,0,0))

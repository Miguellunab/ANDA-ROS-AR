"""Voz del programa 3D+2D y perfiles por voz, sin gafas. ANDA_SERVICIO=carpeta con nucleo.py si no está instalada."""
import json,sys,tempfile,time,unittest
from pathlib import Path
from sonido import Sonido
import nucleo,poner_perfil
FALSO='''import sys,time
f=open(sys.argv[1],"a",buffering=1); f.write("abre\\n")
for l in sys.stdin:
    f.write(l)
    if l.startswith("fin"): time.sleep(.3); f.write("cierra\\n"); break
'''
class T(unittest.TestCase):
    def setUp(s):
        s.d=tempfile.TemporaryDirectory(); d=Path(s.d.name); (d/'voz').mkdir(); (d/'run').mkdir(); (d/'falso.py').write_text(FALSO); s.log=d/'log'; s.log.write_text('')
        s.run=d/'run'; s.lab(lines='buscando suelo')
        s.s=Sonido(nucleo.Config(lab=d,datos=d,python=sys.executable,engine='',config='',destino='',aqui=d,musica=[sys.executable,'-u',str(d/'falso.py'),str(s.log)]))
    def tearDown(s):
        s.s.callar(); s.d.cleanup()
    def lab(s,**k): (s.run/'status.json').write_text(json.dumps(k))
    def pasa(s,t,suena=True):
        f=time.monotonic()+t
        while time.monotonic()<f: s.s.tic(s.run,suena); time.sleep(.05)
    def dicho(s): return s.log.read_text().split('\n')[:-1]
    def test_sesion(s):
        s.pasa(.6); s.assertEqual(s.dicho(),['abre','decir inicio'])
        s.lab(armed=True,state='OK'); s.pasa(.6); s.assertEqual(s.dicho()[2:],['decir anclado','andar'])
        t=time.monotonic(); s.s.callar(True); s.assertLess(time.monotonic()-t,2); s.assertEqual(s.dicho()[4:],['fin fin','cierra']); s.assertIsNone(s.s.musica)
        s.lab(lines='x'); s.s.nueva(); s.pasa(.6); s.assertEqual(s.dicho()[6:],['abre','decir inicio'])
    def test_en_3d_no_suena(s):
        s.pasa(.5,False); s.assertEqual(s.dicho(),[]); s.lab(armed=True); s.pasa(.5,False); s.assertEqual(s.dicho(),[])
    def test_sin_anclar(s):
        s.pasa(.4); s.s.callar(True); s.assertIn('fin fin_sin_anclar',s.dicho())
    def test_perfil(s):
        c=Path(s.d.name)/'p'; c.mkdir(); (c/'ana.json').write_text('{"viejo":1}'); (c/'voz_1.json').write_text(json.dumps(dict(version=1,height=1080,state=dict(patron='menu',ojo='ambos'))))
        poner_perfil.poner(c/'voz_1.json','ana')
        s.assertEqual(json.loads((c/'ana.json').read_text())['state']['patron'],'espera'); s.assertEqual((c/'activo').read_text(),'ana\n')
        s.assertEqual([x.read_text() for x in (c/'anteriores').iterdir()],['{"viejo":1}']); s.assertEqual(sorted(x.name for x in c.iterdir()),['activo','ana.json','anteriores'])
if __name__=='__main__': unittest.main()

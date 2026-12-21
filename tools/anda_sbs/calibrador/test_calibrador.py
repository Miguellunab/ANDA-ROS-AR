"""En la placa: python3 -B test_calibrador.py. No toca el vídeo ni los perfiles reales."""
import os,pty,tempfile,threading,time,tty,unittest
from pathlib import Path
import calibrador as k

def pulsar(ctl,s):
    for t in k.teclas(s.encode())[0]:
        ctl.tecla(*t)

class T(unittest.TestCase):
    def setUp(self):
        self.d=tempfile.TemporaryDirectory(); k.PERFILES=Path(self.d.name)/'p'
    def tearDown(self):
        self.d.cleanup()
    def test_ajuste(self):
        x=k.Control(); pulsar(x,'i\x1b[C\x1b[C\x1b[A3\x1b[B1+.')
        self.assertEqual(x.e['i'],dict(x=10,y=15,escala=1.005,giro=.1)); self.assertEqual(x.e['d'],k.cal.default()['d'])
        pulsar(x,'b2\x1bOD'); self.assertEqual((x.e['i']['x'],x.e['d']['x']),(5,-5))
        pulsar(x,'fffu'); self.assertEqual((x.e['i']['x'],x.e['patron']),(10,'cruz'))
        pulsar(x,'i0'); self.assertEqual(x.e['i'],k.cal.default()['i'])
    def test_letras_y_menu(self):
        x=k.Control(); pulsar(x,'1lllokk\x1b[1;2C'); self.assertEqual((x.e['d']['x'],x.e['d']['y']),(4,1))
        pulsar(x,'m'); self.assertEqual(x.e['patron'],'espera'); pulsar(x,'j'); self.assertEqual(x.e['d']['x'],3)
        pulsar(x,'m'); self.assertEqual((x.e['patron'],x.e['d']['x']),('fusion',3))
        y=k.Control(); pulsar(y,'glolo\r'); self.assertEqual(y.nombre,'lolo')
    def test_tope(self):
        x=k.Control(); pulsar(x,'3'+'\x1b[C'*30); self.assertEqual(x.e['d']['x'],400); self.assertIn('Tope',x.aviso)
    def test_perfiles(self):
        x=k.Control(); pulsar(x,'\x1b[Cvgañ\x7fna q\r'); self.assertEqual(x.nombre,'ana_q'); self.assertFalse(x.pendiente())
        y=k.Control(); pulsar(y,'c1\r'); self.assertEqual(y.e,x.e); self.assertEqual(y.nombre,'ana_q')
        pulsar(y,'\x1b[Cq'); self.assertEqual(y.pide,'salir'); pulsar(y,'x'); self.assertFalse(y.fin); pulsar(y,'qs'); self.assertTrue(y.fin)
        pulsar(x,'g../mal\r'); self.assertIn('letras',x.aviso); self.assertEqual(k.lista(),['ana_q'])
        pulsar(x,'cnadie\r'); self.assertIn('No hay',x.aviso)
        self.assertEqual((k.PERFILES/'activo').read_text(),'ana_q\n')
        (k.PERFILES/'roto.json').write_text('{'); pulsar(x,'croto\r'); self.assertEqual(x.nombre,'ana_q')
    def test_partida(self):
        a,r=k.teclas(b'i\x1b['); self.assertEqual((len(a),r),(1,b'\x1b[')); self.assertEqual(k.teclas(r+b'A'),([('A',None)],b''))
    def test_bucle(self):
        """Con un terminal de verdad y una salida falsa: agrupa teclas, vigila y acaba si se corta la conexión."""
        m,s=pty.openpty(); tty.setraw(s); v=os.dup(0); o=os.dup(1); os.dup2(s,0); os.dup2(s,1)
        class F:
            vistos=[]; vig=0
            def mostrar(self,e): self.vistos.append(e['d']['x']); time.sleep(.08)
            def vigilar(self): self.vig+=1
        f=F(); sal=b''
        def leer():
            nonlocal sal
            while True:
                try: sal+=os.read(m,4096)
                except OSError: return
        def escribir():
            for _ in range(40): os.write(m,b'\x1b[C'); time.sleep(.03)
            time.sleep(2.2); os.write(m,b'qs')
        threading.Thread(target=leer,daemon=True).start(); h=threading.Thread(target=escribir); h.start()
        try: k.bucle(k.Control(),f)
        finally: os.dup2(v,0); os.dup2(o,1)
        h.join(); self.assertEqual(f.vistos[-1],200); self.assertLess(len(f.vistos),30); self.assertGreaterEqual(f.vig,1)
        self.assertIn('DERECHO',sal.decode(errors='ignore'))
    def test_aguanta(self):
        r,w=os.pipe(); os.close(r); f=os.fdopen(w,'w'); print('x'*9000,file=k.Aguanta(f),flush=True)
        try: f.close()
        except OSError: pass
    def test_salida(self):
        """Búferes DRM reales sin encender nada: ni cambio de modo ni de página."""
        from unittest.mock import patch
        enc=[]
        with patch.object(k.cambio.Pantalla,'encender',lambda s,m,im:enc.append(m.clock)),\
             patch.object(k.kms.drm,'drmModePageFlip',lambda *a:0),\
             patch.object(k.Salida,'a_sbs',lambda s,img:img),patch.object(k.cambio,'Gafas',lambda:None):
            t=k.Salida(); e=k.Control().e; img=t.empezar(e)
            self.assertEqual(img[1],k.cambio.codificar(k.cal.render(e,1080))[1])
            self.assertTrue(any(t.negro[1])); self.assertEqual(len(enc),1)
            a=time.monotonic()
            for i in range(10): e['d']['x']+=5; t.mostrar(e)
            print('ms por ajuste completo',round((time.monotonic()-a)*100))
            m,p,_=t.pan.b[1280][t.pan.n]
            self.assertEqual(k.Image.frombytes('RGB',(1280,1080),m[:p*1080],'raw','BGRX',p).tobytes(),k.cambio.codificar(k.cal.render(e,1080))[0].tobytes())
            del m; t.pan.cerrar()
unittest.main()

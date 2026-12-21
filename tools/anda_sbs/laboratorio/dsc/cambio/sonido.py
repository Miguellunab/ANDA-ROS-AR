"""Voz y metrónomo del programa 3D+2D: las mismas reglas, frases y reproductor que la app (~/anda-servicio/nucleo.py).

Sólo suena con el algoritmo en 2D, donde la señal es la de 148,5 MHz (cambio.timing2d). Con otra, el audio corta la IMU.
"""
import json,os,subprocess as sp,sys,time
from pathlib import Path
sys.path.append(os.environ.get('ANDA_SERVICIO') or str(Path.home()/'anda-servicio'))
import nucleo
import protocolo as P

class Sonido(nucleo.Servicio):
    def __init__(self,cfg=None,voz=True):    # sin BLE, sin sesiones guardadas: sólo lo que usan _musica y _voz
        self.cfg=cfg or nucleo.Config.de_la_placa()
        if not voz:                 # sólo el metrónomo
            self.cfg.voz=Path("/nonexistent")
        self.musica=self.musica_fin=self.despedida=self.parando_en=self.run=None
        self.nueva()
    def nueva(self):
        """Empieza otra sesión: vuelve a dar las instrucciones."""
        self.estado=P.LISTO; self.lab={}; self.musica_fallos,self.musica_desde=0,0.0; self.t_iniciar=time.monotonic()
        self._voz_nueva()
    def _modo_audio(self,ahora):
        return True                 # la señal la pone este programa
    def tic(self,run,suena):
        h=time.monotonic(); self.run=run
        if run:
            try:
                self.lab=json.loads((run/'status.json').read_text())
            except (OSError,ValueError):
                pass
        antes=self.estado
        self.estado=P.LISTO if not (run and suena) else P.CAMINANDO if self.lab.get('armed') else P.ANCLANDO
        if antes!=self.estado and self.estado==P.CAMINANDO:
            self.musica_fallos,self.musica_desde=0,0.0
        self._musica(h); self._voz(h)
    def callar(self,despedida=False):
        """Antes de cambiar la señal. Con despedida espera a que termine de hablar; las líneas siguen a la vista."""
        self.estado=P.LISTO
        if self.musica is None:
            return
        habla=despedida and self._hay_voz() and self._mandar('fin fin' if self.lab.get('armed') else 'fin fin_sin_anclar')
        if not habla:
            self.musica.terminate()
        for plazo,matar in ((nucleo.DESPEDIDA_S if habla else nucleo.MUSICA_CIERRE_S,self.musica.terminate),
                            (nucleo.MUSICA_CIERRE_S,lambda:self._matar(self.musica.pid)),(2,lambda:None)):
            try:
                self.musica.wait(plazo); break
            except sp.TimeoutExpired:
                matar()
        if self.musica.stdin:
            self.musica.stdin.close()
        self.musica=self.musica_fin=None

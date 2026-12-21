"""Consumo sin tocar la imagen de las gafas: motor, app y núcleo reales; líneas simuladas y sin vídeo. Gafas conectadas.

  python3 -B banco_cpu.py [SEGUNDOS] [VUELTAS] [inverso]
"""
import ctypes as c,fcntl,os,sys,time
from pathlib import Path
import programa as g
from programa import lib
from consumo import Consumo,tabla
def main():
    seg=int(sys.argv[1]) if len(sys.argv)>1 else 40; vueltas=int(sys.argv[2]) if len(sys.argv)>2 else 2
    todos=g.perfiles(); nombre=g.ultimo()
    cand=[(d/'.lock').open('w') for d in (g.AQUI,*(Path.home()/x for x in ('anda-menu-prueba','anda-calibrador','anda-voz'))) if d.exists()]
    for f in cand:
        fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
    if g.sp.call(['pgrep','-x','anda_ar_linux'],stdout=g.sp.DEVNULL)==0:
        sys.exit('ANDA está en marcha.')
    g.perfil_activo(todos.get(nombre)); real=g.Compartida(); hechos=[]
    sim=g.Compartida.__new__(g.Compartida); sim.ruta=Path('/dev/shm/anda-poligonos-sim'); sim.ruta.write_bytes(bytes(g.TAM))
    with sim.ruta.open('r+b') as f:
        sim.mem=g.mmap.mmap(f.fileno(),g.TAM)
    sim.dir=c.addressof(c.c_char.from_buffer(sim.mem)); lib.pres_junto(c.c_void_p(real.dir))
    def med():
        d=g.Medidas(); lib.pres_medidas(c.byref(d),0); return d
    m=g.Marcha(real)
    try:
        m.lanzar(nombre,165); t=time.monotonic()
        while time.monotonic()-t<15:
            m.lista(); time.sleep(.2)
        assert m.viva() and m.run,'ANDA no arrancó: mira marcha.log'
        for v in range(vueltas):
            for modo in (('2d','3d60','3d30') if (v%2==0)!=('inverso' in sys.argv) else ('3d30','3d60','2d')):      # orden invertido: que el calor no favorezca a uno
                tres=modo!='2d'; w=1280 if tres else 1920; f=[c.create_string_buffer(w*4320) for _ in 'ab']
                lib.pres_cada(2 if modo=='3d30' else 1); lib.pres_simular(c.c_void_p(sim.dir),1)
                lib.pres_iniciar(sim.dir,-1,0,0,0,*(c.addressof(x) for x in f),w*4,w*4,0,int(tres),2 if tres else 1,0)
                k=Consumo(modo,g.AQUI/'resultados',m.run,med,nombre); k.archivo=k.archivo.with_name('banco_'+k.archivo.name); k.start(); time.sleep(seg)
                k.terminar(); lib.pres_parar(); lib.pres_simular(None,0); hechos.append(k.archivo); assert m.viva(),'ANDA se cerró sola'
        print('\nTODO'); print(tabla(hechos))
    finally:
        m.cerrar(); real.cerrar(); sim.cerrar()
if __name__=='__main__':
    main()

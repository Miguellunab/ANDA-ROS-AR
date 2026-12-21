"""¿Corta el metrónomo la IMU con la señal 3D? Gafas en la mesa: cambia su imagen. Todo real salvo el anclado, que se finge.

  python3 -B mesa_audio.py PERFIL CM --modo 3d60      se maneja con las mismas teclas que el programa
Escribe en mesa_audio.log cuándo se abre el audio y cada corte de la IMU.
"""
import json,time
import programa as g,sonido
LOG=open(g.AQUI/'mesa_audio.log','w',buffering=1); T0=time.monotonic()
def nota(*a): print(f'{time.monotonic()-T0:7.2f}',*a,file=LOG)
def huecos(run):
    """El motor anota una pose cada 5 ms: un salto mayor es un corte de la IMU. Mismo reloj que AUDIO y LÍNEAS."""
    a=None; k=0
    for l in (run/'motor.jsonl').open():
        try: r=json.loads(l)
        except ValueError: continue
        if r.get('k')!='p': continue
        t=r['t']*1e-9; k+=1
        if a and t-a>.0065: print(f'{t-T0:7.2f} CORTE {1000*(t-a):.0f} ms',file=LOG)
        a=t
    nota('poses del motor:',k)
real=g.Marcha.lista
def lista(s):
    real(s)
    if s.run and not hasattr(s,'vista'): s.vista=1; nota('sesión',s.run)
    return s.lanzada and bool(s.run) and time.monotonic()-s.t>12
g.Marcha.lista=lista
tic=sonido.Sonido.tic; abierto=[None]
def tic2(s,run,suena):
    if run and (run/'status.json').exists():
        m=run/'mesa'; m.mkdir(exist_ok=True); d=json.loads((run/'status.json').read_text()); d['armed']=suena and s.viva_mesa(); (m/'status.json').write_text(json.dumps(d)); run=m
    tic(s,run,suena)
    a=s.musica is not None and s.musica.poll() is None
    if a!=abierto[0]: abierto[0]=a; nota('AUDIO','abierto' if a else 'cerrado')
sonido.Sonido.tic=tic2
sonido.Sonido.viva_mesa=lambda s: prog[0] is not None and prog[0].vivo()
prog=[None]; emp=g.Programa.empezar; par=g.Programa.parar
def empezar(s,tres): emp(s,tres); prog[0]=s; nota('LÍNEAS','3D' if tres else '2D')
def parar(s):
    if s.vivo(): nota('FIN LÍNEAS')
    par(s)
g.Programa.empezar=empezar; g.Programa.parar=parar
cer=g.Marcha.cerrar
def cerrar(s):
    cer(s)
    if s.run: huecos(s.run)
g.Marcha.cerrar=cerrar
g.main()

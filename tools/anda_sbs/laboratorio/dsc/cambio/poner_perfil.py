"""Convierte el perfil que guarda el calibrador con voz (voz_FECHA.json) en el de una persona. El anterior queda en anteriores/."""
import json,os,sys,time
from pathlib import Path
def poner(nuevo,nombre):
    nuevo=Path(nuevo); casa=nuevo.parent; final=casa/f'{nombre}.json'
    d=json.loads(nuevo.read_text()); d['state']['patron']='espera'
    if final.exists():
        (casa/'anteriores').mkdir(exist_ok=True)
        (casa/'anteriores'/f'{nombre}_{time.strftime("%Y%m%d_%H%M%S")}.json').write_text(final.read_text())
    for ruta,texto in ((final,json.dumps(d,indent=2)),(casa/'activo',nombre+'\n')):
        t=ruta.with_name('.'+ruta.name+'.tmp')
        with t.open('w') as f:
            f.write(texto); f.flush(); os.fsync(f.fileno())
        t.replace(ruta)
    nuevo.unlink()
    print(f'Perfil de {nombre} guardado.')
if __name__=='__main__':
    poner(*sys.argv[1:3])

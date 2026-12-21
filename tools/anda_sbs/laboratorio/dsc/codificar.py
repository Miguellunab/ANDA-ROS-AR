"""Codifica un PPM 3840x1080 con el modelo DSC de referencia y deja datos, PPS y CRC esperado."""
import json,os,shutil,subprocess,sys,tempfile
from pathlib import Path

AQUI=Path(__file__).resolve().parent
DSC=Path.home()/'anda-dsc'

def codificar(ppm,salida):
    ppm,salida=Path(ppm).resolve(),Path(salida).resolve()
    with tempfile.TemporaryDirectory(dir=AQUI) as tmp:
        os.symlink(DSC/'ref',f'{tmp}/ref')
        shutil.copy(DSC/'imagen.cfg',tmp)
        shutil.copy(ppm,f'{tmp}/x.ppm')
        for src,op in (('x.ppm',1),('x.dsc',2)):
            Path(tmp,'lista.txt').write_text(src+'\n')
            subprocess.run(['ref/source/dsc','-F','imagen.cfg',f'-OFUNCTION {op}'],
                           cwd=tmp,stdout=subprocess.DEVNULL,stderr=subprocess.STDOUT,check=True)
        raw=Path(tmp,'x.dsc').read_bytes()
        if raw[:4]!=b'DSCF' or len(raw)!=132+3840*1080:
            raise RuntimeError('Salida DSC inesperada')
        crc=[int(x) for x in subprocess.check_output([AQUI/'crcimg',f'{tmp}/x.out.ppm']).split()]
    salida.with_suffix('.dsc').write_bytes(raw)
    salida.with_suffix('.json').write_text(json.dumps({'crc':crc}))
    print(salida.name,crc,flush=True)

if __name__=='__main__':
    codificar(*sys.argv[1:3])

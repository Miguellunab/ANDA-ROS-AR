"""Genera PCM S24_LE estéreo sin depender de red ni de un sintetizador en la placa."""
from array import array
from pathlib import Path
from subprocess import run
import sys
import wave
from lectura import FRASES

destino = Path(sys.argv[1])
for clave, texto in FRASES.items():
    ruta = destino / (clave+'.wav')
    run(['say', '-v', 'Paulina', '-r', '145', '-o', str(ruta),
         '--file-format=WAVE', '--data-format=LEI16@48000', texto], check=True)
    with wave.open(str(ruta)) as w:
        assert (w.getnchannels(), w.getframerate(), w.getsampwidth()) == (1, 48000, 2)
        datos = array('h', w.readframes(w.getnframes()))
    assert sys.byteorder == 'little' and datos.itemsize == 2 and max(datos) > 0
    pcm = array('i', [0]*24000)
    assert pcm.itemsize == 4
    for valor in datos:
        pcm.extend((valor << 8, valor << 8))
    ruta.with_suffix('.pcm').write_bytes(pcm.tobytes())
    ruta.unlink()

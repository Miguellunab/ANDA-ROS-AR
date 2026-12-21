#!/usr/bin/env python3
"""Estímulos DP del UNO Q. Sin dependencias Python externas."""
import argparse
import math
import subprocess
import sys
import time
from array import array
from pathlib import Path

RATE = 48000
CARD = 'ArduinoImolaHPH'


def signal_frames(frequency, count, level, fade=True):
    samples = array('h')
    for i in range(count):
        ramp = min(1, i / 144, (count - i - 1) / 144) if fade else 1
        v = round(32767 * level * ramp * math.sin(2 * math.pi * frequency * i / RATE))
        samples.extend((v, v))
    if sys.byteorder != 'little':
        samples.byteswap()
    return samples.tobytes()


def blocks(args):
    total = round(args.seconds * RATE)
    if args.mode == 'archivo':
        cmd = ['ffmpeg','-nostdin','-v','error','-stream_loop','-1','-i',str(args.file),
               '-vn','-ac','2','-ar',str(RATE),'-af',f'volume={args.level}',
               '-t',str(args.seconds),'-f','s16le','pipe:1']
        with subprocess.Popen(cmd,stdout=subprocess.PIPE) as decoder:
            try:
                while total > 0:
                    data = decoder.stdout.read(min(total,4800)*4)
                    if not data:
                        raise RuntimeError('Audio incompleto')
                    total -= len(data)//4
                    yield data
            finally:
                if decoder.poll() is None:
                    decoder.terminate()
        return
    if args.mode == 'tono':
        # Frecuencia entera para repetir sin saltos de fase.
        tone = signal_frames(args.hz, RATE, args.level, fade=False)
        while total:
            n = min(total, RATE)
            yield tone[:4*n]
            total -= n
        return
    click = signal_frames(args.hz, 2400, args.level)
    k = 0
    while total:
        n = min(total, round((k+1)*60*RATE/args.bpm) - round(k*60*RATE/args.bpm))
        yield click[:4*n] + bytes(max(0, 4*n-len(click)))
        k += 1
        total -= n


def main():
    p = argparse.ArgumentParser()
    p.add_argument('mode', choices=['tono', 'metro', 'archivo'])
    p.add_argument('--seconds', type=float, default=30)
    p.add_argument('--hz', type=int, default=660)
    p.add_argument('--bpm', type=float, default=100)
    p.add_argument('--level', type=float, default=0.045)
    p.add_argument('--raw', action='store_true', help='PCM estéreo S16_LE a stdout')
    p.add_argument('--file', type=Path, help='archivo local, se repite hasta completar la duración')
    args = p.parse_args()
    if args.mode == 'archivo' and not (args.file and args.file.is_file()):
        p.error('Se requiere --file con un archivo de audio local')
    if not (0.01 <= args.seconds <= 7200 and 30 <= args.bpm <= 240
            and 100 <= args.hz <= 5000 and 0 <= args.level <= 0.2):
        p.error('Comprueba duración, bpm, frecuencia y nivel')
    if args.raw:
        for data in blocks(args):
            sys.stdout.buffer.write(data)
        return
    mixer = subprocess.check_output(['amixer','-c',CARD,'scontents'],text=True)
    routes = [s.split("'")[1] for s in mixer.split("Simple mixer control ")[1:]
              if "Mixer MultiMedia1'" in s and '[on]' in s]
    if routes != ['SEC_MI2S_RX Audio Mixer MultiMedia1']:
        sys.exit(f'Ruta inesperada, se cancela: {routes}')
    if not any(b'VITURE' in f.read_bytes() for f in Path('/sys/class/drm').glob('card*-DP-*/edid')):
        sys.exit('Falta EDID VITURE')
    status = Path('/proc/asound') / CARD / 'pcm0p/sub0/status'
    start = time.monotonic()
    with subprocess.Popen(['aplay','-q','-D','hw:'+CARD+',0','-t','raw',
                           '-f','S16_LE','-c2','-r48000','-F','20000','-B','100000'],
                          stdin=subprocess.PIPE) as pcm:
        try:
            last = 0
            for data in blocks(args):
                for offset in range(0,len(data),19200):
                    pcm.stdin.write(data[offset:offset+19200])
                    now = time.monotonic()
                    if now-last >= 0.45:
                        print(round(now-start,4), ' '.join(status.read_text().split()),flush=True)
                        last = now
            pcm.stdin.close()
            if pcm.wait(timeout=4):
                sys.exit('Error ALSA')
        finally:
            if pcm.poll() is None:
                pcm.kill()
    print('fin',time.monotonic()-start,flush=True)


if __name__ == '__main__':
    main()

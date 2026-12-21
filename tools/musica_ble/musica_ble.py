#!/usr/bin/env python3
"""Reproduce ~/ANDA/Canciones por las gafas según lo que manda la app del teléfono.

Las órdenes se leen del diario del servicio BLE (anda-ble-gatt), que ya las traduce; el servicio no se modifica:
    "#12 de AA:BB:..: genero=Rock"   "velocidad=Lenta"   PLAY   PAUSE   NEXT   PREVIOUS

Canción N = carpeta N del género; la velocidad elige la versión por sus BPM (lenta = menor, rápida = mayor, normal = la más
cercana al centro), como en ~/ANDA/appaudio.py. Cada canción se repite hasta que llegue otra orden. Sin PLAY hay silencio.
Con --metro-bpm suena el metrónomo validado (Madera) siempre que no haya música: calla con PLAY y sigue con PAUSE.
Con --voz DIR lee además por la entrada «decir CLAVE», «andar» y «fin CLAVE»: hasta «andar» no hay metrónomo ni música, mientras habla
callan los dos, y «fin» dice esa frase y cierra.
La salida es la validada en anda-audio-dp24 (S24_LE, hw directo): el PCM queda abierto y en pausa se mandan ceros.
"""
import argparse
import fcntl
import math
import os
import queue
import re
import signal
import subprocess as sp
import sys
import threading
import time
import wave
from collections import OrderedDict
from pathlib import Path

import numpy as np

RATE = 48000
CARD = "ArduinoImolaHPH"
MAX = (1 << 23) - 1
BLOQUE = 960            # 20 ms
FUNDIDO = 960           # entrada y salida de 20 ms: sin chasquidos al pausar o cambiar
NIVEL_DB = -21.0        # RMS objetivo: el jazz validado el 15-dic a ganancia 0,56
PICO = 0.60             # tope de pico tras la ganancia
METRO_NIVEL = 0.68      # metrónomo Madera de anda_audio.py, con el que se ajustó el filtro de vibración
METRO_RAMPA = (0.3, 0.52, 0.75)     # los primeros golpes entran suaves
VOZ_DB, VOZ_PICO = -17.0, 0.80      # frases del asistente: algo por encima de la música
VOZ_GRAVES_HZ = 250     # la voz se entiende igual y hace vibrar menos las gafas
VOZ_AIRE = 0.25         # s de silencio antes y después de cada frase
GRAVES_HZ = 100         # fuera lo que las gafas apenas reproducen y sí las hace vibrar
SERVICIO = "anda-ble-gatt"

GENEROS = {             # nombre en el diario BLE -> carpeta
    "Cristiana": "cristiana", "Cumbia": "cumbia", "Disco": "disco", "Electronica": "electronica", "Jazz": "jazz",
    "J-Pop": "jpop", "Metal": "metal", "Oriental": "oriental", "Orquesta": "orquesta", "Rock": "rock", "R&B": "ryb",
    "Salsa": "salsa", "Samba": "samba", "Tango": "tango", "Basica": "basic"}
VELOCIDADES = ("Lenta", "Normal", "Rapida")
POR_DEFECTO = "Basica"  # si llega PLAY sin haber elegido género
REENVIO_S = 8.0         # tras conectar, la app reenvía género y velocidad: si el género es el mismo no se reinicia la canción

ORDEN = re.compile(r"^#\d+ de \S+: (PLAY|PAUSE|NEXT|PREVIOUS|genero=.+|velocidad=.+)$")
MONOTONICO = re.compile(r"^\[\s*([\d.]+)\] \S+ [^:]+: (.*)$")      # journalctl -o short-monotonic
CONEXION = re.compile(r"^\[CONEXION\] \S+ Connected=(si|no)$")


def log(texto):
    print(time.strftime("%H:%M:%S ") + texto, flush=True)


def interpretar(linea):
    """Línea del diario -> (orden, valor) o None."""
    linea = linea.strip()
    m = CONEXION.match(linea)
    if m:
        return ("CONECTADO" if m[1] == "si" else "DESCONECTADO"), None
    m = ORDEN.match(linea)
    if not m:
        return None
    orden, _, valor = m[1].partition("=")
    return (orden, valor or None)


# ------------------------------------------------------------------ biblioteca

def bpm_de(nombre):
    """BPM del nombre: 'r1-80_24' -> 80;  '2 DISCO 80(1)' -> 80;  '1 JAZZ 100' -> 100."""
    nombre = Path(nombre).stem
    m = re.match(r"r\d+[-_](\d+)", nombre)
    if m:
        return int(m[1])
    n = re.findall(r"\d+", re.sub(r"\(.*?\)", "", nombre))
    return int(n[-1]) if n else None


def cargar_biblioteca(raiz):
    """{género: [(número, [(bpm, archivo), ...]), ...]} sin carpetas vacías."""
    biblioteca = {}
    for genero, carpeta in GENEROS.items():
        canciones = {}
        for f in sorted((Path(raiz) / carpeta).rglob("*.mp3")):
            bpm = bpm_de(f.name)
            n = re.match(r"r?(\d+)", f.name if f.parent.name == carpeta else f.parent.name)
            if f.name.startswith("._") or bpm is None or n is None:
                continue
            canciones.setdefault(int(n[1]), []).append((bpm, f))
        if canciones:
            biblioteca[genero] = [(n, sorted(v)) for n, v in sorted(canciones.items())]
    return biblioteca


def elegir_version(versiones, velocidad):
    if velocidad == "Lenta":
        return versiones[0]
    if velocidad == "Rapida":
        return versiones[-1]
    centro = (versiones[0][0] + versiones[-1][0]) / 2
    return min(versiones, key=lambda v: abs(v[0] - centro))


class Estado:
    """Qué debe sonar. Sin audio ni hilos: se prueba solo."""

    def __init__(self, biblioteca):
        self.biblioteca = biblioteca
        self.genero, self.indice, self.velocidad, self.sonando = None, 0, "Normal", False
        self.conectado_en = None

    def aplicar(self, orden, valor=None, ahora=0.0):
        """Devuelve un aviso si la orden no se puede cumplir."""
        if orden == "CONECTADO":
            self.conectado_en = ahora
        elif orden == "DESCONECTADO":
            self.conectado_en = None     # la música sigue: no se corta a quien camina porque el teléfono se aleje
        elif orden == "PLAY":
            if not self.biblioteca:
                return "no hay canciones"
            if self.genero is None:
                self.genero, self.indice = (POR_DEFECTO if POR_DEFECTO in self.biblioteca else next(iter(self.biblioteca))), 0
            self.sonando = True
        elif orden == "PAUSE":
            self.sonando = False
        elif orden in ("NEXT", "PREVIOUS"):
            if self.genero is None:
                return "no hay género elegido"
            self.indice = (self.indice + (1 if orden == "NEXT" else -1)) % len(self.biblioteca[self.genero])
        elif orden == "genero":
            if valor not in self.biblioteca:
                return f"no hay canciones de «{valor}»"
            reenvio = self.conectado_en is not None and ahora - self.conectado_en < REENVIO_S
            if not (reenvio and valor == self.genero):
                self.genero, self.indice = valor, 0
            self.conectado_en = None     # el reenvío es solo el primer género tras conectar
        elif orden == "velocidad":
            if valor not in VELOCIDADES:
                return f"velocidad desconocida: {valor}"
            self.velocidad = valor
        return None

    def pista(self, salto=0):
        """(género, número, bpm, archivo) o None."""
        if self.genero is None:
            return None
        canciones = self.biblioteca[self.genero]
        numero, versiones = canciones[(self.indice + salto) % len(canciones)]
        bpm, archivo = elegir_version(versiones, self.velocidad)
        return self.genero, numero, bpm, archivo


def estado_inicial(lineas, biblioteca, desde=0.0):
    """Estado según la app: órdenes desde la última conexión, si el teléfono sigue conectado.

    Un PLAY anterior a `desde` (reloj monotónico) conserva el género pero no hace sonar la música: era de otra sesión."""
    e = Estado(biblioteca)
    conectado = False
    for linea in lineas:
        m = MONOTONICO.match(linea)
        o = interpretar(m[2] if m else linea)
        if o is None:
            continue
        if o[0] in ("CONECTADO", "DESCONECTADO"):
            e, conectado = Estado(biblioteca), o[0] == "CONECTADO"
        else:
            e.aplicar(*o)
            if m and float(m[1]) < desde:
                e.sonando = False
    return (e, True) if conectado else (Estado(biblioteca), False)


# ------------------------------------------------------------------ audio

def recortar_bucle(x, bpm):
    """Quita el relleno del MP3 para que el bucle dure un número entero de pulsos."""
    if not bpm:
        return x
    pulso = 60 * RATE / bpm
    largo = round(round(len(x) / pulso) * pulso)
    sobra = len(x) - largo
    if largo <= 0 or not 0 < sobra <= 0.15 * RATE:
        return x
    fuerte = np.flatnonzero(np.abs(x[:sobra]).max(axis=1) > 0.002)
    inicio = int(fuerte[0]) if len(fuerte) else sobra
    return x[inicio:inicio + largo]


def preparar_pcm(x, bpm, nivel_db=NIVEL_DB):
    """float32 estéreo -> int32 con 24 bits útiles, mismo volumen percibido en todas y bucle sin chasquido."""
    x = recortar_bucle(x, bpm)
    rms, pico = float(np.sqrt(np.mean(np.square(x)))), float(np.abs(x).max())
    if pico <= 0:
        raise ValueError("pista en silencio")
    x = x * min(10 ** (nivel_db / 20) / rms, PICO / pico)
    n = min(144, len(x) // 4)            # 3 ms en la costura del bucle
    rampa = np.linspace(0, 1, n, dtype=np.float32)[:, None]
    x[:n] *= rampa
    x[-n:] *= rampa[::-1]
    return np.round(x * MAX).astype("<i4")


def decodificar(archivo, bpm, nivel_db=NIVEL_DB):
    crudo = sp.run(["nice", "-n", "10", "ffmpeg", "-nostdin", "-v", "error", "-threads", "1", "-i", str(archivo), "-vn", "-ac", "2", "-ar", str(RATE),
                    "-af", f"highpass=f={GRAVES_HZ}", "-f", "f32le", "pipe:1"], stdout=sp.PIPE, check=True, timeout=30).stdout
    x = np.frombuffer(crudo, dtype="<f4").reshape(-1, 2)
    if len(x) < RATE:
        raise ValueError("pista de menos de 1 s")
    return preparar_pcm(x, bpm, nivel_db)


def golpe(nivel=METRO_NIVEL):
    """Golpe «madera» de anda_audio.py, muestra a muestra (220 ms)."""
    n = 10560
    t = np.arange(n) / RATE
    envolvente = np.sin(math.pi / 2 * np.minimum(1, np.minimum(t / 0.004, (n - 1 - np.arange(n)) / 960))) ** 2
    fase = 2 * math.pi * 392 * t
    x = nivel * envolvente * (0.86 * np.exp(-t / 0.047) * np.sin(fase) + 0.14 * np.exp(-t / 0.022) * np.sin(fase * 2.72))
    return np.repeat(np.round(x * MAX).astype("<i4")[:, None], 2, axis=1)


class Metronomo:
    """Pulso continuo contado en muestras. Con música el compás sigue corriendo callado, así que al pausarla vuelve a tiempo."""

    def __init__(self, bpm):
        self.periodo = 60 * RATE / bpm
        self.golpes = [golpe(METRO_NIVEL * g) for g in (*METRO_RAMPA, 1.0)]
        self.pos = self.k = self.dados = 0      # muestra actual, próximo golpe, golpes que han sonado
        self.cola = np.zeros((0, 2), dtype="<i4")

    def sumar(self, bloque, callado):
        n = len(bloque)
        largo = max(n, len(self.cola))
        while (inicio := round(self.k * self.periodo) - self.pos) < n:
            self.k += 1
            if not callado:
                g = self.golpes[min(self.dados, len(self.golpes) - 1)]
                self.dados += 1
                largo = max(largo, inicio + len(g))
                self.cola = np.concatenate([self.cola, np.zeros((largo - len(self.cola), 2), dtype="<i4")])
                self.cola[inicio:inicio + len(g)] += g
        self.pos += n
        ahora, self.cola = self.cola[:n], self.cola[n:]
        if not len(ahora):
            return bloque
        suma = bloque.copy()
        suma[:len(ahora)] += ahora              # un golpe ya empezado termina aunque entre la música
        return np.clip(suma, -MAX, MAX).astype("<i4")


def cargar_voz(archivo):
    """WAV mono de 48 kHz y 16 bits -> int32 mono, sin graves, con el mismo volumen en todas las frases."""
    with wave.open(str(archivo)) as w:
        if (w.getnchannels(), w.getframerate(), w.getsampwidth()) != (1, RATE, 2):
            raise ValueError("la frase debe ser mono, 48 kHz y 16 bits")
        x = np.frombuffer(w.readframes(w.getnframes()), dtype="<i2") / 32768.0
    largo = 1 << (len(x) + RATE // 10).bit_length()
    f = np.fft.rfftfreq(largo, 1 / RATE)
    x = np.fft.irfft(np.fft.rfft(x, largo) / np.sqrt(1 + (VOZ_GRAVES_HZ / np.maximum(f, 1e-3)) ** 8), largo)[:len(x)]
    pico = float(np.abs(x).max()) if len(x) else 0.0
    if pico <= 0:
        raise ValueError("frase en silencio")
    habla = x[np.abs(x) > 0.05 * pico]           # las pausas no cuentan para el volumen
    x = x * min(10 ** (VOZ_DB / 20) / float(np.sqrt(np.mean(habla ** 2))), VOZ_PICO / pico)
    n = min(480, len(x) // 4)
    x[:n] *= np.linspace(0, 1, n)
    x[-n:] *= np.linspace(1, 0, n)
    aire = np.zeros(int(VOZ_AIRE * RATE))
    return np.round(np.concatenate([aire, x, aire]) * MAX).astype("<i4")


class Mezclador:
    """Entrega bloques sin cortes. poner(), sonar() y decir() se llaman desde otro hilo."""

    def __init__(self, metronomo=None, andando=True):
        self.metronomo = metronomo
        self.andando = andando               # False: solo voz, sin metrónomo ni música
        self.frases, self.frase, self.vpos, self.cortar = [], None, 0, False
        self.cerrojo = threading.Lock()
        self.actual = self.siguiente = None
        self.pos, self.sonando, self.ganancia = 0, False, 0.0

    def poner(self, pcm):
        with self.cerrojo:
            if pcm is not self.actual:
                self.siguiente = pcm

    def sonar(self, si):
        with self.cerrojo:
            self.sonando = si

    def decir(self, pcm, ya=False):
        """La frase nueva espera a que acabe la que suena y sustituye a las que esperaban; con ya=True, la corta."""
        with self.cerrojo:
            self.frases, self.cortar = [pcm], ya and self.frase is not None

    def andar(self):
        with self.cerrojo:
            self.andando = True

    @property
    def hablando(self):
        return self.frase is not None or bool(self.frases)

    def bloque(self, n=BLOQUE):
        x = self._musica(n)
        if self.metronomo is not None:
            with self.cerrojo:               # mientras se carga la canción sigue el metrónomo
                callado = (not self.andando or self.hablando or self.ganancia > 0
                           or (self.sonando and (self.actual is not None or self.siguiente is not None)))
            x = self.metronomo.sumar(x, callado)
        return self._voz(x, n)

    def _voz(self, x, n):
        with self.cerrojo:
            if self.frase is None:
                if not self.frases:
                    return x
                self.frase, self.vpos = self.frases.pop(0), 0
            trozo = self.frase[self.vpos:self.vpos + n]
            self.vpos += n
            if self.cortar:
                trozo = trozo * np.linspace(1, 0, len(trozo))
            if self.cortar or self.vpos >= len(self.frase):
                self.frase, self.cortar = None, False
        suma = x.astype("<i8")
        suma[:len(trozo)] += np.round(trozo).astype("<i8")[:, None]
        return np.clip(suma, -MAX, MAX).astype("<i4")

    def _musica(self, n):
        with self.cerrojo:
            if self.siguiente is not None and (self.ganancia == 0 or self.actual is None):
                self.actual, self.siguiente, self.pos = self.siguiente, None, 0
            meta = 1.0 if self.sonando and self.andando and not self.hablando and self.actual is not None and self.siguiente is None else 0.0
            g0, pcm, pos = self.ganancia, self.actual, self.pos
            if pcm is None or (g0 == 0 and meta == 0):
                return np.zeros((n, 2), dtype="<i4")
            paso = n / FUNDIDO
            g1 = min(1.0, g0 + paso) if meta > g0 else max(0.0, g0 - paso) if meta < g0 else g0
            self.ganancia, self.pos = g1, (pos + n) % len(pcm)
        trozo = np.take(pcm, range(pos, pos + n), axis=0, mode="wrap") if pos + n > len(pcm) else pcm[pos:pos + n]
        if g0 == g1 == 1.0:
            return trozo
        return np.round(trozo * np.linspace(g0, g1, n, dtype=np.float64)[:, None]).astype("<i4")


class Reproductor:
    """Aplica órdenes en un hilo propio (decodificar tarda) mientras el mezclador sigue sonando."""

    def __init__(self, estado, nivel_db=NIVEL_DB, decodifica=decodificar, metronomo=None, andando=True):
        self.estado, self.nivel_db, self.decodifica = estado, nivel_db, decodifica
        self.mezclador, self.cache, self.cola, self.ultima = Mezclador(metronomo, andando), OrderedDict(), queue.Queue(), None

    def pcm(self, pista):
        _, _, bpm, archivo = pista
        if archivo not in self.cache:
            self.cache[archivo] = self.decodifica(archivo, bpm, self.nivel_db)
        self.cache.move_to_end(archivo)
        while len(self.cache) > 4:       # ~9 MB cada una
            self.cache.popitem(last=False)
        return self.cache[archivo]

    def actualizar(self):
        e, pista = self.estado, self.estado.pista()
        if pista is None:
            return
        if e.sonando and pista != self.ultima:
            try:
                self.mezclador.poner(self.pcm(pista))
            except Exception as err:     # un archivo malo no tumba la sesión
                self.mezclador.sonar(False)
                self.ultima = None
                log(f"AVISO: no se pudo abrir {pista[3].name}: {err}")
                return
            self.ultima = pista
        self.mezclador.sonar(e.sonando)

    def describir(self):
        p = self.estado.pista()
        if p is None:
            return "en silencio, sin género elegido"
        return f"{'SUENA' if self.estado.sonando else 'en pausa'}: {p[0]} · canción {p[1]} · {self.estado.velocidad.lower()} · {p[2]} BPM · {p[3].name}"

    def atender(self, orden, valor, ahora):
        aviso = self.estado.aplicar(orden, valor, ahora)
        texto = orden if valor is None else f"{orden}={valor}"
        if orden in ("CONECTADO", "DESCONECTADO"):
            log(f"teléfono {orden.lower()}")
            return
        # Si ya esperan más órdenes (varios NEXT seguidos) solo se carga la última canción.
        if self.cola.empty():
            self.actualizar()
        log(f"{texto} -> {aviso or self.describir()}")

    def hilo(self):
        while True:
            self.atender(*self.cola.get())
            if self.cola.empty() and self.estado.sonando:
                try:
                    self.pcm(self.estado.pista(1))   # la siguiente, lista
                except Exception:
                    pass


# ------------------------------------------------------------------ entrada y salida

def diario(*extra, formato="cat"):
    return ["journalctl", "--user", "-u", SERVICIO, "-o", formato, "--no-pager", *extra]


def seguir(reproductor, proc, al_cerrar):
    for linea in proc.stdout:
        o = interpretar(linea)
        if o:
            reproductor.cola.put((*o, time.monotonic()))
    al_cerrar()


def asistente(lineas, mezclador, carpeta, al_terminar):
    """Órdenes del servicio: «decir CLAVE», «andar» y «fin CLAVE». Una frase que falta se registra y no detiene nada."""
    for linea in lineas:
        orden, _, clave = linea.strip().partition(" ")
        if orden == "andar":
            mezclador.andar()
        elif orden in ("decir", "fin"):
            try:
                mezclador.decir(cargar_voz(Path(carpeta) / f"{clave}.wav"), ya=orden == "fin")
                log(f"voz: {clave}")
            except (OSError, ValueError, EOFError, wave.Error) as e:
                log(f"AVISO: no se pudo decir «{clave}»: {e}")
            if orden == "fin":
                while mezclador.hablando:
                    time.sleep(0.02)
                al_terminar()
                return


def comprobar_salida():
    """Las mismas comprobaciones que anda_audio.py: no abrir el PCM si la ruta o las gafas no son las validadas."""
    mixer = sp.check_output(["amixer", "-c", CARD, "scontents"], text=True)
    rutas = [s.split("'")[1] for s in mixer.split("Simple mixer control ")[1:] if "Mixer MultiMedia1'" in s and "[on]" in s]
    if rutas != ["SEC_MI2S_RX Audio Mixer MultiMedia1"]:
        sys.exit(f"Ruta de audio inesperada {rutas}")
    if not any(b"VITURE" in f.read_bytes() for f in Path("/sys/class/drm").glob("card*-DP-*/edid")):
        sys.exit("No se ven las gafas VITURE por DP")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    p.add_argument("--canciones", type=Path, default=Path.home() / "ANDA/Canciones")
    p.add_argument("--nivel-db", type=float, default=NIVEL_DB, help="RMS objetivo, -40 a -12 (%(default)s)")
    p.add_argument("--metro-bpm", type=float, default=0, help="metrónomo cuando no hay música, 30 a 240 (0: sin metrónomo)")
    p.add_argument("--desde", type=float, default=0, help="segundos monotónicos: un PLAY anterior no hace sonar la música")
    p.add_argument("--voz", type=Path, help="carpeta con las frases del asistente; las órdenes llegan por la entrada")
    p.add_argument("--seco", action="store_true", help="ensayo: sin abrir la salida de audio")
    p.add_argument("--ordenes", type=Path, help="leer las órdenes de un archivo o tubería en vez del diario BLE")
    p.add_argument("--lista", action="store_true", help="mostrar la biblioteca y salir")
    a = p.parse_args()
    if not -40 <= a.nivel_db <= -12:
        p.error("--nivel-db entre -40 y -12")
    if a.metro_bpm and not 30 <= a.metro_bpm <= 240:
        p.error("--metro-bpm entre 30 y 240")
    biblioteca = cargar_biblioteca(a.canciones)
    if not biblioteca and not a.metro_bpm:
        sys.exit(f"No hay canciones en {a.canciones}")
    if a.lista:
        for g, canciones in biblioteca.items():
            print(f"{g:12s}", "  ".join(f"{n}:" + "/".join(str(elegir_version(v, s)[0]) for s in VELOCIDADES) for n, v in canciones))
        return
    if not a.seco:
        comprobar_salida()

    fin = threading.Event()
    for s in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):
        signal.signal(s, lambda *_: fin.set())

    estado, conectado = Estado(biblioteca), False
    if a.ordenes:
        fuente = sp.Popen(["cat", str(a.ordenes)], stdout=sp.PIPE, text=True)
    else:
        # Primero se abre el seguimiento y luego se lee lo anterior; el cursor evita perder o repetir órdenes entre ambos.
        previo = sp.run(diario("-b", "--show-cursor", formato="short-monotonic"), capture_output=True, text=True, timeout=20).stdout.splitlines()
        cursor = previo.pop().removeprefix("-- cursor: ") if previo and previo[-1].startswith("-- cursor: ") else None
        estado, conectado = estado_inicial(previo, biblioteca, a.desde)
        fuente = sp.Popen(diario("-f", *(["--after-cursor", cursor, "-n", "all"] if cursor else ["-n", "0"])), stdout=sp.PIPE, text=True)
    r = Reproductor(estado, a.nivel_db, metronomo=Metronomo(a.metro_bpm) if a.metro_bpm else None, andando=a.voz is None)
    if a.voz:
        threading.Thread(target=asistente, args=(sys.stdin, r.mezclador, a.voz, fin.set), daemon=True).start()
    if not a.metro_bpm:
        r.actualizar()
    else:
        if estado.sonando:               # la carga el hilo de órdenes: no retrasa el metrónomo
            r.cola.put(("PLAY", None, time.monotonic()))
        log(f"metrónomo a {a.metro_bpm:g} BPM cuando no hay música")
    log(f"listo: {sum(len(c) for c in biblioteca.values())} canciones, teléfono {'conectado' if conectado else 'sin conectar'}; {r.describir()}")
    threading.Thread(target=r.hilo, daemon=True).start()

    def cerrada():
        if a.ordenes:                    # ensayo: termina cuando se atiendan todas
            while not r.cola.empty():
                time.sleep(0.05)
            time.sleep(1)
        elif not fin.is_set():
            log("ERROR: se cortó la lectura del diario BLE")
        fin.set()
    threading.Thread(target=seguir, args=(r, fuente, cerrada), daemon=True).start()

    pcm = None
    if not a.seco:
        pcm = sp.Popen(["aplay", "-q", "-D", f"hw:{CARD},0", "-t", "raw", "-f", "S24_LE", "-c2", f"-r{RATE}", "-F20000", "-B100000"],
                       stdin=sp.PIPE, start_new_session=True)
        fcntl.fcntl(pcm.stdin, 1031, 32768)   # F_SETPIPE_SZ: 85 ms, para que PAUSE se note enseguida
    codigo = 0
    try:
        while not fin.is_set():
            b = r.mezclador.bloque()
            if pcm is None:
                time.sleep(BLOQUE / RATE)
            else:
                pcm.stdin.write(b.tobytes())
        if pcm is not None:                   # apagado suave
            r.mezclador.sonar(False)
            for _ in range(3):
                pcm.stdin.write(r.mezclador.bloque().tobytes())
            pcm.stdin.close()
            pcm.wait(timeout=3)
    except (BrokenPipeError, sp.TimeoutExpired):
        log("ERROR: se cerró la salida de audio")
        codigo = 1
    finally:
        fuente.terminate()
        if pcm is not None and pcm.poll() is None:
            pcm.kill()
    log("fin")
    sys.stdout.flush()
    os._exit(codigo)


if __name__ == "__main__":
    main()

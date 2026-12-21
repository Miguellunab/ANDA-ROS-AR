"""Núcleo del servicio ANDA: una máquina de estados que recibe órdenes y maneja la sesión. Sin BLE ni D-Bus: se prueba solo.

Todo ocurre en un hilo: recibir() y tick() nunca esperan. Lo lento (ANDA, resumen, Drive) son procesos aparte que tick() vigila.
"""
from collections import deque
from dataclasses import dataclass, field
import json
import os
from pathlib import Path
import re
import shutil
import signal
import socket
import subprocess as sp
import time

import protocolo as P

PARADA_S = 20.0            # después se cierra a la fuerza
RESUMEN_S, RESUMEN_S_MB = 60.0, 1.0     # tope del resumen: fijo más lo que pide el tamaño (~170 MB por hora)
MIN_INICIAR_MB, MIN_SEGUIR_MB = 400, 200  # disco libre para empezar y para no cerrar la sesión (~300 MB por hora)
RESTA_OJOS_CM = 7          # como en anda-oficina: de la coronilla al ojo
MUSICA_INTENTOS, MUSICA_ESPERA_S, MUSICA_CIERRE_S = 3, 4.0, 3.0
DESPEDIDA_S = 7.0          # lo que se espera a la despedida antes de apagar las gafas (sin ellas no hay sonido)
MODO_AUDIO_S = 6.0         # espera al aviso de cta.c antes de renunciar al sonido
VOZ_POSE_S = 2.5           # el motor se inicializa en silencio: la primera frase espera a que haya pose, como mucho esto
VOZ_CADA_S, VOZ_LENTA_S, VOZ_SEGUIDAS = 12.0, 30.0, 5   # avisos mientras no ancla
PERDIDO_S, PERDIDO_CADA_S, VUELTO_S = 1.5, 15.0, 1.0
REINTENTO_S = (30, 60, 120, 300, 600)
RED = ["--contimeout", "15s", "--timeout", "60s", "--retries", "1", "--low-level-retries", "2"]


def log(texto):
    print(texto, flush=True)


def leer_env(ruta):
    datos = {}
    for linea in Path(ruta).read_text(encoding="utf-8").splitlines():
        m = re.match(r"^([A-Z_]+)=\"?([^\"#]*)\"?\s*$", linea)
        if m:
            datos[m[1]] = m[2].strip()
    return datos


@dataclass
class Config:
    lab: Path                    # ~/ANDA-LAB (solo lectura)
    datos: Path                  # sesiones/ y salida/ del servicio
    python: str
    engine: str
    config: str
    destino: str                 # carpeta de Drive que hace de base de datos
    zona: str = "America/Bogota"
    aqui: Path = field(default_factory=lambda: Path(__file__).resolve().parent)
    trabajador: list = None      # sustituibles en las pruebas
    resumen: list = None
    musica: list = None          # reproductor de metrónomo y canciones; lista vacía = sin sonido
    voz: Path = None             # carpeta con las frases del asistente; si no existe, sin voz
    metro_bpm: int = 50          # suena siempre que no haya música
    rclone: str = "rclone"
    usb: str = "/sys/bus/usb/devices"
    proc: str = "/proc"
    puerto_ctrl: int = 50054

    def __post_init__(self):
        self.trabajador = self.trabajador or [self.python, str(self.aqui / "trabajador.py")]
        self.resumen = self.resumen or [self.python, str(self.aqui / "gait_session.py")]
        if self.musica is None:
            self.musica = ["/usr/bin/python3", "-u", str(self.aqui / "musica_ble.py")]
        self.voz = self.voz or self.aqui / "voz"

    @classmethod
    def de_la_placa(cls):
        lab = Path.home() / "ANDA-LAB"
        e = leer_env(lab / "lab.env")
        return cls(lab=lab, datos=Path.home() / "anda-servicio/datos", python=e["PYTHON_BIN"], engine=e["ENGINE"], config=e["CONFIG"],
                   destino=e["DRIVE_DEST"].rstrip("/") + "/app-db", zona=e.get("ZONA", "America/Bogota"))


class Servicio:
    def __init__(self, cfg, avisar=lambda trama: None, reloj=time.monotonic):
        self.cfg, self.avisar, self.reloj = cfg, avisar, reloj
        self.estado = P.PREPARANDO
        self.error = P.OK
        self.trab = self.resumen = self.subida = None
        self.trab_listo = False
        self.buzon = b""
        self.pedida = None           # arranque aceptado que espera a que ANDA termine de cargar
        self.run = None
        self.parando_en = None
        self.final = P.OK            # con qué termina la sesión en curso
        self.lab = {}
        self.t_ancla = None
        self.avisado = (None, -1e9)
        self.fallos_trab, self.no_antes = 0, 0.0
        self.t_iniciar = 0.0
        self.musica, self.musica_fin, self.musica_fallos, self.musica_desde = None, None, 0, 0.0
        self.despedida = None        # hasta cuándo se espera a que termine de despedirse
        self._voz_nueva()
        self.intento, self.subir_desde = 0, 0.0
        self.sesiones = cfg.datos / "sesiones"
        self.pend = cfg.datos / "salida/pendientes"
        for d in (self.sesiones, self.pend):
            d.mkdir(parents=True, exist_ok=True)
        self.contador = cfg.datos / "salida/contador"
        self.f_resultado = cfg.datos / "salida/resultado.json"
        try:
            self.sesion = int(self.contador.read_text())
        except (OSError, ValueError):
            self.sesion = 0
        self.resultado = (0, 0)      # (duración, pasos) de la última sesión; se conserva hasta el siguiente INICIAR
        try:
            r = json.loads(self.f_resultado.read_text())
            if r["sesion"] == self.sesion:
                self.resultado = (int(r["duracion_s"]), int(r["pasos"]))
        except (OSError, ValueError, KeyError, TypeError):
            pass
        # Sesiones que un apagón dejó sin resumen: se resumen ahora. La última, primero y antes de aceptar otra, porque la app espera su resultado.
        self.cola = deque(sorted((d for d in self.sesiones.iterdir() if d.is_dir() and not (self.pend / f"{d.name}.json").exists()),
                                 key=lambda d: (self._numero(d) == self.sesion, d.name), reverse=True))
        if self.cola and self._numero(self.cola[0]) == self.sesion:
            self.estado = P.GUARDANDO
        self._cargar()

    # ------------------------------------------------------------ órdenes
    def recibir(self, trama, origen="?"):
        """Atiende una orden y devuelve el estado que queda. Repetir una orden no hace daño. Nunca lanza."""
        trama = bytes(trama)
        codigo, datos = trama[0] if trama else None, trama[1:]
        try:
            resultado = {P.INICIAR: self._iniciar, P.PARAR: self._parar, P.RECENTRAR: self._recentrar,
                         P.ESTADO: lambda d: P.OK}.get(codigo, lambda d: P.ORDEN_DESCONOCIDA)(datos)
        except Exception as e:   # una orden rara no tumba una sesión en marcha
            log(f"[ERROR] orden {trama.hex(' ')}: {e!r}")
            resultado = P.FALLO_INTERNO
        if codigo != P.ESTADO:
            log(f"[ORDEN] {trama[:20].hex(' ')} ({P.ORDENES.get(codigo, '?')}) de {origen}: {P.RESULTADOS[resultado]}")
        if resultado in (P.OK, P.YA_ESTABA):
            return self.trama_estado()
        if codigo == P.INICIAR:
            self.error = resultado
        return self.trama_estado(resultado)

    def _iniciar(self, datos):
        if self.parando_en is not None or self.estado == P.GUARDANDO:
            return P.AHORA_NO
        if self.estado in (P.INICIANDO, P.ANCLANDO, P.CAMINANDO):
            return P.YA_ESTABA
        p = P.leer_iniciar(datos)
        if p is None:
            return P.DATOS_NO_VALIDOS
        if not self.hay_gafas():
            return P.SIN_GAFAS
        if self.ocupadas():
            return P.GAFAS_OCUPADAS
        if self.libre_mb() < MIN_INICIAR_MB:
            return P.SIN_ESPACIO
        for tarea in (self.subida, self.resumen):    # nada pesado durante una sesión; se retoma al terminar
            if tarea:
                tarea[0].terminate()
        estatura, perfil = p
        self.sesion = self.sesion % 0xFFFF + 1
        self._escribir(self.contador, str(self.sesion))
        self._publicar(0, 0)
        self.error = self.final = P.OK
        self.lab, self.run, self.t_ancla = {}, None, None
        self.pedida = (estatura, perfil or "app")
        self.t_iniciar = self.reloj()
        self._voz_nueva()
        self._poner(P.INICIANDO)
        self._lanzar()
        return P.OK

    def _parar(self, _datos):
        if self.estado in (P.PREPARANDO, P.LISTO, P.GUARDANDO) or self.parando_en is not None:
            return P.YA_ESTABA
        self._terminar(P.OK)
        return P.OK

    def _recentrar(self, _datos):
        if self.estado not in (P.ANCLANDO, P.CAMINANDO) or self.parando_en is not None:
            return P.AHORA_NO
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.sendto(b'{"cmd":"recenter"}', ("127.0.0.1", self.cfg.puerto_ctrl))
        return P.OK

    # ------------------------------------------------------------ comprobaciones
    def hay_gafas(self):
        for f in Path(self.cfg.usb).glob("*/idVendor"):
            try:
                if f.read_text().strip() == "35ca":
                    return True
            except OSError:
                pass
        return False

    def libre_mb(self):
        return shutil.disk_usage(self.cfg.datos).free >> 20

    def ocupadas(self):
        """Otro programa (anda-go, anda-lab, volumen.py) usa las gafas."""
        propio = self.trab.pid if self.trab else 0
        for d in Path(self.cfg.proc).glob("[0-9]*"):
            try:
                if int(d.name) != propio and re.search(rb"anda_ar_linux|anda_viture_hw|anda_engine|anda_ar_v03\.lab_run|volumen\.py", (d / "cmdline").read_bytes()):
                    return True
            except OSError:
                pass
        return False

    # ------------------------------------------------------------ proceso de ANDA
    def _cargar(self):
        fuentes = self.cfg.lab / "app/src"
        env = dict(os.environ, TZ=self.cfg.zona, PYTHONUNBUFFERED="1",
                   PYTHONPATH=":".join(str(fuentes / p) for p in ("anda_ar_v03", "anda_ar_v02", "anda_ar_lines", "anda_ar_perception")))
        self.buzon, self.trab_listo = b"", False
        self.trab = sp.Popen(self.cfg.trabajador, stdin=sp.PIPE, stdout=sp.PIPE, env=env, start_new_session=True)
        os.set_blocking(self.trab.stdout.fileno(), False)

    def _lanzar(self):
        if not (self.pedida and self.trab and self.trab_listo):
            return
        (estatura, perfil), self.pedida = self.pedida, None
        lab, ojos = self.cfg.lab, f"{(estatura - RESTA_OJOS_CM) / 100:.2f}"
        configs = [*sorted(lab.glob("cfg/*.yaml")), *sorted(lab.glob("app/config/v036/*.yaml")), lab / "lab.env", lab / "VERSION", lab / "SHA256SUMS"]
        version = (lab / "VERSION").read_text().strip() if (lab / "VERSION").is_file() else ""
        orden = {"sesiones": str(self.sesiones), "perfil": perfil, "prueba": "app", "configs": [str(c) for c in configs],
                 "datos": {"ojos_m": ojos, "version": version, "origen": "anda-servicio", "sesion_app": self.sesion},
                 "args": ["--native", str(self.cfg.aqui / "native.sh"), "--tap", str(lab / "bin/anda_tap"), "--engine", self.cfg.engine,
                          "--config", self.cfg.config, "--eye-height", ojos, "--no-record"]}
        try:
            self.trab.stdin.write(json.dumps(orden).encode() + b"\n")
            self.trab.stdin.flush()
        except OSError:
            pass                     # murió justo ahora: lo recoge _vigilar

    def _terminar(self, motivo):
        self.final = motivo
        if self.pedida:              # aún no había arrancado nada
            self.pedida, self.error = None, motivo
            self._poner(P.LISTO if self.trab_listo else P.PREPARANDO)
            return
        self.parando_en = self.reloj()
        if self.run is not None and self.t_ancla is not None:
            self._escribir(self.run / "fin.txt", f"{time.monotonic():.3f}\n")     # la despedida no cuenta en el resumen
        if self._hay_voz() and self._mandar("fin fin" if self.t_ancla is not None else "fin fin_sin_anclar"):
            self.despedida = self.parando_en + DESPEDIDA_S
            return
        self._musica(self.parando_en)        # que calle ya, antes de que se cierren las gafas
        self.trab.send_signal(signal.SIGINT)

    def _matar(self, raiz):
        """La app de las gafas y aplay viven en su propia sesión de procesos: se mata con todos sus descendientes."""
        padres = {}
        for d in Path(self.cfg.proc).glob("[0-9]*"):
            try:
                s = (d / "stat").read_text()
                padres[int(d.name)] = int(s[s.rindex(")") + 2:].split()[1])
            except (OSError, ValueError):
                pass
        todos = {raiz}
        while True:
            mas = {h for h, p in padres.items() if p in todos} - todos
            if not mas:
                break
            todos |= mas
        for pid in todos:
            try:
                os.kill(pid, signal.SIGKILL)
            except OSError:
                pass

    def _vigilar(self, ahora):
        if self.trab is None:
            if ahora >= self.no_antes:
                self._cargar()
            return
        murio = self.trab.poll() is not None      # antes de leer: así no se pierde lo último que escribió
        try:
            self.buzon += self.trab.stdout.read() or b""
        except OSError:
            pass
        *lineas, self.buzon = self.buzon.split(b"\n")
        for linea in lineas:
            try:
                m = json.loads(linea)
            except ValueError:
                continue
            if m.get("listo"):
                self.trab_listo, self.fallos_trab = True, 0
                if self.error == P.FALLO_INTERNO:
                    self.error = P.OK
                if self.estado == P.PREPARANDO:
                    self._poner(P.LISTO)
                self._lanzar()
            if m.get("run"):
                self.run = Path(m["run"])
        if not murio:
            if self.parando_en is not None and ahora - self.parando_en > PARADA_S:
                log("[ANDA] no cierra: se fuerza")
                self._matar(self.trab.pid)
                self.parando_en = ahora
            return
        # El proceso terminó.
        rc = self.trab.returncode
        for tubo in (self.trab.stdin, self.trab.stdout):
            try:
                tubo.close()
            except OSError:
                pass
        self.trab = None
        en_sesion = self.estado in (P.INICIANDO, P.ANCLANDO, P.CAMINANDO)
        if not self.trab_listo:
            self.fallos_trab += 1
        self.no_antes = ahora + min(30, 2 * self.fallos_trab)
        if en_sesion:
            if self.parando_en is None:
                self.final = P.ANDA_SE_CERRO
                log(f"[ANDA] se cerró sola (código {rc})")
            self.error, self.parando_en, self.pedida = self.final, None, None
            if self.run is not None:
                self.cola.appendleft(self.run)
                self._poner(P.GUARDANDO)
            else:
                self._poner(P.PREPARANDO)
        else:
            if self.estado != P.GUARDANDO:       # guardando, el que termina es _resumir
                self._poner(P.PREPARANDO)
            if not self.trab_listo and self.fallos_trab >= 3:
                self.error = P.FALLO_INTERNO
        self.trab_listo = False

    def _fase(self, ahora):
        if self.run is not None:
            try:
                self.lab = json.loads((self.run / "status.json").read_text())
            except (OSError, ValueError):
                pass
        if self.parando_en is not None or self.estado not in (P.INICIANDO, P.ANCLANDO, P.CAMINANDO):
            return
        if self.lab.get("armed") and self.t_ancla is None:
            self.t_ancla = ahora
            self.musica_fallos, self.musica_desde = 0, 0.0    # los fallos de la voz al anclar no dejan sin metrónomo
            self._poner(P.CAMINANDO)
        elif self.lab and self.estado == P.INICIANDO:
            self._poner(P.ANCLANDO)
        if not self.pedida and self.libre_mb() < MIN_SEGUIR_MB:
            log("[ANDA] queda poco espacio: se cierra y se guarda lo caminado")
            self._terminar(P.SIN_ESPACIO)

    # ------------------------------------------------------------ sonido
    def _voz_nueva(self):
        self.voz_n, self.voz_desde, self.voz_t0 = 0, 0.0, None      # avisos dichos al anclar, cuándo toca otro, inicio de la espera
        self.voz_ancla = self.voz_andar = self.voz_perdido = False
        self.perdido_desde = self.vuelto_desde = None
        self.modo_audio = self.audio_t0 = None

    def _hay_voz(self):
        return self.cfg.voz.is_dir() and self.musica is not None and self.musica_fin is None and self.musica.poll() is None

    def _mandar(self, orden):
        try:
            self.musica.stdin.write(orden.encode() + b"\n")
            return True
        except OSError:                      # se cerró: lo recoge _musica
            return False

    def _voz(self, ahora):
        """Qué decir según lo que pasa. Solo habla con las gafas en marcha: antes y después no tienen sonido."""
        if self.parando_en is not None or not self._hay_voz():
            return
        if self.estado == P.ANCLANDO:
            motivo = self.lab.get("lines") or ""
            self.voz_t0 = ahora if self.voz_t0 is None else self.voz_t0
            if ahora < self.voz_desde or (self.voz_n == 0 and "sin pose" in motivo and ahora - self.voz_t0 < VOZ_POSE_S):
                return
            clave = ("inicio" if self.voz_n == 0 else "ayuda" if self.voz_n % 4 == 0 else "gafas" if "apoyadas" in motivo
                     else "quieto" if "en movimiento" in motivo else "mira")
            if self._mandar(f"decir {clave}"):
                self.voz_n += 1
                self.voz_desde = ahora + (VOZ_CADA_S if self.voz_n <= VOZ_SEGUIDAS else VOZ_LENTA_S)
        elif self.estado == P.CAMINANDO:
            if not self.voz_ancla:
                self.voz_ancla, self.voz_desde = self._mandar("decir anclado"), 0.0
            if not self.voz_andar:           # también si el reproductor se reabrió a mitad de sesión
                self.voz_andar = self._mandar("andar")
            if self.lab.get("state") == "TRACKING_LOST":
                self.vuelto_desde = None
                self.perdido_desde = ahora if self.perdido_desde is None else self.perdido_desde
                if ahora - self.perdido_desde >= PERDIDO_S and ahora >= self.voz_desde and self._mandar("decir perdido"):
                    self.voz_perdido, self.voz_desde = True, ahora + PERDIDO_CADA_S
            else:
                self.perdido_desde = None
                self.vuelto_desde = ahora if self.vuelto_desde is None else self.vuelto_desde
                if self.voz_perdido and ahora - self.vuelto_desde >= VUELTO_S and self._mandar("decir sigue"):
                    self.voz_perdido = False

    def _despedir(self, ahora):
        """Las gafas se cierran cuando termina la despedida, o al cumplirse el plazo."""
        if self.despedida is None or (self._hay_voz() and ahora < self.despedida):
            return
        self.despedida = None
        if self.trab is not None:
            self.trab.send_signal(signal.SIGINT)

    def _modo_audio(self, ahora):
        """Con audio y sin el modo de vídeo de cta.c, la IMU se corta cada 12 s y se pierden las líneas (18-dic): antes sin sonido."""
        if self.modo_audio is None:
            try:
                texto = (self.run / "app.out").read_text(errors="replace")
            except (OSError, AttributeError, TypeError):
                texto = ""
            self.audio_t0 = ahora if self.audio_t0 is None else self.audio_t0
            if "ANDA DP: 1080p60" in texto:
                self.modo_audio = True
            elif "ANDA DP: modo con audio rechazado" in texto or ahora - self.audio_t0 > MODO_AUDIO_S:
                self.modo_audio = False
                log("[MUSICA] las gafas no están en el modo de vídeo con audio: sesión sin sonido para no perder las líneas")
        return self.modo_audio

    def _musica(self, ahora):
        """El reproductor (voz desde que las gafas están en marcha; metrónomo, o música si la app da PLAY, mientras se camina). Es un extra: si falla se reintenta y se registra, sin error para la app ni efecto en la sesión."""
        voz = self.cfg.voz.is_dir()
        toca = (self.estado == P.CAMINANDO or (voz and self.estado == P.ANCLANDO)) and self.parando_en is None
        if self.musica is None:
            if not toca:
                self.musica_fallos, self.musica_desde = 0, 0.0
            elif self.cfg.musica and self.musica_fallos < MUSICA_INTENTOS and ahora >= self.musica_desde and self._modo_audio(ahora):
                env = dict(os.environ, TZ=self.cfg.zona, OPENBLAS_NUM_THREADS="1")
                try:                         # su salida va al diario del servicio
                    orden = [*self.cfg.musica, "--metro-bpm", str(self.cfg.metro_bpm), "--desde", f"{self.t_iniciar:.3f}"]
                    if voz:
                        orden += ["--voz", str(self.cfg.voz)]
                    self.musica = sp.Popen(orden, stdin=sp.PIPE if voz else sp.DEVNULL, bufsize=0, env=env, start_new_session=True)
                    self.voz_andar = False
                    self._escribir(self.run / "audio.txt", f"metronomo=fijo\nbpm={self.cfg.metro_bpm}\n")     # lo lee el resumen
                except OSError as e:
                    self.musica_fallos = MUSICA_INTENTOS
                    log(f"[MUSICA] no se pudo abrir: {e}")
            return
        if self.musica.poll() is not None:
            if self.musica_fin is None and self.parando_en is None:
                self.musica_fallos, self.musica_desde = self.musica_fallos + 1, ahora + MUSICA_ESPERA_S
                log(f"[MUSICA] se cerró sola (código {self.musica.returncode}), fallo {self.musica_fallos} de {MUSICA_INTENTOS}")
                if self.musica_fallos == MUSICA_INTENTOS and self.run:
                    self._escribir(self.run / "audio.txt", "metronomo=fallo\n")
            if self.musica.stdin:
                self.musica.stdin.close()
            self.musica = self.musica_fin = None
        elif not toca and self.musica_fin is None and self.despedida is None:
            self.musica_fin = ahora
            self.musica.terminate()
        elif self.musica_fin is not None and ahora - self.musica_fin > MUSICA_CIERRE_S:
            log("[MUSICA] no cierra: se fuerza")
            self._matar(self.musica.pid)

    # ------------------------------------------------------------ resumen y Drive
    def _resumir(self, ahora):
        if self.resumen is None:
            if self.cola and self.estado not in (P.INICIANDO, P.ANCLANDO, P.CAMINANDO):
                run = self.cola.popleft()
                salida = self.cfg.datos / "salida" / f"{run.name}.json"
                try:
                    tope = RESUMEN_S + RESUMEN_S_MB * ((run / "motor.jsonl").stat().st_size >> 20)
                except OSError:
                    tope = RESUMEN_S
                self.resumen = (sp.Popen([*self.cfg.resumen, str(run), "-o", str(salida)], stdout=sp.DEVNULL), run, salida, ahora + tope)
            return
        proc, run, salida, limite = self.resumen
        if proc.poll() is None:
            if ahora > limite:
                proc.kill()
            return
        self.resumen = None
        if proc.returncode == -signal.SIGTERM:
            self.cola.append(run)        # lo cortó una sesión nueva: se repite al terminar
            return
        try:
            if proc.returncode:
                raise ValueError(f"código {proc.returncode}")
            r = json.loads(salida.read_text())
            if self._numero(run) == self.sesion:
                self._publicar(*((0, 0) if r["calidad"] == "sin datos" else (round(r["duracion_s"]), r["pasos"])))
            if r["calidad"] == "sin datos":
                log(f"[RESUMEN] {run.name}: no llegó a anclar; se descarta")
                salida.unlink()
                shutil.rmtree(run, ignore_errors=True)
            else:
                self._escribir(self.cfg.datos / "salida/ultima.json", salida.read_text())
                os.replace(salida, self.pend / salida.name)
                self.intento, self.subir_desde = 0, 0.0
                log(f"[RESUMEN] {run.name} listo")
        except (OSError, ValueError, KeyError) as e:
            log(f"[ERROR] resumen de {run.name}: {e}. La sesión se conserva")
            if self.estado == P.GUARDANDO and self.error == P.OK:
                self.error = P.SIN_RESUMEN
        if self.estado == P.GUARDANDO and not (self.cola and self._numero(self.cola[0]) == self.sesion):
            self._poner(P.LISTO if self.trab_listo else P.PREPARANDO)

    def pendientes(self):
        return sorted(self.pend.glob("*.json"))

    def _subir(self, ahora):
        """Un resumen cada vez: copiar, comprobar y solo entonces borrar de la placa."""
        if self.subida is None:
            if self.estado != P.LISTO or self.resumen or ahora < self.subir_desde:
                return
            cola = self.pendientes()
            if cola:
                self.subida = (self._rclone("copyto", str(cola[0]), f"{self.cfg.destino}/{cola[0].name}", "--checksum"), cola[0], "copiar", ahora)
            return
        proc, f, paso, t0 = self.subida
        if proc.poll() is None:
            if ahora - t0 > 120:
                proc.kill()
            return
        self.subida = None
        if proc.returncode == 0 and paso == "copiar":
            self.subida = (self._rclone("check", str(self.pend), self.cfg.destino, "--one-way", "--include", f.name), f, "comprobar", ahora)
        elif proc.returncode == 0:
            f.unlink()
            shutil.rmtree(self.sesiones / f.stem, ignore_errors=True)
            self.intento = 0
            log(f"[DRIVE] {f.name} guardado y comprobado")
        elif self.estado == P.LISTO:
            espera = REINTENTO_S[min(self.intento, len(REINTENTO_S) - 1)]
            self.intento, self.subir_desde = self.intento + 1, ahora + espera
            log(f"[DRIVE] no se pudo {paso} {f.name}; reintento en {espera} s")

    def _rclone(self, *args):
        try:
            return sp.Popen(["nice", "-n", "10", self.cfg.rclone, *args, *RED], stdin=sp.DEVNULL, stdout=sp.DEVNULL, stderr=sp.DEVNULL)
        except OSError:
            return sp.Popen(["false"])

    # ------------------------------------------------------------ estado
    def _escribir(self, ruta, texto):
        tmp = ruta.with_name("." + ruta.name)
        with tmp.open("w", encoding="utf-8") as f:
            f.write(texto)
            f.flush()
            os.fsync(f.fileno())         # un apagón no deja el archivo vacío
        os.replace(tmp, ruta)

    def _numero(self, run):
        """Número de la sesión para la app, o None."""
        try:
            return json.loads((run / "sesion.json").read_text()).get("sesion_app")
        except (OSError, ValueError, AttributeError):
            return None

    def _publicar(self, duracion_s, pasos):
        """Resultado de la última sesión: sobrevive a reinicios y apagones."""
        self.resultado = (duracion_s, pasos)
        self._escribir(self.f_resultado, json.dumps({"sesion": self.sesion, "duracion_s": duracion_s, "pasos": pasos}))

    def _poner(self, estado):
        if estado != self.estado:
            self.estado = estado
            if estado == P.LISTO and self.error == P.AHORA_NO:   # ya puede: ese aviso dejó de valer
                self.error = P.OK
            log(f"[ESTADO] {P.ESTADOS[estado]}" + (f" (error: {P.RESULTADOS[self.error]})" if self.error else ""))

    def trama_estado(self, error=None):
        duracion, pasos = self.resultado if self.estado in (P.PREPARANDO, P.LISTO) else (0, 0)
        if self.estado == P.CAMINANDO:
            duracion = self.reloj() - self.t_ancla
        return P.estado(self.estado, self.error if error is None else error, self.sesion, duracion, pasos)

    def tick(self):
        ahora = self.reloj()
        for paso in (self._despedir, self._vigilar, self._fase, self._musica, self._voz, self._resumir, self._subir):
            try:
                paso(ahora)
            except Exception as e:
                log(f"[ERROR] {paso.__name__}: {e!r}")
        # Aviso inmediato al cambiar de estado; si no, cada segundo en sesión y cada 5 s en reposo.
        clave = (self.estado, self.error)
        if clave != self.avisado[0] or ahora - self.avisado[1] >= (1.0 if self.estado in (P.INICIANDO, P.ANCLANDO, P.CAMINANDO) else 5.0):
            self.avisado = (clave, ahora)
            self.avisar(self.trama_estado())

    def cerrar(self):
        """Al apagar el servicio: cierra las gafas con orden. El resumen que falte se hace al volver a arrancar."""
        if self.subida:
            self.subida[0].terminate()
        if self.musica:
            self.musica.terminate()          # si no atiende, systemd lo mata con el servicio
        if self.trab is None:
            return
        self.trab.send_signal(signal.SIGINT)
        try:
            self.trab.wait(timeout=PARADA_S)
        except sp.TimeoutExpired:
            self._matar(self.trab.pid)

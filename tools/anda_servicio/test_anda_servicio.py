"""Servicio ANDA sin placa: procesos reales pero simulados (ANDA, resumen y rclone), con cortes a propósito."""
import json
import os
from pathlib import Path
import stat
import sys
import time

import pytest

sys.path.insert(0, str(Path(__file__).parent))
import protocolo as P  # noqa: E402
from nucleo import Config, Servicio  # noqa: E402

TRABAJADOR = '''
import json, os, pathlib, signal, sys, time
modo = pathlib.Path(sys.argv[1])
if modo.read_text() == "no_carga": sys.exit(3)
print(json.dumps({"listo": True}), flush=True)
l = sys.stdin.readline()
if not l.strip(): sys.exit(0)
o = json.loads(l)
run = pathlib.Path(o["sesiones"]) / f"s{time.time_ns()}"; run.mkdir()
(run / "orden.json").write_text(l)
if modo.read_text() != "sin_modo": (run / "app.out").write_text("ANDA DP: 1080p60 88/44/148 (x)\\n")
(run / "sesion.json").write_text(json.dumps(o["datos"]))
print(json.dumps({"run": str(run)}), flush=True)
fin = []
signal.signal(signal.SIGINT, signal.SIG_IGN if modo.read_text() == "sordo" else lambda *_: fin.append(1))
t0 = time.time()
while not fin:
    m = modo.read_text()
    if m == "cae": sys.exit(1)
    armed = m not in ("no_ancla", "sin_pose") and time.time() - t0 > 0.2
    (run / "t").write_text(json.dumps({"armed": armed, "lines": "l\\u00edneas en pantalla" if armed else "sin anclar: sin pose válida del motor" if m == "sin_pose" else "sin anclar: en movimiento (9 cm)",
      "state": "ACTIVE" if armed and m != "perdido" else "TRACKING_LOST", "temp_c": 50.2, "losses": 1}))
    os.replace(run / "t", run / "status.json")
    if armed: (run / "anclo").touch()
    time.sleep(0.02)
'''
MUSICA = '''
import pathlib, signal, sys, time
d = pathlib.Path(sys.argv[1]); modo = (d / "musica").read_text()
import json; (d / "args").write_text(json.dumps(sys.argv[2:]))
with (d / "musica.log").open("a") as f: f.write("abre\\n")
if modo == "falla": sys.exit("sin salida de audio")
fin = []
signal.signal(signal.SIGTERM, signal.SIG_IGN if modo == "sorda" else lambda *_: fin.append(1))
(d / "suena").touch()
if "--voz" in sys.argv:
    import threading
    def leer():
        for l in sys.stdin:
            with (d / "voz.log").open("a") as f: f.write(l)
            if l.startswith("fin") and modo != "sorda": time.sleep(0.3); fin.append(1)
    threading.Thread(target=leer, daemon=True).start()
while not fin: time.sleep(0.01)
(d / "suena").unlink()
'''
RESUMEN = '''
import json, pathlib, sys, time
time.sleep(0.1)
run, salida = pathlib.Path(sys.argv[1]), pathlib.Path(sys.argv[3])
if (run / "malo").exists(): sys.exit(1)
salida.write_text(json.dumps({"calidad": "buena" if (run / "anclo").exists() else "sin datos", "sesion": run.name, "duracion_s": 81.6, "pasos": 52}))
'''
RCLONE = '''#!/bin/bash
[ -f {d}/sin_red ] && exit 1
case "$1" in copyto) sleep 0.1; cp "$2" "$3" ;; check) f="${{@: -8:1}}"; cmp -s "$2/$5" "$3/$5" || cmp -s "$2/$6" "$3/$6" ;; esac
'''


INICIAR, PARAR = bytes.fromhex("20AA"), bytes.fromhex("21")      # lo que manda la app, tal cual


class Banco:
    def __init__(self, d):
        self.d = d
        for p in ("lab/cfg", "usb/1-1", "proc", "drive", "datos"):
            (d / p).mkdir(parents=True)
        (d / "usb/1-1/idVendor").write_text("35ca\n")
        (d / "trab.py").write_text(TRABAJADOR)
        (d / "res.py").write_text(RESUMEN)
        (d / "mus.py").write_text(MUSICA)
        (d / "musica").write_text("bien")
        (d / "rclone").write_text(RCLONE.format(d=d))
        (d / "rclone").chmod(0o755)
        self.modo("bien")
        self.avisos = []
        self.salto = 0.0
        self.abrir()

    def modo(self, m):
        (self.d / "m").write_text(m)
        os.replace(self.d / "m", self.d / "modo")

    def abrir(self):
        c = Config(lab=self.d / "lab", datos=self.d / "datos", python=sys.executable, engine="m", config="c", destino=str(self.d / "drive"),
                   trabajador=[sys.executable, str(self.d / "trab.py"), str(self.d / "modo")], resumen=[sys.executable, str(self.d / "res.py")],
                   musica=[sys.executable, str(self.d / "mus.py"), str(self.d)], rclone=str(self.d / "rclone"), usb=str(self.d / "usb"), proc=str(self.d / "proc"), puerto_ctrl=59999)
        self.s = Servicio(c, self.avisos.append, lambda: time.monotonic() + self.salto)

    def hasta(self, cond, limite=8.0):
        fin = time.monotonic() + limite
        while time.monotonic() < fin:
            self.s.tick()
            if cond():
                return
            time.sleep(0.01)
        raise AssertionError(f"no se cumplió; estado {P.leer(self.s.trama_estado())}")

    def llegar(self, estado):
        self.hasta(lambda: self.s.estado == estado)

    def pedir(self, trama):
        """Manda una orden; la respuesta es siempre el estado. Devuelve su error."""
        return P.leer(self.s.recibir(trama))["error"]

    @property
    def ve(self):
        return P.leer(self.s.trama_estado())

    def caminar(self):
        self.llegar(P.LISTO)
        assert self.pedir(INICIAR) == "OK"
        self.llegar(P.CAMINANDO)

    @property
    def en_drive(self):
        return list((self.d / "drive").glob("*.json"))


@pytest.fixture
def b(tmp_path):
    x = Banco(tmp_path)
    yield x
    for proc in (x.s.trab, x.s.musica):
        if proc:
            proc.kill()


def test_bytes_exactos():
    assert P.iniciar(170) == INICIAR and P.iniciar(165, "P02") == bytes.fromhex("20A5503032")
    t = P.estado(P.CAMINANDO, 0, 8, 75.9, 0)
    assert t == bytes.fromhex("81040008004B000000") and len(t) == 9
    assert P.estado(P.LISTO, 0, 8, 81, 52) == bytes.fromhex("810100080051003400")
    assert P.leer(P.estado(P.LISTO, 2, 65535, 1e6, 1e6) + b"\x09") == {"estado": "LISTO", "error": "SIN_GAFAS", "sesion": 65535, "duracion_s": 65535, "pasos": 65535}


@pytest.mark.parametrize("datos", [b"", bytes((119,)), bytes((221,)), b"\xaa../x", b"\xaa" + b"A" * 13, b"\xaa\xff", bytes.fromhex("01AA0F503031")])
def test_iniciar_rechaza_datos_raros(b, datos):
    b.llegar(P.LISTO)
    assert b.pedir(bytes((P.INICIAR,)) + datos) == "DATOS_NO_VALIDOS" and b.s.estado == P.LISTO and b.s.sesion == 0
    assert b.ve["error"] == "DATOS_NO_VALIDOS"           # sigue a la vista hasta iniciar bien
    assert b.pedir(INICIAR) == "OK" and b.ve["error"] == "OK"


def test_sesion_completa_resultado_y_drive(b):
    b.llegar(P.LISTO)
    assert b.pedir(P.iniciar(170, "P01")) == "OK"
    b.llegar(P.CAMINANDO)
    o = json.loads((b.s.run / "orden.json").read_text())
    assert o["args"][o["args"].index("--eye-height") + 1] == "1.63" and o["perfil"] == "P01"
    b.salto = 75
    assert b.ve["duracion_s"] >= 75 and b.ve["pasos"] == 0 and b.ve["sesion"] == 1
    b.avisos.clear()
    assert b.pedir(PARAR) == "OK"
    b.hasta(lambda: b.en_drive and not b.s.pendientes())
    listos = [a for a in map(P.leer, b.avisos) if a["estado"] in ("LISTO", "PREPARANDO")]
    assert listos and all((a["sesion"], a["duracion_s"], a["pasos"]) == (1, 82, 52) for a in listos)     # nunca LISTO sin el resultado
    assert not list(b.s.sesiones.iterdir()) and (b.d / "datos/salida/ultima.json").exists()
    b.llegar(P.LISTO)
    assert b.ve == {"estado": "LISTO", "error": "OK", "sesion": 1, "duracion_s": 82, "pasos": 52}
    assert b.pedir(INICIAR) == "OK" and b.ve == {"estado": "INICIANDO", "error": "OK", "sesion": 2, "duracion_s": 0, "pasos": 0}


def test_el_resultado_sobrevive_a_reiniciar(b):
    b.caminar()
    b.pedir(PARAR)
    b.llegar(P.LISTO)
    b.s.cerrar()
    b.abrir()
    assert (b.ve["sesion"], b.ve["duracion_s"], b.ve["pasos"]) == (1, 82, 52)
    b.llegar(P.LISTO)
    b.pedir(INICIAR)
    b.pedir(PARAR)                             # sin anclar: no queda el resultado de la anterior
    b.hasta(lambda: b.s.estado == P.LISTO)
    assert b.ve["sesion"] == 2 and b.ve["pasos"] == 0
    b.s.cerrar()
    b.abrir()
    assert b.ve["sesion"] == 2 and b.ve["pasos"] == 0


def test_sin_limite_de_tiempo(b):
    b.caminar()
    b.salto = 10 * 3600
    for _ in range(20):
        b.s.tick()
        time.sleep(0.01)
    assert b.s.estado == P.CAMINANDO and b.s.parando_en is None and b.ve["duracion_s"] >= 36000


def test_sin_anclar_espera_y_no_sube_nada(b):
    b.modo("no_ancla")
    b.llegar(P.LISTO)
    b.pedir(INICIAR)
    b.llegar(P.ANCLANDO)
    b.salto = 3600
    for _ in range(20):
        b.s.tick()
    assert b.s.estado == P.ANCLANDO and b.s.parando_en is None and b.ve["duracion_s"] == 0
    b.pedir(PARAR)
    b.llegar(P.LISTO)
    assert b.ve == {"estado": "LISTO", "error": "OK", "sesion": 1, "duracion_s": 0, "pasos": 0}
    assert not b.en_drive and not b.s.pendientes() and not list(b.s.sesiones.iterdir())


def test_poco_disco_cierra_guardando(b):
    b.caminar()
    b.s.libre_mb = lambda: 199
    b.llegar(P.LISTO)
    assert b.ve["error"] == "SIN_ESPACIO" and b.ve["pasos"] == 52
    b.hasta(lambda: b.en_drive)
    b.s.libre_mb = lambda: 399
    assert b.pedir(INICIAR) == "SIN_ESPACIO" and b.s.estado == P.LISTO and b.ve["pasos"] == 52


def test_iniciar_antes_de_terminar_de_cargar(b):
    assert b.s.estado == P.PREPARANDO and b.pedir(INICIAR) == "OK"
    b.llegar(P.CAMINANDO)


def test_parar_antes_de_terminar_de_cargar(b):
    b.pedir(INICIAR)
    assert b.pedir(PARAR) == "OK"
    b.llegar(P.LISTO)
    assert not list(b.s.sesiones.iterdir())


def test_repetidas_son_inofensivas(b):
    b.llegar(P.LISTO)
    assert b.pedir(PARAR) == "OK" and b.s.estado == P.LISTO and b.s.sesion == 0      # parar sin sesión
    for _ in range(3):
        assert b.pedir(INICIAR) == "OK" and b.s.sesion == 1
    b.llegar(P.CAMINANDO)
    assert b.pedir(INICIAR) == "OK" and b.s.sesion == 1 and b.s.estado == P.CAMINANDO
    for _ in range(3):
        assert b.pedir(PARAR) == "OK"
    assert b.pedir(INICIAR) == "AHORA_NO"                 # cerrando
    b.llegar(P.GUARDANDO)
    assert b.pedir(PARAR) == "OK" and b.pedir(INICIAR) == "AHORA_NO"
    b.llegar(P.LISTO)
    assert b.ve["error"] == "OK" and b.ve["pasos"] == 52  # ese aviso ya no vale
    assert b.pedir(PARAR) == "OK" and b.ve["pasos"] == 52 and b.s.sesion == 1


def test_gafas_ausentes_u_ocupadas(b):
    b.llegar(P.LISTO)
    (b.d / "proc/4242").mkdir()
    (b.d / "proc/4242/cmdline").write_bytes(b"/home/arduino/ANDA-LAB/bin/anda_ar_linux\0--x")
    assert b.pedir(INICIAR) == "GAFAS_OCUPADAS"
    (b.d / "usb/1-1/idVendor").unlink()
    assert b.s.recibir(INICIAR) == bytes.fromhex("810102000000000000") and b.s.sesion == 0
    assert b.ve["error"] == "SIN_GAFAS"


def test_anda_se_cae_y_se_recupera(b):
    b.caminar()
    b.modo("cae")
    b.hasta(lambda: b.s.estado not in (P.CAMINANDO,))
    assert b.ve["error"] == "ANDA_SE_CERRO"
    b.hasta(lambda: len(b.en_drive) == 1)      # lo caminado no se pierde
    assert b.ve["pasos"] == 52
    b.modo("bien")
    b.llegar(P.LISTO)
    assert b.pedir(INICIAR) == "OK" and b.s.error == P.OK


def test_anda_no_carga_avisa_y_sigue_intentando(tmp_path):
    (tmp_path / "x").mkdir()
    b = Banco(tmp_path / "x")
    b.s.trab.kill()
    b.modo("no_carga")
    for _ in range(4):
        b.hasta(lambda: b.s.trab is None)
        b.salto += 40
        b.s.tick()
    b.hasta(lambda: b.ve["error"] == "FALLO_INTERNO")
    b.modo("bien")
    b.salto += 40
    b.llegar(P.LISTO)
    assert b.s.error == P.OK


def test_anda_colgado_se_fuerza(b):
    b.modo("sordo")
    b.caminar()
    b.pedir(PARAR)
    b.s.tick()
    b.salto = 21
    b.modo("bien")
    b.llegar(P.LISTO)
    assert b.ve["pasos"] == 52


def test_sin_internet_conserva_y_reintenta(b):
    (b.d / "sin_red").touch()
    b.caminar()
    b.pedir(PARAR)
    b.hasta(lambda: b.s.intento == 1)
    assert len(b.s.pendientes()) == 1 and len(list(b.s.sesiones.iterdir())) == 1 and b.ve["pasos"] == 52
    (b.d / "sin_red").unlink()
    b.salto += 31
    b.hasta(lambda: not b.s.pendientes() and b.en_drive)


def test_iniciar_interrumpe_la_subida(b):
    b.llegar(P.LISTO)
    (b.s.pend / "vieja.json").write_text("{}")
    b.hasta(lambda: b.s.subida is not None)
    assert b.pedir(INICIAR) == "OK"
    b.llegar(P.CAMINANDO)
    b.hasta(lambda: b.s.subida is None)
    assert (b.s.pend / "vieja.json").exists()


def test_apagon_a_mitad_de_sesion(b):
    b.caminar()
    b.s.trab.kill()
    b.s.trab.wait()
    b.abrir()                                  # la placa vuelve a encender
    assert b.ve == {"estado": "GUARDANDO", "error": "OK", "sesion": 1, "duracion_s": 0, "pasos": 0}
    assert b.pedir(INICIAR) == "AHORA_NO"      # primero el resultado que la app espera
    b.llegar(P.LISTO)
    assert (b.ve["sesion"], b.ve["duracion_s"], b.ve["pasos"]) == (1, 82, 52)
    b.hasta(lambda: b.en_drive and not b.s.pendientes())


def test_sesion_vieja_recuperada_no_pisa_el_resultado(b):
    b.caminar()
    b.pedir(PARAR)
    b.llegar(P.LISTO)
    b.hasta(lambda: not b.s.pendientes())
    b.s.cerrar()
    vieja = b.s.sesiones / "s0"
    vieja.mkdir()
    (vieja / "sesion.json").write_text('{"sesion_app": 7}')
    (vieja / "anclo").touch()
    b.abrir()
    b.llegar(P.LISTO)
    b.hasta(lambda: b.s.resumen is not None)
    assert b.pedir(INICIAR) == "OK"            # no bloquea: se corta y se repite al terminar
    b.llegar(P.CAMINANDO)
    b.pedir(PARAR)
    b.hasta(lambda: len(b.en_drive) == 3)
    assert b.ve["sesion"] == 2 and b.ve["pasos"] == 52


def test_resumen_que_falla_conserva_la_sesion(b):
    b.caminar()
    (b.s.run / "malo").touch()
    b.pedir(PARAR)
    b.llegar(P.LISTO)
    assert b.ve["error"] == "SIN_RESUMEN" and b.ve["pasos"] == 0 and len(list(b.s.sesiones.iterdir())) == 1


def test_basura_no_tumba_nada(b):
    b.llegar(P.LISTO)
    for t in (b"", b"\x20", b"anda-go\n", b"\xff" * 64, b"\x01", b"\x10\x05"):
        assert b.pedir(t) != "OK"
    assert b.s.estado == P.LISTO
    b.caminar()
    assert b.pedir(b"\xff") == "ORDEN_DESCONOCIDA" and b.ve["error"] == "OK" and b.s.estado == P.CAMINANDO


def test_avisos(b):
    b.caminar()
    vistos = [P.leer(t)["estado"] for t in b.avisos]
    assert vistos[0] in ("PREPARANDO", "LISTO") and vistos[-1] == "CAMINANDO" and "INICIANDO" in vistos


# ------------------------------------------------------------------ pantalla
pantalla = pytest.importorskip("pantalla")


def test_musica_solo_mientras_se_camina(b):
    suena = b.d / "suena"
    b.llegar(P.LISTO)
    assert b.s.musica is None
    for _ in range(2):                       # y vuelve a sonar en la sesión siguiente
        b.caminar()
        b.hasta(suena.exists)
        assert b.pedir(PARAR) == "OK"
        b.llegar(P.LISTO)
        b.hasta(lambda: b.s.musica is None)
        assert not suena.exists() and b.s.resultado == (82, 52)
    _, bpm, _, desde = json.loads((b.d / "args").read_text())
    assert bpm == "50" and 0 < float(desde) <= time.monotonic()


def test_sin_anclar_no_hay_musica(b):
    b.modo("no_ancla")
    b.llegar(P.LISTO)
    b.pedir(INICIAR)
    b.llegar(P.ANCLANDO)
    for _ in range(20):
        b.s.tick()
    assert b.s.musica is None and not (b.d / "musica.log").exists()


def test_musica_que_falla_no_toca_la_sesion(b):
    (b.d / "musica").write_text("falla")
    b.caminar()
    for n in (1, 2, 3):
        b.hasta(lambda: b.s.musica_fallos == n)
        b.salto += 5
    for _ in range(20):
        b.s.tick()
    assert (b.d / "musica.log").read_text().count("abre") == 3      # no insiste sin fin
    assert b.s.estado == P.CAMINANDO and b.s.error == P.OK
    b.pedir(PARAR)
    b.llegar(P.LISTO)
    assert b.s.resultado == (82, 52) and b.s.error == P.OK


def test_musica_colgada_se_fuerza(b):
    (b.d / "musica").write_text("sorda")
    b.caminar()
    b.hasta((b.d / "suena").exists)
    b.pedir(PARAR)
    b.llegar(P.LISTO)                        # no retrasa el resultado
    b.salto += 4
    b.hasta(lambda: b.s.musica is None)


def test_anda_se_cae_y_la_musica_calla(b):
    b.caminar()
    b.hasta((b.d / "suena").exists)
    b.modo("cae")
    b.hasta(lambda: b.s.estado != P.CAMINANDO)
    b.modo("bien")
    b.hasta(lambda: b.s.musica is None)
    assert not (b.d / "suena").exists()


def test_pantalla_segun_estado():
    c = pantalla.cual_toca
    assert c(P.LISTO, P.OK, False, True) == "espera" and c(P.LISTO, P.OK, True, True) == "conectado" and c(P.PREPARANDO, P.OK, True, True) == "cargando"
    assert c(P.CAMINANDO, P.OK, False, True) == "iniciando" and c(P.GUARDANDO, P.OK, False, True) == "guardando"
    assert c(P.LISTO, P.ANDA_SE_CERRO, True, True) == "problema"
    assert c(P.LISTO, P.OK, False, False) == "bluetooth"         # cargada pero sin anunciarse: todavía no se invita a conectar
    assert c(P.LISTO, P.OK, True, False) == "conectado"          # con el teléfono ya dentro da igual el anuncio


def test_visible_solo_con_bluetooth_anunciando():
    t = [0.0]
    v = pantalla.Visible(lambda: t[0])
    v.poner(encendido=True, registrado=True)
    t[0] = 60
    assert not v                               # todo menos el anuncio
    v.poner(anuncio=1)
    assert not v
    t[0] += 1
    assert v
    v.poner(encendido=True, anuncio=1)         # repetir lo mismo no reinicia la espera
    assert v
    v.poner(anuncio=0)
    assert not v
    v.poner(encendido=False)                   # se apaga el adaptador: lo registrado antes no cuenta
    v.poner(encendido=True, anuncio=1)
    t[0] += 5
    assert not v
    v.poner(registrado=True)
    t[0] += 1
    assert v


def test_pantalla_pinta_y_repone_si_la_consola_escribe(tmp_path):
    fb, sfb = tmp_path / "fb0", tmp_path / "sys"
    sfb.mkdir()
    p = pantalla.Pantalla(fb, sfb, log=lambda t: None)
    p.mostrar("espera")                        # sin gafas: no hay pantalla y no pasa nada
    time.sleep(0.2)
    for n, v in (("virtual_size", "480,270"), ("bits_per_pixel", "32"), ("stride", "2048")):
        (sfb / n).write_text(v)
    fb.write_bytes(bytes(2048 * 270))          # se conectan las gafas
    esperar = lambda c: next((1 for _ in range(400) if c() or time.sleep(0.02)), 0)
    assert esperar(lambda: any(fb.read_bytes()))
    time.sleep(0.2)
    bien = fb.read_bytes()
    with fb.open("r+b") as f:                  # «login:» de la consola
        f.seek(2048 * 8 + 40)
        f.write(b"\xff" * 80)
    assert esperar(lambda: fb.read_bytes() == bien)


# ------------------------------------------------------------------ asistente de voz
@pytest.fixture
def v(b):
    (b.d / "voz").mkdir()
    b.s.cfg.voz = b.d / "voz"
    return b


def dicho(b):
    f = b.d / "voz.log"
    return f.read_text().splitlines() if f.exists() else []


def test_voz_de_principio_a_fin(v):
    v.modo("no_ancla")
    v.llegar(P.LISTO)
    v.pedir(INICIAR)
    v.hasta(lambda: dicho(v) == ["decir inicio"])
    for n in range(1, 5):                      # avisa cada 12 s, sin atropellarse
        for _ in range(10):
            v.s.tick()
        assert len(dicho(v)) == n
        v.salto += 12.1
        v.hasta(lambda: len(dicho(v)) == n + 1)
    assert dicho(v)[1:] == ["decir quieto"] * 3 + ["decir ayuda"]
    v.modo("bien")
    v.llegar(P.CAMINANDO)
    v.hasta(lambda: dicho(v)[-2:] == ["decir anclado", "andar"])
    v.modo("perdido")
    v.hasta(lambda: v.s.perdido_desde is not None)
    v.s.tick()
    assert dicho(v)[-1] == "andar"             # un corte breve no asusta a nadie
    v.salto += 2
    v.hasta(lambda: dicho(v)[-1] == "decir perdido")
    v.modo("bien")
    v.hasta(lambda: v.s.vuelto_desde is not None)
    v.salto += 1.1
    v.hasta(lambda: dicho(v)[-1] == "decir sigue")
    run = v.s.run
    v.pedir(PARAR)
    trab = v.s.trab
    v.hasta(lambda: dicho(v)[-1] == "fin fin")
    assert trab.poll() is None and v.s.despedida is not None      # las gafas siguen hasta que termina de despedirse
    assert 0 < float((run / "fin.txt").read_text()) <= time.monotonic()
    v.pedir(PARAR)
    v.llegar(P.LISTO)
    assert dicho(v).count("fin fin") == 1 and v.s.musica is None and v.ve["error"] == "OK" and v.ve["pasos"] == 52


def test_voz_espera_a_la_pose_con_tope(v):
    v.modo("sin_pose")
    v.llegar(P.LISTO)
    v.pedir(INICIAR)
    v.hasta(lambda: v.s.voz_t0 is not None)
    for _ in range(20):
        v.s.tick()
        time.sleep(0.01)
    assert not dicho(v)
    v.salto += 2.6
    v.hasta(lambda: dicho(v) == ["decir inicio"])
    v.pedir(PARAR)
    v.llegar(P.LISTO)
    assert dicho(v)[-1] == "fin fin_sin_anclar"


def test_despedida_que_no_acaba_no_bloquea(v):
    (v.d / "musica").write_text("sorda")
    v.caminar()
    v.hasta(lambda: "andar" in dicho(v))
    v.pedir(PARAR)
    v.salto += 7.1
    v.llegar(P.LISTO)
    assert v.ve["pasos"] == 52
    v.salto += 4
    v.hasta(lambda: v.s.musica is None)


def test_voz_que_se_cae_vuelve_sin_repetir_anclado(v):
    v.caminar()
    v.hasta(lambda: "andar" in dicho(v))
    v.s.musica.kill()
    v.hasta(lambda: v.s.musica is None)
    v.salto += 5
    v.hasta(lambda: dicho(v).count("andar") == 2)
    assert dicho(v).count("decir anclado") == 1 and v.s.error == P.OK


def test_voz_que_falla_al_anclar_no_deja_sin_metronomo(v):
    (v.d / "musica").write_text("falla")
    v.modo("no_ancla")
    v.llegar(P.LISTO)
    v.pedir(INICIAR)
    for n in (1, 2, 3):
        v.hasta(lambda: v.s.musica_fallos == n)
        v.salto += 5
    (v.d / "musica").write_text("bien")
    v.modo("bien")
    v.hasta(lambda: "andar" in dicho(v))


def test_anda_se_cae_durante_la_despedida(v):
    v.caminar()
    v.hasta(lambda: "andar" in dicho(v))
    v.pedir(PARAR)
    v.s.trab.kill()
    v.llegar(P.LISTO)
    assert v.ve["pasos"] == 52
    v.hasta(lambda: v.s.musica is None)


def test_sin_el_modo_de_video_no_hay_sonido_pero_si_lineas(v):
    v.modo("sin_modo")
    v.caminar()
    for _ in range(10):
        v.s.tick()
    assert v.s.musica is None and v.s.modo_audio is None
    v.salto += 6.1
    v.hasta(lambda: v.s.modo_audio is False)
    for _ in range(20):
        v.s.tick()
    assert v.s.musica is None and not dicho(v) and v.s.estado == P.CAMINANDO
    v.pedir(PARAR)
    v.llegar(P.LISTO)
    assert v.ve["pasos"] == 52
    v.modo("bien")                             # y en la sesión siguiente se vuelve a mirar
    v.caminar()
    v.hasta(lambda: "andar" in dicho(v))

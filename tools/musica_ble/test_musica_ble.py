"""Pruebas sin placa ni audio: python -m pytest tools/musica_ble/test_musica_ble.py"""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parent))
import musica_ble as m

NOMBRES = ["rock/1/ROCK 80.mp3", "rock/2/2 ROCK 80.mp3", "jazz/1/1 JAZZ 100.mp3", "jazz/1/1 JAZZ 110.mp3", "jazz/1/1 JAZZ 80.mp3",
           "jazz/1/1 JAZZ 90.mp3", "jazz/2/2 JAZZ 90.mp3", "jazz/10/10 JAZZ 90.mp3", "disco/2/2 DISCO 80(1).mp3", "disco/2/2 DISCO 120.mp3",
           "electronica/5/5 ELECTRONICA 150.mp3", "basic/r1_100_20.mp3", "basic/r1-120_20.mp3", "basic/r1-80_24.mp3",
           "basic/r3-100_19 (mp3cut.net) (1).mp3", "ryb/1/1 R _ B 80.mp3", "palito/CLIP 1.mp3"]


@pytest.fixture
def bib(tmp_path):
    for n in NOMBRES:
        f = tmp_path / n
        f.parent.mkdir(parents=True, exist_ok=True)
        f.touch()
    (tmp_path / "electronica/1").mkdir()
    return m.cargar_biblioteca(tmp_path)


def test_interpreta_las_lineas_reales_del_diario():
    a = "xx:AA:BB:CC:6D:27"
    assert m.interpretar(f"#1 de {a}: PLAY\n") == ("PLAY", None)
    assert m.interpretar(f"#36 de {a}: genero=R&B") == ("genero", "R&B")
    assert m.interpretar(f"#26 de {a}: velocidad=Normal") == ("velocidad", "Normal")
    assert m.interpretar(f"[CONEXION] {a} Connected=si") == ("CONECTADO", None)
    for nada in (f"[CONEXION] {a} ServicesResolved=si", "[BLE] adaptador apagado", f"#3 de {a}: sin interpretar: 99", f"#4 de {a}: paquete vacio", ""):
        assert m.interpretar(nada) is None


def test_biblioteca(bib):
    assert [n for n, _ in bib["Jazz"]] == [1, 2, 10]          # orden numérico
    assert [n for n, _ in bib["Electronica"]] == [5]          # sin carpetas vacías
    assert [(n, [b for b, _ in v]) for n, v in bib["Basica"]] == [(1, [80, 100, 120]), (3, [100])]
    assert [b for b, _ in bib["Disco"][0][1]] == [80, 120]    # «80(1)» son 80 BPM
    assert "palito" not in str(bib)


def test_velocidad_elige_version(bib):
    v = bib["Jazz"][0][1]
    assert [m.elegir_version(v, s)[0] for s in m.VELOCIDADES] == [80, 90, 110]


def test_sesion_como_la_app(bib):
    e = m.Estado(bib)
    assert e.pista() is None and not e.sonando
    e.aplicar("velocidad", "Normal")
    e.aplicar("genero", "Jazz"); assert not e.sonando
    e.aplicar("PLAY"); assert e.sonando and e.pista()[:3] == ("Jazz", 1, 90)
    e.aplicar("velocidad", "Rapida"); assert e.pista()[:3] == ("Jazz", 1, 110)
    e.aplicar("NEXT"); assert e.pista()[1] == 2
    e.aplicar("PREVIOUS"); e.aplicar("PREVIOUS"); assert e.pista()[1] == 10
    e.aplicar("PAUSE"); e.aplicar("NEXT"); assert not e.sonando and e.pista()[1] == 1
    e.aplicar("genero", "Rock"); assert e.pista()[:2] == ("Rock", 1)


def test_play_sin_genero_y_ordenes_imposibles(bib):
    e = m.Estado(bib)
    assert e.aplicar("NEXT") and e.aplicar("genero", "Tango") and e.aplicar("velocidad", "ID 9?")
    assert e.pista() is None
    e.aplicar("PLAY"); assert e.pista()[0] == "Basica"


def test_reconexion_no_corta_ni_reinicia(bib):
    e = m.Estado(bib)
    e.aplicar("genero", "Jazz"); e.aplicar("PLAY"); e.aplicar("NEXT")
    e.aplicar("DESCONECTADO", None, 100); assert e.sonando
    e.aplicar("CONECTADO", None, 110); e.aplicar("genero", "Jazz", 112)     # reenvío de la app
    assert e.sonando and e.pista()[1] == 2
    e.aplicar("genero", "Jazz", 113); assert e.pista()[1] == 1              # esta la eligió la persona


def test_estado_inicial(bib):
    d = "#1 de AA: "
    antes = [d + "genero=Rock", d + "PLAY", "[CONEXION] AA Connected=no"]
    e, si = m.estado_inicial(antes, bib)
    assert not si and not e.sonando and e.genero is None
    e, si = m.estado_inicial(antes + ["[CONEXION] AA Connected=si", d + "velocidad=Lenta", d + "genero=Jazz", d + "PLAY"], bib)
    assert si and e.sonando and e.pista()[:3] == ("Jazz", 1, 80)


def tono(seg, amp=0.5, hz=440):
    t = np.arange(round(seg * m.RATE)) / m.RATE
    return np.repeat((amp * np.sin(2 * np.pi * hz * t)).astype(np.float32)[:, None], 2, axis=1)


def test_bucle_de_pulsos_enteros():
    x = np.concatenate([np.zeros((1200, 2), np.float32), tono(24), np.zeros((1620, 2), np.float32)])   # relleno típico del MP3
    y = m.recortar_bucle(x, 80)
    assert len(y) == 24 * m.RATE and np.abs(y[:100]).max() > 0.01
    assert len(m.recortar_bucle(x, None)) == len(x)
    assert len(m.recortar_bucle(tono(24.5), 80)) == round(24.5 * m.RATE)     # no encaja: entera


@pytest.mark.parametrize("amp", [0.02, 0.2, 1.0])
def test_nivel_y_formato(amp):
    y = m.preparar_pcm(tono(3, amp), 80)
    assert y.dtype == np.dtype("<i4") and np.abs(y).max() <= m.PICO * m.MAX + 1
    assert 20 * np.log10(np.sqrt(np.mean((y / m.MAX) ** 2))) == pytest.approx(m.NIVEL_DB, abs=0.2)


def test_mezclador_sin_chasquidos_y_en_bucle():
    mz = m.Mezclador()
    assert not mz.bloque().any()
    a, b = m.preparar_pcm(tono(1.01, hz=300), None), m.preparar_pcm(tono(1.01, hz=500), None)
    mz.poner(a); mz.sonar(True)
    s = [mz.bloque() for _ in range(120)]                  # 2,4 s de una pista de 1 s
    mz.poner(b); s += [mz.bloque() for _ in range(20)]
    mz.sonar(False); s += [mz.bloque() for _ in range(5)]
    assert all(len(x) == m.BLOQUE for x in s) and s[60].any() and not s[-1].any()
    s = np.concatenate(s)[:, 0] / m.MAX
    assert np.abs(np.diff(s)).max() < 0.02                 # paso máximo de un seno de 500 Hz a este nivel: 0,009
    assert mz.actual is b


def test_reproductor_un_archivo_malo_no_tumba(bib):
    def dec(f, bpm, db):
        if "ROCK" in f.name:
            raise ValueError("roto")
        return np.ones((m.RATE, 2), "<i4")
    r = m.Reproductor(m.Estado(bib), decodifica=dec)
    r.atender("genero", "Rock", 0); r.atender("PLAY", None, 0)
    assert not r.mezclador.sonando
    r.atender("genero", "Jazz", 0)
    assert r.mezclador.sonando and r.mezclador.siguiente is not None and len(r.cache) <= 4

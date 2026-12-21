"""Pruebas sin placa ni audio: python -m pytest tools/musica_ble/test_musica_ble.py"""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parent))
import musica_ble as m

M = m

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


def grabar(mz, seg):
    return np.concatenate([mz.bloque() for _ in range(round(seg * m.RATE / m.BLOQUE))])


def golpes_en(s):
    """Segundos en que empieza cada golpe (100 ms de casi silencio antes)."""
    fuerte = np.flatnonzero(np.abs(s[:, 0]) > 0.02 * m.MAX)
    return [round(i / m.RATE, 2) for i in fuerte[np.diff(fuerte, prepend=-m.RATE) > 0.1 * m.RATE]]


def test_golpe_igual_al_validado():
    import math
    g = m.golpe()
    assert len(g) == 10560 and g.dtype == np.dtype("<i4")
    for i in (0, 50, 191, 400, 3000, 10000, 10559):       # fórmula de anda_audio.beat("madera", 0.68)
        t = i / m.RATE
        env = math.sin(math.pi / 2 * min(1, t / 0.004, (10559 - i) / 960)) ** 2
        f = 2 * math.pi * 392 * t
        v = 0.68 * env * (0.86 * math.exp(-t / 0.047) * math.sin(f) + 0.14 * math.exp(-t / 0.022) * math.sin(f * 2.72))
        assert abs(g[i, 0] - round(m.MAX * v)) <= 1 and g[i, 0] == g[i, 1]


def test_metronomo_a_50_sin_deriva():
    s = grabar(m.Mezclador(m.Metronomo(50)), 60)
    t = golpes_en(s)
    assert len(t) == 50 and all(abs(x - 1.2 * k) < 0.011 for k, x in enumerate(t))
    picos = [np.abs(s[round(1.2 * k * m.RATE):][:9600]).max() for k in range(5)]
    assert picos[0] < picos[1] < picos[2] < picos[3] == picos[4]        # entra suave


def test_metronomo_calla_con_musica_y_vuelve_a_tiempo():
    mz = m.Mezclador(m.Metronomo(50))
    grabar(mz, 5)
    mz.sonar(True)                                          # PLAY, canción aún sin cargar: sigue el metrónomo
    assert golpes_en(grabar(mz, 2.4))
    musica = m.preparar_pcm(tono(1.01, hz=300), None)
    mz.poner(musica)
    grabar(mz, 0.6)
    s = grabar(mz, 5)
    assert np.abs(s).max() <= np.abs(musica).max()          # solo música
    mz.sonar(False)                                         # PAUSE a los 13 s
    s = grabar(mz, 6)
    assert golpes_en(s[m.BLOQUE * 2:])[0] == pytest.approx(13.2 - 13.04, abs=0.02)      # en el compás de siempre
    assert len(golpes_en(s[m.BLOQUE * 2:])) == 5


def test_cambio_de_cancion_sin_golpes():
    mz = m.Mezclador(m.Metronomo(240))
    a, b = m.preparar_pcm(tono(1.01, hz=300), None), m.preparar_pcm(tono(1.01, hz=500), None)
    mz.poner(a); mz.sonar(True); grabar(mz, 1)
    n = mz.metronomo.dados
    mz.poner(b); grabar(mz, 2)
    assert mz.actual is b and mz.metronomo.dados == n


def test_play_de_otra_sesion_no_cuenta(bib):
    d = "[  %s] arduino python3[557]: "
    antes = [d % "10.5" + "[CONEXION] AA Connected=si", d % "20.1" + "#1 de AA: genero=Jazz", d % "20.2" + "#2 de AA: PLAY"]
    e, si = m.estado_inicial(antes, bib, desde=30)
    assert si and not e.sonando and e.genero == "Jazz"
    e, _ = m.estado_inicial(antes + [d % "31.0" + "#3 de AA: PLAY"], bib, desde=30)
    assert e.sonando and e.genero == "Jazz"
    assert m.estado_inicial(antes, bib)[0].sonando           # anda-musica, como siempre


def test_sin_canciones_no_se_rompe():
    e = m.Estado({})
    assert e.aplicar("PLAY") and not e.sonando


# ------------------------------------------------------------------ asistente de voz
def _wav(ruta, segundos=0.3, hz=440):
    import wave
    x = (9000 * np.sin(2 * np.pi * hz * np.arange(int(segundos * M.RATE)) / M.RATE)).astype("<i2")
    with wave.open(str(ruta), "wb") as w:
        w.setnchannels(1), w.setsampwidth(2), w.setframerate(M.RATE)
        w.writeframes(x.tobytes())


def test_voz_volumen_y_graves(tmp_path):
    _wav(tmp_path / "a.wav")
    _wav(tmp_path / "g.wav", hz=60)
    _wav(tmp_path / "corta.wav", segundos=0.01)
    v = M.cargar_voz(tmp_path / "a.wav")
    aire = int(M.VOZ_AIRE * M.RATE)
    assert v.dtype == np.dtype("<i4") and len(v) == int(0.3 * M.RATE) + 2 * aire and not v[:aire].any() and not v[-aire:].any()
    assert 0.1 < np.abs(v).max() / M.MAX <= M.VOZ_PICO + 1e-6
    M.cargar_voz(tmp_path / "corta.wav")


def test_al_hablar_callan_metronomo_y_musica():
    m = M.Mezclador(M.Metronomo(240), andando=False)
    cancion = np.full((M.RATE, 2), 1000, dtype="<i4")
    m.poner(cancion)
    m.sonar(True)
    assert not any(m.bloque().any() for _ in range(40))          # antes de anclar, silencio aunque la app pida música
    m.decir(np.full(2 * M.BLOQUE, 7, dtype="<i4"))
    m.andar()
    assert (m.bloque() == 7).all() and (m.bloque() == 7).all()   # solo la voz
    m.bloque()
    assert (m.bloque() == 1000).all()                            # y la música sigue
    m.sonar(False)
    m.bloque()
    assert any(m.bloque().any() for _ in range(40))              # en pausa vuelve el metrónomo


def test_frase_nueva_espera_y_la_despedida_corta():
    m = M.Mezclador()
    uno, dos, tres = (np.full(3 * M.BLOQUE, k, dtype="<i4") for k in (1000, 2000, 3000))
    m.decir(uno)
    m.bloque()
    m.decir(dos)
    m.decir(tres)
    assert (m.bloque() == 1000).all() and (m.bloque() == 1000).all() and (m.bloque() == 3000).all()
    m.decir(uno, ya=True)
    b = m.bloque()
    assert b[0, 0] == 3000 and b[-1, 0] == 0 and (m.bloque() == 1000).all()


def test_asistente_dice_fin_y_cierra(tmp_path):
    import threading
    _wav(tmp_path / "fin.wav", 0.05)
    m, fin = M.Mezclador(andando=False), threading.Event()
    h = threading.Thread(target=M.asistente, args=(["decir no_existe\n", "andar\n", "raro\n", "fin fin\n"], m, tmp_path, fin.set), daemon=True)
    h.start()
    sono = False
    for _ in range(3000):
        sono |= bool(m.bloque().any())
        if fin.wait(0.001):
            break
    assert sono and fin.is_set() and m.andando

"""Resumen de marcha de anda-go: módulo y comando (contra una placa simulada, sin red ni gafas)."""
import json
import os
from pathlib import Path
import stat
import subprocess
import sys

import numpy as np
import pytest

from anda_ar_v03 import gait_session as G

REPO = Path(__file__).resolve().parents[3]


def caminata(pasos=40, dt=0.85, largo=0.42, quieto=4.0, fs=200.0, pausa=None, vaiven=True):
    """Cabeza que avanza `largo` por paso, con el vaivén de velocidad y altura de cada apoyo. Devuelve t, p."""
    dur = pasos * dt
    partes = [(quieto, 0.0), (dur, 1.0)] if pausa is None else [(quieto, 0.0), (dur / 2, 1.0), (pausa, 0.0), (dur / 2, 1.0)]
    t, p, x, t0, fase = [], [], 0.0, 100.0, 0.0
    for d, on in partes + [(quieto, 0.0)]:
        for _ in range(int(d * fs)):
            fase += on * 2 * np.pi / dt / fs
            v = on * (largo / dt) * (1 + (0.3 * np.cos(fase) if vaiven else 0))
            x += v / fs
            t.append(t0); p.append([x, 0.0, -on * 0.01 * np.cos(fase) if vaiven else 0.0]); t0 += 1 / fs
    return np.array(t), np.array(p)


def analizar(t, p, e=None, ok=None):
    return G.analizar(t, p, np.zeros(len(t), int) if e is None else e, np.ones(len(t), bool) if ok is None else ok)


@pytest.mark.parametrize("dt,largo", [(0.85, 0.42), (0.6, 0.55), (0.9, 0.2), (0.45, 0.25)])
def test_cuenta_mide_y_distingue_cortos_de_largos(dt, largo):
    r = analizar(*caminata(dt=dt, largo=largo))
    assert abs(len(r["pasos"]) - 40) <= 2
    assert r["distancia_m"] == pytest.approx(40 * largo, rel=0.05)
    assert np.median([x["largo"] for x in r["pasos"] if x["largo"]]) == pytest.approx(largo, rel=0.08)
    assert np.median([x["dt"] for x in r["pasos"] if x["dt"]]) == pytest.approx(dt, rel=0.05)
    assert r["pausas"] == []


def test_quieto_no_da_pasos():
    rng = np.random.default_rng(1)
    t = np.arange(0, 60, 0.005)
    balanceo = np.stack([0.02 * np.sin(2 * np.pi * 0.2 * t), 0.015 * np.sin(2 * np.pi * 0.15 * t), 0.002 * np.sin(2 * np.pi * t)], 1)
    r = analizar(t, balanceo + rng.normal(0, 0.0005, balanceo.shape))
    assert r["pasos"] == [] and r["distancia_m"] == 0 and r["andando_s"] == 0


def test_agachar_la_cabeza_parado_no_es_un_paso(tmp_path):
    """Prueba del 16-dic: bajar la mirada antes de andar movía las gafas 13 cm."""
    t = np.arange(100, 120, 0.005)
    u = np.clip((t - 108) / 0.9, 0, 1)
    incl = np.radians(45) * u * u * (3 - 2 * u)                     # 45° en 0,9 s girando alrededor del cuello
    q = np.stack([np.cos(incl / 2), np.sin(incl / 2), 0 * t, 0 * t], 1)
    gafas = G.al_cuello(np.zeros((len(t), 3)), q) * -1               # cuello quieto en el origen
    assert np.ptp(gafas[:, 2]) > 0.08
    with open(tmp_path / "motor.jsonl", "w") as f:
        for a, b, c in zip(t, gafas, q):
            f.write(json.dumps({"k": "p", "t": int(a * 1e9), "p": list(b), "q": list(c), "valid": 1, "e": 0}, separators=(",", ":")) + "\n")
    r = G.leer_motor(tmp_path / "motor.jsonl")
    assert np.ptp(r[1], axis=0).max() < 1e-3 and analizar(*r)["pasos"] == []    # el cuello no se ha movido
    assert G.al_cuello(np.zeros((1, 3)), np.array([[1.0, 0, 0, 0]]))[0] == pytest.approx([0, 0.10, -0.15])   # atrás y abajo


def test_cambio_de_peso_antes_de_arrancar_no_es_un_paso(monkeypatch):
    """Visto en las cámaras (P02, 16-dic 14:41, 33,2 s): pies juntos y el cuerpo se balancea antes del primer paso."""
    t = np.arange(0, 20, 1 / G.FS)
    def tramo(pasos, vel):
        tr = G.Tramo.__new__(G.Tramo)
        tr.t, tr.v, tr.pasos = t, np.interp(t, np.array(pasos) + G.DESFASE_APOYO_S, vel), np.array(pasos, float)
        tr.andando, tr.recorrido = np.ones(len(t), bool), t * 0.3
        return tr
    def contar(*a):
        monkeypatch.setattr(G, "cortar", lambda *_: [tramo(*a)])
        return [x["t"] for x in analizar(t, np.zeros((len(t), 3)))["pasos"]]
    assert contar([5, 6, 7, 8], [0.13, 0.3, 0.4, 0.4]) == [6, 7, 8]
    assert contar([5, 6, 7, 8], [0.13] * 4) == [6, 7, 8]              # marcha muy lenta: pierde uno, no todos
    assert contar([5, 6, 7, 8], [0.2, 0.13, 0.13, 0.2]) == [5, 6, 7, 8]


def test_pausa_entre_dos_tramos():
    r = analizar(*caminata(pausa=5.0))
    assert len(r["pausas"]) == 1 and 3.5 < r["pausas"][0][1] < 6.0
    assert all(x["dt"] is None or x["dt"] < 2 for x in r["pasos"])   # el hueco de la pausa no cuenta como paso largo


def test_perdida_y_salto_no_inventan_distancia():
    t, p = caminata()
    n = len(t) // 2
    p = p.copy(); p[n:] += [25.0, -8.0, 0.0]           # el motor reinicia el mundo en otro sitio
    e = np.zeros(len(t), int); e[n:] = 1
    ok = np.ones(len(t), bool); ok[n - 200:n] = False  # 1 s sin seguimiento
    r = analizar(t, p, e, ok)
    assert r["distancia_m"] < 40 * 0.42 * 1.03 and r["seguido_s"] < r["duracion_s"] - 0.9
    assert max(x["largo"] for x in r["pasos"] if x["largo"]) < 0.8


def escribir(carpeta, t, p, ancla=3.0):
    carpeta.mkdir(parents=True, exist_ok=True)
    with open(carpeta / "motor.jsonl", "w") as f:
        f.write('{"k":"calib"}\n')
        for a, b in zip(t, p):
            f.write(json.dumps({"k": "p", "t": int(a * 1e9), "p": list(b), "q": [1, 0, 0, 0], "valid": 1, "e": 0}, separators=(",", ":")) + "\n")
        f.write('{"k":"p","t":99')                     # línea cortada por un apagón
    with open(carpeta / "lines.jsonl", "w") as f:
        f.write(json.dumps({"mono_ns": int(t[0] * 1e9), "lab": "sin anclar: comprobando quietud", "quads": []}) + "\n")
        f.write(json.dumps({"mono_ns": int((t[0] + ancla) * 1e9), "lab": "líneas en pantalla", "quads": [[0]]}) + "\n")
    (carpeta / "sesion.json").write_text(json.dumps({"nombre": carpeta.name, "participante": "P99"}, indent=2))


def test_resumen_de_carpeta(tmp_path):
    escribir(tmp_path / "s", *caminata())
    (tmp_path / "s/audio.txt").write_text("metronomo=fijo\nbpm=50\n")
    r = G.resumir(tmp_path / "s")
    assert r["calidad"] == "buena" and r["lineas_pct"] == 100 and r["metronomo_bpm"] == 50 and r["perfil"] == "P99"
    assert r["pasos"] == len(r["detalle_pasos"]) and r["detalle_pasos"][0][1] is None
    assert len(json.dumps(r)) < 4000


def test_la_despedida_no_cuenta(tmp_path):
    """El servicio deja en fin.txt el momento de DETENER; las gafas siguen abiertas unos segundos mientras se despide."""
    t, p = caminata()
    escribir(tmp_path, t, p)
    entero = G.resumir(tmp_path)
    (tmp_path / "fin.txt").write_text(f"{t[-1] - 10:.3f}\n")
    corto = G.resumir(tmp_path)
    assert corto["duracion_s"] == pytest.approx(entero["duracion_s"] - 10, abs=0.1) and corto["pasos"] < entero["pasos"]
    (tmp_path / "fin.txt").write_text("")
    assert G.resumir(tmp_path) == entero


@pytest.mark.parametrize("contenido", [None, "", "basura\n"])
def test_sin_datos_no_falla(tmp_path, contenido):
    if contenido is None:
        (tmp_path / "motor.jsonl").write_text("")
    else:
        (tmp_path / "motor.jsonl").write_text(contenido); (tmp_path / "lines.jsonl").write_text(contenido)
    r = G.resumir(tmp_path)
    assert r["calidad"] == "sin datos" and r["pasos"] == 0 and r["cadencia_ppm"] is None
    assert "Sin datos" in G.texto(r)


SSH = """#!/bin/bash
# placa simulada: ejecuta la orden aquí, con HOME en la carpeta de prueba
while [ $# -gt 0 ]; do case "$1" in -n) shift ;; -o) shift 2 ;; *) break ;; esac; done
shift
export HOME="$PLACA" PATH="$PLACA/bin:$PATH"; cd "$HOME"
case "$*" in *'/sys/bus/usb'*) exit 0 ;; esac
exec bash -c "$*"
"""
LAB = """#!/bin/bash
case "$1" in
  start) n=2026-12-16_12-00-00_P99_go; echo "$*" > "$HOME/args"; mkdir -p ~/ANDA-LAB/sesiones; cp -R "$HOME/molde" ~/ANDA-LAB/sesiones/$n
         sed -i.b "s/molde/$n/" ~/ANDA-LAB/sesiones/$n/sesion.json; echo $n > ~/ANDA-LAB/ultima; touch ~/activo ;;
  estado) echo '{"armed": true}' ;;
  stop) rm -f ~/activo ;;
esac
"""


def ejecutable(p, s):
    p.parent.mkdir(parents=True, exist_ok=True); p.write_text(s); p.chmod(p.stat().st_mode | stat.S_IXUSR)


@pytest.fixture
def placa(tmp_path):
    h = tmp_path / "placa"
    ejecutable(tmp_path / "bin/ssh", SSH)
    ejecutable(tmp_path / "bin/say", "#!/bin/bash\n")
    ejecutable(h / "bin/systemctl", '#!/bin/bash\ncase "$*" in *is-active*) [ -f ~/activo ] ;; esac\n')
    ejecutable(h / "bin/systemd-run", "#!/bin/bash\n")
    ejecutable(h / "bin/pgrep", "#!/bin/bash\nexit 1\n")
    ejecutable(h / "ANDA-LAB/anda-lab", LAB)
    (h / "ANDA-LAB/VERSION").write_text("macos-v0.3.6-rc.1-107-gcb26949\n")
    (h / "ANDA-LAB/lab.env").write_text(f"PYTHON_BIN={sys.executable}\n")
    escribir(h / "molde", *caminata())
    (tmp_path / "datos/P99").mkdir(parents=True)
    (tmp_path / "datos/P99/perfil.txt").write_text("codigo=P99\nnombre=Prueba\nestatura_cm=170\nojos_m=1.63\n")
    env = dict(os.environ, PATH=f"{tmp_path/'bin'}:{os.environ['PATH']}", PLACA=str(h), ANDA_PRUEBAS_DIR=str(tmp_path / "datos"), ANDA_LAB_HOST="falsa")
    correr = lambda *a: subprocess.run([str(REPO / "scripts/anda-go"), *a], env=env, capture_output=True, text=True, timeout=120, stdin=subprocess.DEVNULL)
    return h, tmp_path / "datos/P99/resumenes-go", correr


def test_comando_completo(placa):
    h, salida, correr = placa
    # sin terminal no hay teclas: la sesión termina porque ANDA deja de estar en marcha
    ejecutable(h / "bin/systemctl", '#!/bin/bash\ncase "$*" in *is-active*) [ -f ~/activo ] && { n=$(cat ~/n 2>/dev/null || echo 0); echo $((n+1)) > ~/n; [ $n -lt 1 ] || rm -f ~/activo; } ;; esac\n')
    r = correr("P99", "--sin-audio", "--minutos", "1")
    assert r.returncode == 0, r.stdout + r.stderr
    assert "--sin-grabar" in (h / "args").read_text() and "Pasos:" in r.stdout
    j = list(salida.glob("*.json")); assert len(j) == 1
    d = json.loads(j[0].read_text()); assert abs(d["pasos"] - 40) <= 2 and "Prueba" not in j[0].read_text()
    assert json.loads((h / "anda-go/salida/ultima.json").read_text()) == d
    assert list((h / "ANDA-LAB/sesiones").iterdir()) == []      # sin datos crudos en la placa


def test_pendientes_y_fallo_conserva_la_sesion(placa):
    h, salida, correr = placa
    s = h / "ANDA-LAB/sesiones/2026-12-16_12-30-00_P99_go"; otra = h / "ANDA-LAB/sesiones/2026-12-16_12-31-00_P99_marcha"
    escribir(s, *caminata()); escribir(otra, *caminata())
    (h / "ANDA-LAB/lab.env").write_text("PYTHON_BIN=/usr/bin/false\n")
    r = correr("pendientes"); assert r.returncode != 0 and s.exists() and not list(salida.glob("*.json"))
    (h / "ANDA-LAB/lab.env").write_text(f"PYTHON_BIN={sys.executable}\n")
    r = correr("pendientes", "--revisar"); assert r.returncode == 0, r.stdout + r.stderr
    assert (salida / "revisar" / s.name / "motor.jsonl").stat().st_size > 1000
    assert not s.exists() and otra.exists() and len(list(salida.glob("*.json"))) == 1

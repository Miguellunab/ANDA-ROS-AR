"""Comando anda-musica contra la placa simulada de anda-go (sin red, gafas ni audio). El reproductor: tools/musica_ble/."""
import hashlib
import json
import os
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from test_gait_session import REPO, SSH, ejecutable, placa  # noqa: F401  (placa es un fixture)

MUSICA = """case "$*" in
  *'/proc/asound/cards'*) exit 0 ;;
  *volumen.py*) echo 'volumen leído 8/8'; exit 0 ;;
  *'sha256sum ~/'*|*'cat ~/anda-musica/musica '*) ;;
  *'musica iniciar'*) echo "$*" > ~/musica_args; touch ~/suena; exit ${FALLA:-0} ;;
  *'musica ver'*) echo '12:00:00 genero=Rock -> SUENA: Rock'; while [ -f ~/suena ]; do sleep 0.1; done; echo '12:00:09 fin'; exit 0 ;;
  *'musica parar'*) rm -f ~/suena; exit 0 ;;
  *'musica_ble.py --lista'*) exit 0 ;;
esac
exec bash -c"""


def montar(placa, **extra):
    h, salida, _ = placa
    raiz = h.parent
    ejecutable(raiz / "bin/ssh", SSH.replace("exec bash -c", MUSICA))
    ejecutable(h / "bin/sha256sum", '#!/bin/bash\nexec shasum -a 256 "$@"\n')
    src = REPO / "tools/oficina_audio"
    audio = h / "anda-oficina-audio"
    for n in ("preparar", "metronomo", "cta.so"):
        ejecutable(audio / n, "#!/bin/bash\n")
    ejecutable(audio / "anda-lab-audio", '#!/bin/bash\nexec ~/ANDA-LAB/anda-lab "$@"\n')
    (audio / "TOOLS.sha").write_text(hashlib.sha256(b"".join((src / n).read_bytes() for n in ("native.sh", "metronomo", "preparar"))).hexdigest())
    # ANDA deja de estar en marcha a la tercera consulta; el servicio BLE siempre está
    ejecutable(h / "bin/systemctl", '#!/bin/bash\ncase "$*" in *anda-ble-gatt*) exit ${SIN_BLE:-0} ;; *is-active*) [ -f ~/activo ] && '
               '{ n=$(cat ~/n 2>/dev/null || echo 0); echo $((n+1)) > ~/n; [ $n -lt 1 ] || rm -f ~/activo; } ;; esac\n')
    env = dict(os.environ, PATH=f"{raiz / 'bin'}:{os.environ['PATH']}", PLACA=str(h), ANDA_PRUEBAS_DIR=str(raiz / "datos"), ANDA_LAB_HOST="falsa", **extra)
    return h, salida, lambda *a: subprocess.run([str(REPO / "scripts/anda-musica"), *a], env=env, capture_output=True, text=True, timeout=120, stdin=subprocess.DEVNULL)


def test_sesion_completa(placa):
    h, salida, correr = montar(placa)
    r = correr("P99", "--minutos", "1", "--nivel", "-24")
    assert r.returncode == 0, r.stdout + r.stderr
    assert (h / "musica_args").read_text().split()[-1] == "-24" and not (h / "suena").exists()
    assert "♪ 12:00:00 genero=Rock" in r.stdout and "♪ 12:00:09 fin" in r.stdout and "Pasos:" in r.stdout
    for n in ("musica", "musica_ble.py"):
        assert (h / "anda-musica" / n).read_bytes() == (REPO / "tools/musica_ble" / n).read_bytes()
    d = json.loads(next(salida.glob("*.json")).read_text())
    assert d["metronomo_bpm"] is None and json.loads((h / "anda-go/salida/ultima.json").read_text()) == d


def test_si_la_musica_falla_siguen_las_lineas(placa):
    _, salida, correr = montar(placa, FALLA="1")
    r = correr("P99", "--minutos", "1")
    assert r.returncode == 0 and "la música NO arrancó" in r.stderr and len(list(salida.glob("*.json"))) == 1


def test_sin_bluetooth_no_arranca(placa):
    h, _, correr = montar(placa, SIN_BLE="3")
    r = correr("P99", "--minutos", "1")
    assert r.returncode != 0 and "anda-ble-gatt" in r.stderr and not (h / "args").exists()


def test_opciones(placa):
    _, _, correr = montar(placa)
    assert "teléfono manda la música" in correr("--help").stdout
    assert correr("P99", "--nivel", "0").returncode != 0 and correr("P99", "--bpm", "50").returncode != 0

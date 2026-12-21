#!/bin/bash
# Quita la consola de las gafas desde el encendido. Necesita sudo una sola vez:  sudo pantalla_arranque.sh instalar | quitar
# Pone la pantalla principal en modo gráfico (el sistema deja de escribir en ella) y dibuja ANDA mientras carga el servicio.
# También quita la espera del menú de arranque (15 s) y calla los mensajes del kernel: solo cambia loader.conf y la línea «options»
# de la entrada en uso, y deja al lado el original (*.antes-anda). La placa sigue accesible por SSH, puerto serie y Ctrl+Alt+F2.
set -euo pipefail
[ "$(id -u)" = 0 ] || { echo "Hace falta sudo" >&2; exit 1; }
AQUI="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
LIB=/usr/local/lib/anda-pantalla
UNIT=/etc/systemd/system/anda-pantalla.service
cargador() {   # cargador rapido|normal
  python3 -I - "$1" "${ANDA_LOADER:-/boot/efi/loader}" <<'P'
import os, re, shutil, sys
from pathlib import Path
modo, base = sys.argv[1], Path(sys.argv[2])
CALLADO = " quiet loglevel=3 systemd.show_status=false udev.log_level=3 vt.global_cursor_default=0"
conf = base / "loader.conf"
entradas = list((base / "entries").glob("*-arduino1+-audio.conf"))
if len(entradas) != 1 or not conf.is_file():
    sys.exit("No reconozco el cargador de arranque: no se ha cambiado nada en él")
entrada = entradas[0]

def unica(patron, texto, archivo):
    if len(re.findall(patron, texto, re.M)) != 1:
        sys.exit(f"{archivo.name} no es como se esperaba: no se ha cambiado nada en el cargador")

t_conf, t_ent = conf.read_text(), entrada.read_text()
unica(r"^timeout[ \t]+\S+[ \t]*$", t_conf, conf)
unica(r"^options[ \t]+.*root=.*$", t_ent, entrada)
n_ent = t_ent.replace(CALLADO, "")
espera = "0"
if modo == "rapido":
    n_ent = re.sub(r"^(options[ \t]+.*?)[ \t]*$", lambda m: m[1] + CALLADO, n_ent, flags=re.M)
else:
    viejo = conf.with_name(conf.name + ".antes-anda")
    espera = re.search(r"^timeout[ \t]+(\S+)", (viejo if viejo.exists() else conf).read_text(), re.M)[1]
n_conf = re.sub(r"^timeout[ \t]+\S+[ \t]*$", f"timeout {espera}", t_conf, flags=re.M)
for archivo, antes, nuevo in ((entrada, t_ent, n_ent), (conf, t_conf, n_conf)):
    if antes == nuevo: continue
    copia = archivo.with_name(archivo.name + ".antes-anda")
    if not copia.exists(): shutil.copyfile(archivo, copia)
    tmp = archivo.with_name(archivo.name + ".nuevo")     # el original sigue entero hasta que el nuevo está en disco
    with tmp.open("w") as f:
        f.write(nuevo); f.flush(); os.fsync(f.fileno())
    os.sync(); os.replace(tmp, archivo); os.sync()
    assert archivo.read_text() == nuevo
if modo == "normal":
    for archivo in (entrada, conf): archivo.with_name(archivo.name + ".antes-anda").unlink(missing_ok=True)
P
}
case "${1:-}" in
  instalar)
    install -d -m 755 "$LIB"
    ( cd "$AQUI" && python3 -B -c '
import sys, gzip; from pantalla import dibujar
gzip.open(sys.argv[1], "wb").write(dibujar("cargando").tobytes("raw", "BGRX"))' "$LIB/cargando.gz" )
    cat > "$LIB/arranque.py" <<'P'
import fcntl, gzip, sys, time
KDSETMODE, KD_TEXT, KD_GRAPHICS = 0x4B3A, 0, 1
with open("/dev/tty1", "r+b", buffering=0) as t:
    if sys.argv[1:] == ["texto"]:
        fcntl.ioctl(t, KDSETMODE, KD_TEXT); sys.exit()
    t.write(b"\033[?25l\033[2J\033[H")
    fcntl.ioctl(t, KDSETMODE, KD_GRAPHICS)
imagen = gzip.open("/usr/local/lib/anda-pantalla/cargando.gz").read()
for _ in range(150):     # sin gafas todavía no hay pantalla
    try:
        if open("/sys/class/graphics/fb0/virtual_size").read().strip() == "1920,1080" and open("/sys/class/graphics/fb0/stride").read().strip() == "7680":
            with open("/dev/fb0", "r+b") as f: f.write(imagen)
            break
    except OSError: pass
    time.sleep(0.2)
P
    cat > "$UNIT" <<'U'
[Unit]
Description=ANDA - imagen en las gafas en lugar de la consola
DefaultDependencies=no
Before=getty@tty1.service user@1000.service
Conflicts=getty@tty1.service shutdown.target

[Service]
Type=simple
RemainAfterExit=yes
ExecStart=/usr/bin/python3 -I /usr/local/lib/anda-pantalla/arranque.py
ExecStop=/usr/bin/python3 -I /usr/local/lib/anda-pantalla/arranque.py texto

[Install]
WantedBy=sysinit.target
U
    systemctl daemon-reload
    systemctl mask --now getty@tty1.service
    systemctl enable --now anda-pantalla.service
    cargador rapido
    echo "Listo. Se nota al volver a encender la placa." ;;
  quitar)
    cargador normal || true
    systemctl disable --now anda-pantalla.service 2>/dev/null || true
    rm -rf "$LIB" "$UNIT"
    systemctl daemon-reload
    systemctl unmask getty@tty1.service
    systemctl start getty@tty1.service
    echo "Vuelve la consola." ;;
  *) echo "Uso: sudo $0 instalar | quitar" >&2; exit 2 ;;
esac

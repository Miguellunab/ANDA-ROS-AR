#!/usr/bin/env python3
"""Servicio ANDA: siempre encendido en la placa. Recibe órdenes por BLE (app) y por un socket local (pruebas) y maneja la sesión."""
import os
from pathlib import Path
import signal
import socket

import dbus
import dbus.mainloop.glib
from gi.repository import GLib

from ble import Ble
from nucleo import Config, Servicio, log
from pantalla import Pantalla, cual_toca

SOCKET = Path(os.environ.get("XDG_RUNTIME_DIR", "/tmp")) / "anda-servicio.sock"
LISTO = SOCKET.with_suffix(".listo")     # lo espera anda-prioridad (arranque_rapido.sh)
TICK_MS = 100


def main():
    dbus.mainloop.glib.DBusGMainLoop(set_as_default=True)
    bucle = GLib.MainLoop()
    s = Servicio(Config.de_la_placa())
    ble = Ble(dbus.SystemBus(), s.recibir, s.trama_estado, log)
    s.avisar = ble.enviar
    pantalla = Pantalla(log=log)

    SOCKET.unlink(missing_ok=True)
    LISTO.unlink(missing_ok=True)
    local = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    local.bind(str(SOCKET))
    os.chmod(SOCKET, 0o600)
    local.setblocking(False)

    def por_socket(*_):
        try:
            trama, quien = local.recvfrom(64)
            local.sendto(s.recibir(trama, "local"), quien)
        except (OSError, TypeError):
            pass
        return True

    visto = False

    def cada_tick():
        nonlocal visto
        s.tick()
        visible = bool(ble.visible)
        if visible != visto:
            visto = visible
            log("[BLE] ANDA visible para el teléfono" if visible else "[BLE] ANDA ya no es visible")
        if s.trab_listo and not LISTO.exists():
            LISTO.touch()
            log("[ANDA] lista para iniciar")
        pantalla.mostrar(cual_toca(s.estado, s.error, bool(ble.conectados), visible))
        return True

    GLib.io_add_watch(local.fileno(), GLib.IO_IN, por_socket)
    GLib.timeout_add(TICK_MS, cada_tick)
    for senal in (signal.SIGTERM, signal.SIGINT):
        GLib.unix_signal_add(GLib.PRIORITY_HIGH, senal, bucle.quit)
    log("[ANDA] servicio en marcha")
    try:
        bucle.run()
    finally:
        s.cerrar()
        SOCKET.unlink(missing_ok=True)
        LISTO.unlink(missing_ok=True)
        log("[ANDA] servicio detenido")


if __name__ == "__main__":
    main()

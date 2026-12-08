"""Ventana RGB para el panel integrado. La salida AR usa otro proceso."""

import json
import os
import subprocess
import time

import gi

gi.require_version("Gtk", "4.0")
gi.require_version("Gdk", "4.0")
from gi.repository import Gdk, Gio, GLib, Gtk


def require_unmirrored_panel(connector):
    if "KDE" not in os.environ.get("XDG_CURRENT_DESKTOP", "").split(":"):
        return
    try:
        state = subprocess.check_output(["kscreen-doctor", "-j"], text=True, timeout=3)
        outputs = json.loads(state)["outputs"]
        panel = next(output for output in outputs if output["name"] == connector)
    except (OSError, ValueError, KeyError, StopIteration, subprocess.SubprocessError) as error:
        raise RuntimeError("No se pudo comprobar la duplicación del panel en KDE.") from error
    if panel.get("replicationSource") or any(
        output["enabled"] and output.get("replicationSource") == panel["id"] for output in outputs
    ):
        raise RuntimeError("Usa escritorio extendido para mantener el vídeo exclusivamente en el portátil.")


def show(capture):
    app = Gtk.Application(application_id="org.anda.VitureRGB", flags=Gio.ApplicationFlags.NON_UNIQUE)
    errors = []

    def start(application):
        display = Gdk.Display.get_default()
        if display is None:
            errors.append("No hay sesión gráfica disponible.")
            application.quit()
            return
        panels = [screen for screen in display.get_monitors()
                  if (screen.get_connector() or "").startswith(("eDP", "LVDS", "DSI"))]
        if len(panels) != 1:
            errors.append("No se pudo identificar un único panel integrado para el vídeo.")
            application.quit()
            return
        panel = panels[0]
        try:
            require_unmirrored_panel(panel.get_connector())
        except RuntimeError as error:
            errors.append(str(error))
            application.quit()
            return
        picture = Gtk.Picture(content_fit=Gtk.ContentFit.CONTAIN)
        window = Gtk.ApplicationWindow(application=application, title="VITURE RGB frontal", child=picture)
        window.fullscreen_on_monitor(panel)
        panel.connect("invalidate", lambda *_: application.quit())
        keys = Gtk.EventControllerKey()

        def close_on_escape(_controller, key, *_):
            if key == Gdk.KEY_Escape:
                application.quit()
                return True
            return False

        keys.connect("key-pressed", close_on_escape)
        window.add_controller(keys)
        window.present()
        deadline = time.monotonic() + 5
        received = False

        def update():
            nonlocal deadline, received
            try:
                frame = capture.read()
                if frame:
                    data = GLib.Bytes.new(frame.data)
                    if frame.stride is None:
                        texture = Gdk.Texture.new_from_bytes(data)
                    else:
                        texture = Gdk.MemoryTexture.new(frame.width, frame.height, Gdk.MemoryFormat.R8G8B8,
                                                        data, frame.stride)
                    picture.set_paintable(texture)
                    deadline = time.monotonic() + 5
                    if not received:
                        print(f"Vídeo frontal {frame.width}x{frame.height} en {panel.get_connector()}", flush=True)
                        received = True
                elif time.monotonic() >= deadline:
                    raise RuntimeError("No llegaron fotogramas en 5 s.")
                return True
            except (RuntimeError, GLib.Error) as error:
                errors.append(str(error))
                application.quit()
                return False

        def place():
            surface = window.get_surface()
            if not surface or display.get_monitor_at_surface(surface) != panel or not window.is_fullscreen():
                errors.append("La ventana de vídeo no está a pantalla completa en el panel integrado.")
                application.quit()
            else:
                GLib.timeout_add(16, update)
            return GLib.SOURCE_REMOVE

        GLib.timeout_add(750, place)

    app.connect("activate", start)
    app.run([])
    if errors:
        raise RuntimeError(errors[0])

#!/usr/bin/env python3
"""Patrones ANDA y composición AR sobre fondo negro, sin captura ni SDK."""

import argparse
import math
import os
from pathlib import Path
import re
import signal
import time

import gi

gi.require_version("Gtk", "4.0")
gi.require_version("Gdk", "4.0")
gi.require_version("GLibUnix", "2.0")
gi.require_foreign("cairo")
from gi.repository import Gdk, Gio, GLib, GLibUnix, Gtk

from spatial import PORT, Receiver, load_optics, synthetic


PATTERNS = ("line", "lines", "cross", "grid")


def patterns(name):
    if name == "line":
        return [((0.24, 0.58), (0.76, 0.58))]
    if name == "lines":
        return [((0.5 - w, y), (0.5 + w, y))
                for y, w in ((0.56, 0.14), (0.63, 0.19), (0.73, 0.25))]
    if name == "cross":
        return [((0.46, 0.5), (0.54, 0.5)), ((0.5, 0.44), (0.5, 0.56))]
    return [segment for index in range(2, 9)
            for segment in (((index / 10, 0.2), (index / 10, 0.8)),
                            ((0.2, index / 10), (0.8, index / 10)))]


def rgb(value):
    if not re.fullmatch(r"#?[0-9a-fA-F]{6}", value):
        raise argparse.ArgumentTypeError("Usa RRGGBB.")
    hex_color = value.removeprefix("#")
    return tuple(int(hex_color[i:i + 2], 16) / 255 for i in range(0, 6, 2))


class Overlay:
    def __init__(self, args, receiver, optics):
        self.args, self.receiver, self.optics = args, receiver, optics
        self.pattern = args.pattern
        self.x, self.y, self.scale, self.thickness, self.color = args.x, args.y, args.scale, args.thickness, args.color
        self.hidden = args.blank
        self.placed = args.window
        self.first_frame = True
        self.start = time.monotonic()
        self.area = Gtk.DrawingArea()
        self.area.set_draw_func(self.draw)
        self.area.set_cursor_from_name("none")

    def draw(self, _area, cr, width, height):
        cr.set_source_rgb(0, 0, 0)
        cr.paint()
        if self.first_frame:
            print(f"Lienzo {width}x{height} unidades lógicas", flush=True)
            self.first_frame = False
        pose, lines, eyes = None, (), self.optics
        if self.args.source == "synthetic":
            pose, lines, eyes = synthetic(time.monotonic() - self.start, self.args.sbs)
        elif self.receiver:
            pose, lines = self.receiver.latest()
        if self.hidden or not self.placed:
            return

        eye_width = width / (2 if self.args.sbs else 1)
        views = ("left", "right") if self.args.sbs else ("mono",)
        for index, view in enumerate(views):
            if self.args.eye and view != self.args.eye:
                continue
            if self.args.source == "static":
                segments = [(a, b, 1.0) for a, b in patterns(self.pattern)]
            else:
                segments = []
                if pose:
                    for a, b, alpha in lines:
                        projected = eyes[index].project(pose.to_glasses(a), pose.to_glasses(b))
                        if projected:
                            segments.append((*projected, alpha))
            cr.save()
            cr.translate(index * eye_width, 0)
            cr.rectangle(0, 0, eye_width, height)
            cr.clip()
            cr.set_line_width(self.thickness)
            for a, b, alpha in segments:
                cr.set_source_rgba(*self.color, alpha)
                cr.move_to(*self.pixel(a, eye_width, height))
                cr.line_to(*self.pixel(b, eye_width, height))
                cr.stroke()
            cr.restore()

    def pixel(self, point, width, height):
        u, v = point
        return ((0.5 + (u - 0.5) * self.scale) * width + self.x,
                (0.5 + (v - 0.5) * self.scale) * height + self.y)

    def blank(self):
        self.hidden = True
        self.area.queue_draw()
        return GLib.SOURCE_CONTINUE

    def key(self, _controller, key, _code, modifiers, app):
        key = Gdk.keyval_to_lower(key)
        directions = {Gdk.KEY_Left: (-1, 0), Gdk.KEY_Right: (1, 0),
                      Gdk.KEY_Up: (0, -1), Gdk.KEY_Down: (0, 1)}
        if key == Gdk.KEY_Escape:
            app.quit()
        elif key == Gdk.KEY_space:
            self.hidden = not self.hidden
        elif key in (Gdk.KEY_1, Gdk.KEY_2, Gdk.KEY_3, Gdk.KEY_4) and self.args.source == "static":
            self.pattern = PATTERNS[key - Gdk.KEY_1]
        elif key in directions:
            step = 1 if modifiers & Gdk.ModifierType.SHIFT_MASK else 8
            x, y = directions[key]
            self.x += x * step
            self.y += y * step
        elif key in (Gdk.KEY_plus, Gdk.KEY_equal, Gdk.KEY_minus):
            self.scale = min(8, max(0.1, self.scale * (0.9 if key == Gdk.KEY_minus else 1 / 0.9)))
        elif key in (Gdk.KEY_bracketleft, Gdk.KEY_bracketright):
            self.thickness = min(64, max(1, self.thickness + (-1 if key == Gdk.KEY_bracketleft else 1)))
        elif key == Gdk.KEY_c:
            colors = (self.args.color, (0.2, 1.0, 0.0), (0.0, 0.55, 0.1))
            self.color = colors[(colors.index(self.color) + 1) % len(colors)]
        elif key == Gdk.KEY_r:
            self.x, self.y, self.scale = self.args.x, self.args.y, self.args.scale
            self.thickness, self.color = self.args.thickness, self.args.color
        elif key == Gdk.KEY_Return and self.pattern == "cross" and self.args.source == "static":
            print(f"UV centro por vista: {0.5 + self.x / self.eye_width:.8f} "
                  f"{0.5 + self.y / self.height:.8f}", flush=True)
        else:
            return False
        self.area.queue_draw()
        return True

    @property
    def eye_width(self):
        return max(1, self.area.get_width() / (2 if self.args.sbs else 1))

    @property
    def height(self):
        return max(1, self.area.get_height())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    target = parser.add_mutually_exclusive_group(required=True)
    target.add_argument("--list", action="store_true", help="Enumera salidas visibles para GTK")
    target.add_argument("--output", help="Conector GDK, por ejemplo HDMI-A-1")
    target.add_argument("--window", action="store_true", help="Vista previa de escritorio")
    parser.add_argument("--pattern", choices=PATTERNS, default="lines")
    parser.add_argument("--source", choices=("static", "synthetic", "live"), default="static")
    parser.add_argument("--optics", type=Path)
    parser.add_argument("--port", type=int, default=PORT)
    parser.add_argument("--world-frame", default="odom")
    parser.add_argument("--sbs", action="store_true")
    parser.add_argument("--eye", choices=("left", "right"))
    parser.add_argument("--blank", action="store_true")
    parser.add_argument("--x", type=float, default=0)
    parser.add_argument("--y", type=float, default=0)
    parser.add_argument("--scale", type=float, default=1)
    parser.add_argument("--thickness", type=float, default=4)
    parser.add_argument("--color", type=rgb, default="00ff00")
    args = parser.parse_args()
    if args.eye and (not args.sbs or args.source != "static"):
        parser.error("--eye se usa con --sbs y patrones estáticos.")
    if args.source == "live" and (not args.optics or not args.output):
        parser.error("La proyección real requiere --output y un perfil --optics medido.")
    if not all(math.isfinite(v) for v in (args.x, args.y, args.scale, args.thickness)):
        parser.error("Los ajustes deben ser finitos.")
    if not (0.1 <= args.scale <= 8 and 1 <= args.thickness <= 64 and 1 <= args.port <= 65535):
        parser.error("Escala, grosor o puerto fuera de rango.")

    Gtk.init()
    display = Gdk.Display.get_default()
    if display is None:
        parser.exit(1, "No hay sesión gráfica disponible.\n")
    monitors = display.get_monitors()
    if args.list:
        print(f"Backend: {display.__gtype__.name}")
        for monitor in monitors:
            geom = monitor.get_geometry()
            print(f"{monitor.get_connector()} · {monitor.get_model()} · "
                  f"{geom.width}x{geom.height}+{geom.x}+{geom.y} (lógico) · {monitor.get_refresh_rate() / 1000:g} Hz")
        return
    monitor = next((m for m in monitors if m.get_connector() == args.output), None)
    if args.output and monitor is None:
        parser.exit(1, "La salida pedida no está visible. En KDE usa modo extendido y verifica con --list.\n")

    receiver, optics = None, None
    if monitor:
        geom = monitor.get_geometry()
        factor = monitor.get_scale()
        if args.sbs and (geom.width * factor, geom.height * factor) not in ((3840, 1080), (3840, 1200)):
            parser.exit(1, "SBS requiere un modo extendido activo de 3840×1080 o 3840×1200.\n")
        if args.source == "live":
            try:
                size = (round(geom.width * factor / (2 if args.sbs else 1)), round(geom.height * factor))
                optics = load_optics(args.optics, ("left", "right") if args.sbs else ("mono",), size)
                receiver = Receiver(args.port, args.world_frame)
            except (ValueError, KeyError, TypeError, OSError) as error:
                parser.exit(1, f"{error}\n")

    app = Gtk.Application(application_id="org.anda.VitureAR", flags=Gio.ApplicationFlags.NON_UNIQUE)
    errors = []
    overlay = Overlay(args, receiver, optics)

    def activate(application):
        window = Gtk.ApplicationWindow(application=application, title=f"ANDA VITURE · {args.source}")
        window.set_child(overlay.area)
        window.set_default_size(1000, 600)
        controller = Gtk.EventControllerKey()
        controller.connect("key-pressed", overlay.key, application)
        window.add_controller(controller)
        if monitor:
            window.fullscreen_on_monitor(monitor)
            monitor.connect("invalidate", lambda *_: application.quit())

            def verify():
                surface = window.get_surface()
                actual = display.get_monitor_at_surface(surface) if surface else None
                if actual != monitor or not window.is_fullscreen():
                    overlay.blank()
                    application.quit()
                    errors.append("El compositor no concedió pantalla completa en la salida solicitada.")
                else:
                    overlay.placed = True
                    overlay.area.queue_draw()
                    print(f"Pantalla completa confirmada por GDK: {actual.get_connector()}", flush=True)
                return GLib.SOURCE_REMOVE

            # Mantén el primer fotograma negro hasta que el compositor complete la colocación.
            GLib.timeout_add(750, verify)
        print(f"Fuente: {args.source}. Esc cierra, Espacio oculta. PID {os.getpid()}.", flush=True)
        if args.source != "static":
            overlay.area.add_tick_callback(lambda area, *_: area.queue_draw() is None)
        GLibUnix.signal_add(GLib.PRIORITY_HIGH, signal.SIGUSR1, overlay.blank)
        window.present()

    try:
        app.connect("activate", activate)
        app.run([])
    finally:
        if receiver:
            receiver.socket.close()
    if errors:
        parser.exit(1, errors[0] + "\n")


if __name__ == "__main__":
    main()

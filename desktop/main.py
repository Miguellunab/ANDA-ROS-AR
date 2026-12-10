"""Interfaz GTK para el lanzador ANDA V0.3.3 en Linux."""
from collections import deque
from datetime import datetime
import os
from pathlib import Path
import shlex
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time
import urllib.request

import gi

gi.require_versions({"Gtk": "3.0", "Gdk": "3.0"})
gi.require_foreign("cairo")
from gi.repository import Gdk, GdkPixbuf, Gio, GLib, Gtk

REPO = Path(__file__).resolve().parents[1]
LAUNCHER = REPO / "scripts" / "anda-unoq"
sys.path.insert(0, str(REPO / "src" / "anda_ar_v03"))
from anda_ar_v03.perf_monitor import PerfSampler
from anda_ar_v03.preview_layout import CAMERA_RECT, MOVEMENT_MAP_RECT
from anda_ar_v03.web_viewer import V033_WEB_PARAMS

PARAM_LABELS = ("Separación", "Longitud de línea", "Grosor", "Líneas máximas",
                "Distancia mínima", "Activación por mirada", "Salida por mirada",
                "Altura de ojos", "Inclinación óptica", "Campo visual horizontal")

CSS = """
window { background: #101923; color: #e8edf3; }
.header { background: #152332; color: #e8edf3; border-bottom: 1px solid #293c4d; }
.title { font-size: 24px; font-weight: 800; }
.section { font-size: 15px; font-weight: 700; }
.muted { color: #a6b8ca; }
.status { color: #81e1cc; font-weight: 700; }
.rail { background: #152332; border: 1px solid #293c4d; border-radius: 10px; }
.tile { background: #192b3a; border: 1px solid #304658; border-radius: 9px; }
.value { color: #9ef1de; font-size: 23px; font-weight: 700; }
notebook, notebook > header { background: #101923; color: #c3d1dd; }
notebook > header { border-color: #304658; }
notebook tab:checked { color: #9ef1de; }
.preview { background: #080e15; }
.primary { background: #9ef1de; color: #102824; font-weight: 700; }
.primary:hover { background: #bbf8ea; }
.primary:disabled { background: #293d49; color: #a6b8ca; }
textview text { background: #0b131b; color: #daebf6; }
"""


def box(orientation=Gtk.Orientation.VERTICAL, spacing=10, margin=0, style=None):
    widget = Gtk.Box(orientation=orientation, spacing=spacing, margin=margin)
    if style:
        widget.get_style_context().add_class(style)
    return widget


def label(value="", style=None, wrap=False):
    widget = Gtk.Label(label=value, xalign=0, wrap=wrap)
    if style:
        widget.get_style_context().add_class(style)
    return widget


def button(title, callback, style=None):
    widget = Gtk.Button(label=title)
    widget.connect("clicked", lambda _button: callback())
    if style:
        widget.get_style_context().add_class(style)
    return widget


def combo(choices):
    widget = Gtk.ComboBoxText()
    for key, title in choices:
        widget.append(key, title)
    widget.set_active(0)
    return widget


def scrolled(child):
    scroll = Gtk.ScrolledWindow()
    scroll.set_policy(Gtk.PolicyType.NEVER, Gtk.PolicyType.AUTOMATIC)
    scroll.add(child)
    return scroll


def formatted(value, unit=""):
    if value is None or value == "":
        return "—"
    return f"{value}{unit}"


def viture_display():
    for connector in sorted(Path("/sys/class/drm").glob("card*-*")):
        try:
            if (connector / "status").read_text().strip() != "connected":
                continue
            if b"VITURE" in (connector / "edid").read_bytes().upper():
                return connector.name.partition("-")[2]
        except OSError:
            continue
    return None


def viture_rgb_device():
    usb_root = Path("/sys/bus/usb/devices")

    def usb_ids(device):
        return ((device / "idVendor").read_text().strip(),
                (device / "idProduct").read_text().strip())

    # The Luma Ultra camera is a separate UVC device on the same USB hub.
    glasses_hubs = set()
    for device in usb_root.glob("*/idVendor"):
        try:
            if usb_ids(device.parent) == ("35ca", "1104"):
                glasses_hubs.add(device.resolve().parent.parent)
        except OSError:
            continue

    candidates = []
    for video in Path("/sys/class/video4linux").glob("video*"):
        try:
            if (video / "index").read_text().strip() != "0":
                continue
            usb_device = (video / "device").resolve().parent
            if usb_device.parent in glasses_hubs and usb_ids(usb_device) == ("0c45", "636b"):
                candidates.append(Path("/dev") / video.name)
        except OSError:
            continue
    if len(candidates) != 1 or not candidates[0].is_char_device():
        return None

    camera = candidates[0]
    for link in sorted(Path("/dev/v4l/by-id").glob("*-video-index0")):
        if link.resolve() == camera:
            return str(link)
    return str(camera)


class Job:
    def __init__(self, args):
        self.args = args
        self.lines = deque(maxlen=300)
        self.process = subprocess.Popen(
            [str(LAUNCHER), *args], cwd=REPO, start_new_session=True,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            env={**os.environ, "PYTHONUNBUFFERED": "1", "PYTHONDONTWRITEBYTECODE": "1"},
            text=True, errors="replace",
        )
        self.reader = threading.Thread(target=self.read_output, daemon=True)
        self.reader.start()

    def read_output(self):
        with self.process.stdout as stream:
            for line in stream:
                self.lines.append(line)

    def stop(self, sig=signal.SIGTERM):
        try:
            os.killpg(self.process.pid, sig)
        except ProcessLookupError:
            pass

    def result(self):
        if not self.reader.is_alive() and not self.lines:
            return self.process.poll()
        return None


def preview_stream(port, stop, frames):
    # Use the existing DEV stream. The native widget only needs the latest frame.
    url = f"http://127.0.0.1:{port}/stream.mjpg"
    while not stop.is_set():
        try:
            with urllib.request.urlopen(url, timeout=2) as stream:
                while not stop.is_set():
                    boundary = stream.readline(256)
                    if not boundary:
                        break
                    if boundary.strip() != b"--frame":
                        continue
                    size = 0
                    while True:
                        header = stream.readline(256)
                        if not header.strip():
                            break
                        if header.lower().startswith(b"content-length:"):
                            size = int(header.split(b":", 1)[1])
                    if not 0 < size <= 4 * 1024 * 1024:
                        break
                    frame = stream.read(size)
                    if len(frame) != size:
                        break
                    frames.append(frame)
        except (OSError, ValueError):
            pass
        stop.wait(0.75)


class Desktop:
    def __init__(self, app):
        config = subprocess.check_output([str(LAUNCHER), "desktop-paths"], cwd=REPO, timeout=5)
        runtime, recordings, profile, *_ = os.fsdecode(config).split("\0")
        self.runtime, self.recordings, self.profile = map(Path, (runtime, recordings, profile))
        self.pid_file = self.runtime / "run/anda_unoq.pids"
        self.core_file = self.runtime / "run/core_metrics.json"
        self.native_file = self.runtime / "run/native_metrics.json"
        self.sampler = PerfSampler(self.pid_file, self.native_file, self.core_file)
        self.session = self.task = self.control_job = None
        self.stop_at = None
        self.close_at = None
        self.closing = self.ready = self.benchmark_cancelled = False
        self.benchmark_target = None
        self.port = 0
        self.preview_stop = None
        self.frames = deque(maxlen=1)
        self.last_sample = -1.0

        self.window = Gtk.ApplicationWindow(application=app, title="ANDA · UNO Q")
        self.window.set_default_size(1040, 740)
        self.window.set_size_request(760, 520)
        self.window.connect("delete-event", self.close)
        root = box(spacing=0)
        self.window.add(root)
        header = box(Gtk.Orientation.HORIZONTAL, 18, style="header")
        header.set_border_width(16)
        root.pack_start(header, False, False, 0)
        brand = box(spacing=3)
        brand.add(label("ANDA", "title"))
        brand.add(label("Realidad aumentada  ·  Arduino UNO Q", "muted"))
        header.pack_start(brand, True, True, 0)
        self.hardware = label(style="muted")
        header.pack_end(self.hardware, False, False, 0)
        self.state = label("En espera", "status")
        header.pack_end(self.state, False, False, 0)

        body = box(Gtk.Orientation.HORIZONTAL, 16, 16)
        root.pack_start(body, True, True, 0)
        rail = self.session_panel()
        rail.set_size_request(265, -1)
        rail.get_style_context().add_class("rail")
        body.pack_start(rail, False, False, 0)
        self.tabs = Gtk.Notebook()
        self.tabs.set_scrollable(True)
        body.pack_start(self.tabs, True, True, 0)
        self.tabs.append_page(self.dashboard(), Gtk.Label(label="Rendimiento"))
        self.tabs.append_page(self.controls(), Gtk.Label(label="Calibración"))
        self.preview_tab = self.preview_panel()
        self.tabs.append_page(self.preview_tab, Gtk.Label(label="Visor"))
        self.tabs.append_page(self.diagnostics(), Gtk.Label(label="Diagnóstico"))
        self.tabs.connect("switch-page", lambda _tabs, page, _index: self.set_preview(page))

        self.notice = label("Elige un perfil para iniciar.", "muted", wrap=True)
        self.notice.set_margin_start(18)
        self.notice.set_margin_end(18)
        self.notice.set_margin_bottom(12)
        root.pack_end(self.notice, False, False, 0)
        self.window.show_all()
        self.refresh_buttons()
        GLib.timeout_add(120, self.tick)

    def session_panel(self):
        panel = box(spacing=8, margin=12)
        panel.pack_start(label("Sesión", "section"), False, False, 0)
        self.profile_choice = combo((("eco", "ECO · Gafas y sensores"), ("dev", "DEV · Cámara y visor")))
        self.algorithm = combo((("original", "Original"), ("optimized", "Optimizado")))
        self.algorithm.set_tooltip_text("El algoritmo se aplica al iniciar la sesión.")
        self.output = combo((("glasses", "Gafas VITURE · DisplayPort"),
                             ("windowed", "Escritorio · Ventana de prueba"),
                             ("headless", "Solo sensores"), ("mock", "Demostración · Pose sintética")))
        self.driver = combo((("auto", "Según el escritorio"), ("x11", "X11"), ("wayland", "Wayland")))
        self.driver.set_tooltip_text("Controlador de la ventana de prueba o demostración.")
        self.rgb = Gtk.Entry(placeholder_text="Detectar cámara VITURE", activates_default=False)
        self.rgb.set_tooltip_text("En DEV, deja este campo vacío para detectar la cámara "
                                  "VITURE o indica un dispositivo V4L2.")
        self.rgb.set_width_chars(16)
        for title, widget in (("Perfil", self.profile_choice), ("Algoritmos", self.algorithm),
                              ("Destino de las líneas", self.output), ("Controlador del escritorio", self.driver),
                              ("Cámara V4L2", self.rgb)):
            panel.pack_start(label(title, "muted"), False, False, 0)
            panel.pack_start(widget, False, False, 0)
        self.settings = (self.profile_choice, self.algorithm, self.output, self.driver, self.rgb)
        for widget in (self.profile_choice, self.output):
            widget.connect("changed", lambda _widget: self.refresh_buttons())
        self.start_button = button("Iniciar ANDA", lambda: self.start(False), "primary")
        self.record_button = button("Iniciar grabación", lambda: self.start(True))
        self.stop_button = button("Detener sesión", self.stop)
        panel.pack_start(Gtk.Separator(), False, False, 6)
        for widget in (self.start_button, self.record_button, self.stop_button,
                       button("Abrir grabaciones", lambda: self.open_folder(self.recordings))):
            panel.pack_start(widget, False, False, 0)
        return panel

    def dashboard(self):
        panel = box(margin=12)
        panel.pack_start(label("Rendimiento en vivo", "section"), False, False, 0)
        grid = Gtk.Grid(column_spacing=8, row_spacing=8, column_homogeneous=True)
        self.values = []
        for i, title in enumerate(("Renderizado", "Planificación", "CPU ANDA",
                                   "Memoria ANDA", "Temperatura", "Pose → imagen")):
            tile = box(spacing=4, style="tile")
            tile.set_border_width(10)
            tile.add(label(title, "muted"))
            value = label("—", "value")
            self.values.append(value)
            tile.add(value)
            grid.attach(tile, i % 3, i // 3, 1, 1)
        panel.pack_start(grid, False, False, 0)
        self.details = label(style="muted", wrap=True)
        panel.pack_start(self.details, False, False, 8)
        self.benchmark = button("Medir 30 s y exportar JSON", self.run_benchmark)
        panel.pack_start(self.benchmark, False, False, 0)
        return scrolled(panel)

    def controls(self):
        panel = box(margin=12)
        self.live_controls = panel
        panel.pack_start(label("Ajustes en vivo", "section"), False, False, 0)
        grid = Gtk.Grid(column_spacing=7, row_spacing=8, column_homogeneous=True)
        self.live_state = label("—", "muted", wrap=True)
        panel.pack_start(self.live_state, False, False, 0)
        actions = [
            ("Híbrido", ("mode", "hybrid")), ("Estable", ("mode", "stable")),
            ("Bloqueado", ("mode", "locked")), ("Recentrar", ("recenter",)),
            ("Calibrar de pie", ("calib",)), ("Calibrar por toque", ("touch",)),
            ("Activar proximidad", ("proximity", "on")), ("Quitar proximidad", ("proximity", "off")),
            ("Activar mirada", ("gaze", "on")), ("Quitar mirada", ("gaze", "off")),
            ("Filtro adaptativo", ("filter", "adaptive")), ("Filtro legado", ("filter", "legacy")),
            ("Marcar incidencia", ("incident",)), ("Guardar calibración…", ("save",)),
            ("Guardar copia", ("copy",)),
        ]
        for i, (title, args) in enumerate(actions):
            grid.attach(button(title, lambda args=args: self.send_control(args)), i % 3, i // 3, 1, 1)
        panel.pack_start(grid, False, False, 0)

        params = Gtk.Grid(column_spacing=8, row_spacing=4)
        self.param_values = {}
        for i, ((key, _, step, unit), title) in enumerate(zip(V033_WEB_PARAMS, PARAM_LABELS)):
            name = label(title)
            name.set_hexpand(True)
            current = label("—", "muted")
            self.param_values[key] = (current, "°" if unit == "deg" else f" {unit}".rstrip())
            delta = f"{step:g}".replace(".", ",")
            params.attach(name, 0, i, 1, 1)
            params.attach(current, 1, i, 1, 1)
            for j, sign in enumerate((-1, 1), start=2):
                title = f"{'−' if sign < 0 else '+'}{delta}"
                args = ("param", key, str(sign * step))
                params.attach(button(title, lambda args=args: self.send_control(args)), j, i, 1, 1)
        panel.pack_start(params, False, False, 8)
        return scrolled(panel)

    def preview_panel(self):
        panel = box(margin=12)
        self.preview_status = label("Inicia una sesión DEV para ver la imagen.", "muted", wrap=True)
        panel.pack_start(self.preview_status, False, False, 0)
        self.preview_images = ()
        self.preview_canvas = Gtk.DrawingArea()
        self.preview_canvas.get_style_context().add_class("preview")
        self.preview_canvas.connect("draw", self.draw_preview)
        panel.pack_start(self.preview_canvas, True, True, 0)
        return panel

    def draw_preview(self, canvas, cr):
        width, height = canvas.get_allocated_width(), canvas.get_allocated_height()
        Gtk.render_background(canvas.get_style_context(), cr, 0, 0, width, height)
        if not self.preview_images:
            return

        camera, movement = self.preview_images
        cam_w, cam_h = camera.get_width(), camera.get_height()
        map_w, map_h = movement.get_width(), movement.get_height()
        gap = 12
        row_w, row_h = cam_w + map_w + gap, max(cam_h, map_h)
        column_w, column_h = max(cam_w, map_w), cam_h + map_h + gap
        row_scale = min(width / row_w, height / row_h)
        column_scale = min(width / column_w, height / column_h)
        if row_scale >= column_scale:
            total_w, total_h, scale = row_w, row_h, row_scale
            positions = ((0, (row_h - cam_h) / 2), (cam_w + gap, (row_h - map_h) / 2))
        else:
            total_w, total_h, scale = column_w, column_h, column_scale
            positions = (((column_w - cam_w) / 2, 0), ((column_w - map_w) / 2, cam_h + gap))
        cr.save()
        cr.translate((width - total_w * scale) / 2, (height - total_h * scale) / 2)
        cr.scale(scale, scale)
        for pixbuf, (x, y) in zip(self.preview_images, positions):
            Gdk.cairo_set_source_pixbuf(cr, pixbuf, x, y)
            cr.rectangle(x, y, pixbuf.get_width(), pixbuf.get_height())
            cr.fill()
        cr.restore()

    def diagnostics(self):
        panel = box(margin=12)
        actions = box(Gtk.Orientation.HORIZONTAL, spacing=6)
        self.task_buttons = []
        for title, args in (("Compilar", ("build",)), ("Pruebas", ("test",)),
                            ("Verificación sintética", ("verify", "--synthetic"))):
            widget = button(title, lambda args=args: self.start_task(args))
            self.task_buttons.append(widget)
            actions.pack_start(widget, False, False, 0)
        actions.pack_end(button("Abrir logs", lambda: self.open_folder(self.runtime / "logs")), False, False, 0)
        panel.pack_start(actions, False, False, 0)
        view = Gtk.TextView(editable=False, cursor_visible=False, monospace=True, wrap_mode=Gtk.WrapMode.CHAR)
        view.set_left_margin(8)
        view.set_top_margin(8)
        self.log_view = view
        panel.pack_start(scrolled(view), True, True, 0)
        return panel

    def log(self, text):
        buffer = self.log_view.get_buffer()
        buffer.insert(buffer.get_end_iter(), text)
        excess = buffer.get_line_count() - 1200
        if excess > 0:
            buffer.delete(buffer.get_start_iter(), buffer.get_iter_at_line(excess))
        self.log_view.scroll_to_iter(buffer.get_end_iter(), 0, False, 0, 0)

    def launch(self, args):
        try:
            job = Job(args)
        except OSError as error:
            self.notice.set_text(f"No se pudo iniciar el lanzador: {error}")
            return None
        self.log(f"\n$ anda-unoq {shlex.join(args)}\n")
        return job

    def start(self, record):
        if self.session or self.task or self.closing:
            return
        profile = self.profile_choice.get_active_id()
        output = self.output.get_active_id()
        driver = self.driver.get_active_id()
        physical_output = None
        if output == "glasses":
            physical_output = viture_display()
            if physical_output is None:
                self.notice.set_text("El UNO Q no detecta la pantalla VITURE. Comprueba la conexión DisplayPort.")
                return
            driver = "kmsdrm"
        elif output != "headless" and driver == "auto":
            backend = Gdk.Display.get_default().__gtype__.name
            driver = "wayland" if backend == "GdkWaylandDisplay" else "x11"
        args = ["record" if record else "run", f"--{profile}", "--direct",
                "--floor-algorithm", self.algorithm.get_active_id(), "--no-replace", "--video-driver", driver]
        self.port = 0
        self.rgb_source = None
        if profile == "dev":
            try:
                with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
                    probe.bind(("127.0.0.1", 0))
                    self.port = probe.getsockname()[1]
            except OSError as error:
                self.notice.set_text(f"No se pudo reservar un puerto para el visor: {error}")
                return
            args += ["--web-host", "127.0.0.1", "--web-port", str(self.port)]
            if output == "mock":
                args.append("--no-rgb-cam")
            else:
                device = self.rgb.get_text().strip() or viture_rgb_device()
                if device and (not Path(device).is_absolute() or not Path(device).is_char_device()):
                    self.notice.set_text("Indica un dispositivo de captura V4L2 válido.")
                    self.port = 0
                    return
                if device:
                    args += ["--rgb-device", device]
                    self.rgb_source = "V4L2"
                else:
                    self.rgb_source = "SDK VITURE"
        if output in ("windowed", "headless"):
            args.append(f"--{output}")
        elif output == "mock":
            args += ["--mock", "--windowed"]

        self.session = self.launch(args)
        if not self.session:
            self.port = 0
            return
        self.started_at = time.time()
        self.recording = record
        self.physical_output = physical_output
        self.ready = False
        self.state.set_text("Iniciando…")
        self.notice.set_text("Esperando al núcleo espacial y al puente nativo…")
        self.refresh_buttons()

    def stop(self):
        if self.session and self.stop_at is None:
            self.session.stop()
            self.stop_at = time.monotonic() + 8
            self.state.set_text("Deteniendo…")
            self.cancel_benchmark()
            self.set_preview(None)
            self.refresh_buttons()

    def start_task(self, args):
        if self.closing or self.task:
            return
        self.task = self.launch(args)
        if self.task:
            self.notice.set_text("Operación en curso…")
            if args[0] != "perf":
                self.tabs.set_current_page(3)
            self.refresh_buttons()

    def run_benchmark(self):
        dialog = Gtk.FileChooserDialog(title="Exportar medición", transient_for=self.window,
                                       action=Gtk.FileChooserAction.SAVE)
        dialog.add_buttons("Cancelar", Gtk.ResponseType.CANCEL, "Medir y guardar", Gtk.ResponseType.ACCEPT)
        dialog.set_do_overwrite_confirmation(True)
        dialog.set_current_name(f"anda-rendimiento-{datetime.now():%Y%m%d-%H%M%S}.json")
        path = dialog.get_filename() if dialog.run() == Gtk.ResponseType.ACCEPT else None
        dialog.destroy()
        if path and self.ready and self.stop_at is None:
            target = Path(path)
            try:
                with tempfile.NamedTemporaryFile(dir=target.parent, prefix=".anda-", delete=False) as output:
                    staging = Path(output.name)
            except OSError as error:
                self.notice.set_text(f"No se pudo preparar la exportación: {error}")
                return
            self.benchmark_cancelled = False
            self.start_task(("perf", "--duration", "30", "--out", str(staging)))
            if self.task and self.task.args[-1] == str(staging):
                self.benchmark_target = target
            else:
                staging.unlink(missing_ok=True)

    def cancel_benchmark(self):
        if self.task and self.task.args[0] == "perf":
            self.benchmark_cancelled = True
            self.task.stop()

    def finish_benchmark(self, code):
        staging = Path(self.task.args[-1])
        target = self.benchmark_target
        self.benchmark_target = None
        if self.benchmark_cancelled:
            if target:
                staging.unlink(missing_ok=True)
            return "Medición interrumpida al terminar la sesión."
        if code != 0:
            if target:
                staging.unlink(missing_ok=True)
            return f"La medición terminó con código {code}. Consulta Diagnóstico."
        if target:
            try:
                staging.replace(target)
            except OSError as error:
                return f"La medición quedó en {staging}. No se pudo exportar: {error}"
        return f"Medición guardada en {target or staging}"

    def send_control(self, args):
        if not self.ready or self.stop_at is not None or self.control_job:
            return
        if args[0] == "save":
            dialog = Gtk.MessageDialog(transient_for=self.window, modal=True,
                                       buttons=Gtk.ButtonsType.OK_CANCEL,
                                       text="¿Guardar la calibración en el perfil activo?")
            dialog.format_secondary_text(str(self.profile))
            accepted = dialog.run() == Gtk.ResponseType.OK
            dialog.destroy()
            if not accepted or not self.ready or self.stop_at is not None:
                return
        self.control_job = self.launch(("set", *args))
        self.refresh_buttons()

    def open_folder(self, path):
        try:
            Gio.AppInfo.launch_default_for_uri(path.as_uri())
        except GLib.Error as error:
            self.notice.set_text(f"No se pudo abrir la carpeta: {error.message}")

    def refresh_buttons(self):
        idle = not (self.session or self.task or self.closing)
        for widget in (*self.settings, *self.task_buttons, self.start_button, self.record_button):
            widget.set_sensitive(idle)
        if idle:
            self.rgb.set_sensitive(self.profile_choice.get_active_id() == "dev"
                                   and self.output.get_active_id() != "mock")
            self.driver.set_sensitive(self.output.get_active_id() in ("windowed", "mock"))
        active = self.ready and self.stop_at is None and not self.closing
        self.live_controls.set_sensitive(active and not self.control_job)
        self.stop_button.set_sensitive(bool(self.session and self.stop_at is None))
        self.benchmark.set_sensitive(active and not self.task)

    def set_preview(self, page):
        wanted = page == self.preview_tab and self.ready and self.stop_at is None and self.port
        if wanted and not self.preview_stop:
            self.preview_stop = threading.Event()
            self.preview_has_rgb = False
            self.frames = deque(maxlen=1)
            threading.Thread(target=preview_stream, args=(self.port, self.preview_stop, self.frames),
                             daemon=True).start()
            self.preview_status.set_text("Esperando imagen del visor DEV…")
        elif not wanted and self.preview_stop:
            self.preview_stop.set()
            self.preview_stop = None
            self.preview_images = ()
            self.preview_canvas.queue_draw()
        if not wanted:
            self.preview_status.set_text("Inicia una sesión DEV para ver la imagen.")
            self.preview_status.show()

    def update_preview(self):
        if not self.preview_stop or not self.frames:
            return
        frame = self.frames.pop()
        try:
            loader = GdkPixbuf.PixbufLoader.new_with_type("jpeg")
            loader.write(frame)
            loader.close()
            pixbuf = loader.get_pixbuf()
            regions = (CAMERA_RECT, MOVEMENT_MAP_RECT)
            if pixbuf is None or any(
                x + w > pixbuf.get_width() or y + h > pixbuf.get_height() for x, y, w, h in regions
            ):
                raise ValueError("El fotograma no contiene las regiones del visor.")
            self.preview_images = tuple(pixbuf.new_subpixbuf(*rect) for rect in regions)
            self.preview_canvas.queue_draw()
            if not self.rgb_source or self.preview_has_rgb:
                self.preview_status.hide()
        except (GLib.Error, ValueError):
            self.preview_status.set_text("Esperando un fotograma válido…")
            self.preview_status.show()

    def sample(self):
        data = self.sampler.sample()
        now = time.time()
        core, native = {}, {}
        if self.session and data["anda_procs"]:
            for path, key in ((self.core_file, "core"), (self.native_file, "native")):
                try:
                    stamp = path.stat().st_mtime
                except OSError:
                    continue
                if stamp >= self.started_at and now - stamp < 5:
                    if key == "core":
                        core = data[key]
                    else:
                        native = data[key]
        ready = bool(core and native)
        if self.session and self.stop_at is None and ready != self.ready:
            self.ready = ready
            if ready:
                self.state.set_text("Grabando" if self.recording else "En ejecución")
                self.notice.set_text(f"Salida activa en las VITURE ({self.physical_output})."
                                     if self.physical_output else "Sesión activa.")
            else:
                self.state.set_text("Sin telemetría")
                self.notice.set_text("La sesión dejó de enviar métricas. Consulta Diagnóstico.")
            self.refresh_buttons()
            self.set_preview(self.tabs.get_nth_page(self.tabs.get_current_page()))

        live = bool(core and native)
        if self.preview_stop and live:
            rgb_hz = core.get("rgb_rx_hz", 0)
            self.preview_has_rgb = rgb_hz > 0
            if self.rgb_source and not self.preview_has_rgb:
                self.preview_status.set_text(f"Sin cuadros RGB por {self.rgb_source} · consulta Diagnóstico")
                self.preview_status.show()
            elif self.preview_images:
                self.preview_status.hide()
        headless = native.get("video_driver") == "headless"
        values = ((native.get("render_fps") if not headless else None, " FPS"),
                  (core.get("plan_hz"), " Hz"), (data["anda_cpu_pct"] if live else None, " %"),
                  (data["anda_rss_mb"] if live else None, " MB"), (data["temp_max_c"], " °C"),
                  (native.get("pose_to_render_ms") if not headless else None, " ms"))
        for widget, (value, unit) in zip(self.values, values):
            widget.set_text(formatted(value, unit))
        self.details.set_text("\n".join((
            f"CPU total  {formatted(data['cpu_total_pct'], ' %')}   ·   RAM  "
            f"{formatted(data['ram_used_mb'], ' MB')} / {formatted(data['ram_total_mb'], ' MB')}",
            f"GPU  {formatted(data['gpu_pct'], ' %')}  ·  {formatted(data['gpu_mhz'], ' MHz')}"
            f"   ·   Potencia  {formatted(data['power_w'], ' W')}",
            f"Pose  {formatted(native.get('pose_hz'), ' Hz')}   ·   IMU  {formatted(native.get('imu_hz'), ' Hz')}"
            f"   ·   RGB  {formatted(core.get('rgb_rx_hz'), ' Hz')}",
            f"Fotogramas perdidos  {formatted(native.get('dropped_frames'))}"
            f"   ·   Renderizador  {formatted(native.get('gl_renderer'))}",
        )))
        mode = {"hybrid_preview": "Híbrido", "move_aligned": "Estable", "locked": "Bloqueado"}.get(
            core.get("heading_mode"), "—")
        tracking = core.get("state_code")
        self.live_state.set_text(f"Rumbo  {mode}   ·   Seguimiento  {tracking or '—'}   ·   "
                                 f"Líneas visibles  {formatted(core.get('visible_lines'))}")
        for key, (widget, unit) in self.param_values.items():
            widget.set_text(formatted(core.get("params", {}).get(key), unit))

        connected = False
        for vendor in Path("/sys/bus/usb/devices").glob("*/idVendor"):
            try:
                if vendor.read_text().strip().lower() == "35ca":
                    connected = True
                    break
            except OSError:
                continue
        display = viture_display()
        if display:
            self.hardware.set_text(f"Pantalla VITURE · {display}")
        elif connected:
            self.hardware.set_text("VITURE por USB · sin señal DisplayPort")
        else:
            self.hardware.set_text("VITURE sin detectar")

    def tick(self):
        if self.close_at is not None and time.monotonic() >= self.close_at:
            for job in (self.task, self.control_job):
                if job:
                    job.stop(signal.SIGKILL)
        for job in (self.session, self.task, self.control_job):
            if job:
                lines = []
                for _ in range(300):
                    try:
                        lines.append(job.lines.popleft())
                    except IndexError:
                        break
                if lines:
                    self.log("".join(lines))
        if self.session:
            code = self.session.result()
            if self.stop_at is not None and time.monotonic() >= self.stop_at:
                self.session.stop(signal.SIGKILL)
            if code is not None:
                stopped = self.stop_at is not None
                self.cancel_benchmark()
                self.session = None
                self.ready = False
                self.stop_at = None
                self.port = 0
                self.state.set_text("En espera" if stopped or code == 0 else "Error de sesión")
                if stopped or code == 0:
                    self.notice.set_text("Sesión finalizada.")
                else:
                    self.notice.set_text(f"ANDA terminó con código {code}. Consulta Diagnóstico.")
                    self.tabs.set_current_page(3)
                self.set_preview(None)
                self.refresh_buttons()
                self.last_sample = -1

        if self.task and (code := self.task.result()) is not None:
            if self.task.args[0] == "perf":
                message = self.finish_benchmark(code)
            elif code == 0:
                message = "Operación completada."
            else:
                message = f"La operación terminó con código {code}. Consulta Diagnóstico."
            self.notice.set_text(message)
            self.task = None
            self.refresh_buttons()

        if self.control_job and (code := self.control_job.result()) is not None:
            self.notice.set_text("Orden enviada al núcleo." if code == 0 else
                                 f"No se pudo enviar la orden (código {code}).")
            self.control_job = None
            self.refresh_buttons()

        if self.closing and not (self.session or self.task or self.control_job):
            self.window.destroy()
            return GLib.SOURCE_REMOVE
        if time.monotonic() - self.last_sample >= 1:
            self.sample()
            self.last_sample = time.monotonic()
        self.update_preview()
        return GLib.SOURCE_CONTINUE

    def close(self, _window, _event):
        if self.session or self.task or self.control_job:
            self.closing = True
            self.close_at = time.monotonic() + 8
            self.stop()
            if self.task and self.task.args[0] != "perf":
                self.task.stop()
            self.refresh_buttons()
            return True
        return False


def activate(app):
    if app.get_active_window():
        app.get_active_window().present()
        return
    style = Gtk.CssProvider()
    style.load_from_data(CSS.encode())
    Gtk.StyleContext.add_provider_for_screen(Gdk.Screen.get_default(), style,
                                             Gtk.STYLE_PROVIDER_PRIORITY_APPLICATION)
    try:
        Desktop(app)
    except (OSError, ValueError, subprocess.SubprocessError) as error:
        dialog = Gtk.MessageDialog(buttons=Gtk.ButtonsType.CLOSE,
                                   message_type=Gtk.MessageType.ERROR,
                                   text="No se pudo abrir ANDA")
        dialog.format_secondary_text(str(error))
        dialog.run()
        dialog.destroy()
        app.quit()


def main():
    app = Gtk.Application(application_id="org.anda.UnoQDesktop")
    app.connect("activate", activate)
    return app.run(sys.argv)


if __name__ == "__main__":
    raise SystemExit(main())

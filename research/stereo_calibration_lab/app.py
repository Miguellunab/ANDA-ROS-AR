"""Desktop calibration for the three VITURE Luma Ultra cameras."""
import argparse
from collections import deque
import fcntl
import json
import os
from pathlib import Path
import queue
import signal
import subprocess
import threading
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import cv2 as cv

from scripts.anda_recorder import connected_lumas

from .acquisition import Acquisition, BoardTracker, MODE_CAMERAS, NAMES, settings
from .boards import SQUARE_MM, board
from .calibrate import CAMERAS, PAIRS
from .live_source import REPO, RUNS, capture_live, preview_recording
from .results import calibrate_attempt, datetime_slug

PATTERNS = {"Carta / A4 · 25 mm": "compacto", "A3 · 40 mm": "grande"}
CAMERA_ORDER = ("rgb", "left0", "right0")
MODES = {"RGB sola": "rgb", "Grayscale L0 sola": "left0", "Grayscale R0 sola": "right0",
         "Grayscale L0 / R0": "stereo"}
MODE_TITLES = {"rgb": "RGB", "left0": "L0", "right0": "R0", "stereo": "L0 / R0", "rig": "RGB / L0 / R0"}
INK, DIM, TEAL, EMPTY = "#173033", "#4a6366", "#138472", "#dbe5e5"
ARCHIVE_COMMIT = "$Format:%H$"


def revision():
    if (REPO / ".git").exists():
        return subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=REPO, text=True).strip()
    return ARCHIVE_COMMIT if len(ARCHIVE_COMMIT) == 40 else "unknown"


def photo(image, width, height, master, reuse=None):
    h, w = image.shape[:2]
    scale = min(width/w, height/h, 1.)
    if scale < 1:
        image = cv.resize(image, (max(1, round(w*scale)), max(1, round(h*scale))), interpolation=cv.INTER_LINEAR)
    pixels = image if image.ndim == 2 else cv.cvtColor(image, cv.COLOR_BGR2RGB)
    h, w = pixels.shape[:2]
    magic = "P5" if pixels.ndim == 2 else "P6"
    data = f"{magic}\n{w} {h}\n255\n".encode()+pixels.tobytes()
    if reuse is not None:
        reuse.configure(data=data, format="PPM")
        return reuse
    return tk.PhotoImage(master=master, data=data, format="PPM")


class CalibrationApp:
    def __init__(self, window, replay):
        self.window = window
        self.replay = replay
        self.session = self.session_lock = None
        self.source_thread = self.solve_thread = None
        self.stop, self.paused = threading.Event(), threading.Event()
        self.events = queue.SimpleQueue()
        self.frames = deque(maxlen=1)
        self.closing = False
        self.ready = False
        self.usb_pending = False
        self.attempts = {}
        self.artifacts = {}

        window.title("ANDA · Calibración de cámaras")
        window.geometry("1130x740")
        window.minsize(920, 665)
        window.protocol("WM_DELETE_WINDOW", self.close)
        style = ttk.Style(window)
        style.configure("Heading.TLabel", font=("TkDefaultFont", 22, "bold"), foreground=INK)
        style.configure("Camera.TLabel", font=("TkDefaultFont", 14, "bold"), foreground=INK)
        style.configure("Muted.TLabel", foreground=DIM)
        window.columnconfigure(0, weight=1)
        window.rowconfigure(2, weight=1)

        header = ttk.Frame(window, padding=(20, 12))
        header.grid(row=0, column=0, sticky="ew")
        ttk.Label(header, text="Calibración de cámaras", style="Heading.TLabel").pack(side="left")
        self.usb_status = tk.StringVar(value="Reproducción offline" if replay else "Comprobando USB…")
        ttk.Label(header, textvariable=self.usb_status, style="Muted.TLabel").pack(side="right")

        setup = ttk.Frame(window, padding=(20, 0, 20, 12))
        setup.grid(row=1, column=0, sticky="ew")
        self.unit = tk.StringVar()
        self.pattern = tk.StringVar(value=next(iter(PATTERNS)))
        self.bar = tk.StringVar(value="100.0")
        self.unit_entry = self.field(setup, "Unidad física", ttk.Combobox, textvariable=self.unit,
                                     values=("Luma-01", "Luma-02"), width=17)
        self.pattern_box = self.field(setup, "Patrón 5 × 7", ttk.Combobox, textvariable=self.pattern,
                                      values=list(PATTERNS), state="readonly", width=20)
        self.bar_entry = self.field(setup, "Barra medida (mm)", ttk.Entry, textvariable=self.bar, width=12)
        self.capture_mode = tk.StringVar(value=next(iter(MODES)))
        self.mode_box = self.field(setup, "Modo de cámara", ttk.Combobox, textvariable=self.capture_mode,
                                   values=list(MODES), state="readonly", width=18)
        self.mode_box.bind("<<ComboboxSelected>>", self.select_mode)
        ttk.Button(setup, text="Abrir sesión…", command=self.load).pack(side="left", padx=6, anchor="s")
        self.new_button = ttk.Button(setup, text="Nueva sesión", command=self.new)
        self.new_button.pack(side="left", anchor="s")

        self.tabs = ttk.Notebook(window)
        self.tabs.grid(row=2, column=0, sticky="nsew", padx=20)
        self.live = ttk.Frame(self.tabs, padding=12)
        self.result = ttk.Frame(self.tabs, padding=12)
        self.tabs.add(self.live, text="Adquisición")
        self.tabs.add(self.result, text="Resultados")
        self.build_live()
        self.build_results()
        self.status = tk.StringVar(value="Identifica la unidad y abre las cámaras para empezar.")
        ttk.Label(window, textvariable=self.status, padding=(20, 8), style="Muted.TLabel",
                  wraplength=890).grid(row=3, column=0, sticky="ew")
        self.update_controls()
        self.window.after(33, self.poll)

        if replay:
            self.window.after(100, self.start_replay)
        else:
            self.window.after(100, self.refresh_usb)

    def refresh_usb(self):
        if self.closing:
            return
        if not self.usb_pending:
            self.usb_pending = True

            def survey():
                try:
                    count = len(connected_lumas())
                    status = {0: "USB · Sin Luma Ultra", 1: "USB · Luma Ultra detectada"}.get(
                        count, "USB · Conecta una sola Luma Ultra")
                except (OSError, ValueError, subprocess.SubprocessError):
                    status = "USB · No se pudo consultar macOS"
                self.events.put(("usb_status", status))

            threading.Thread(target=survey, name="anda-usb-survey", daemon=True).start()
        self.window.after(2000, self.refresh_usb)

    @staticmethod
    def field(container, label, widget, **props):
        field = ttk.Frame(container)
        field.pack(side="left", padx=(0, 12))
        ttk.Label(field, text=label).pack(anchor="w")
        control = widget(field, **props)
        control.pack()
        return control

    def build_live(self):
        self.live.columnconfigure(0, weight=1)
        self.live.rowconfigure(0, weight=1)
        previews = self.previews = ttk.Frame(self.live)
        previews.grid(row=0, column=0, sticky="nsew")
        self.views, self.camera_hint, self.count, self.coverage = {}, {}, {}, {}
        self.cards, self.panels = {}, {}
        for name in CAMERA_ORDER:
            card = ttk.Frame(previews, padding=(5, 2, 5, 2))
            self.cards[name] = card
            card.columnconfigure(0, weight=1)
            ttk.Label(card, text=NAMES[name], style="Camera.TLabel").grid(sticky="w")
            panel = tk.Frame(card, bg="#192c31", height=203)
            self.panels[name] = panel
            panel.grid(row=1, column=0, sticky="ew", pady=(5, 4))
            panel.pack_propagate(False)
            view = tk.Label(panel, text="Sin señal", background="#192c31", foreground="#d6e5e3")
            view.image = view.frame = None
            view.pack(expand=True, fill="both")
            self.views[name] = view
            self.camera_hint[name] = tk.StringVar(value="En espera")
            ttk.Label(card, textvariable=self.camera_hint[name], style="Muted.TLabel").grid(sticky="w")
            self.count[name] = ttk.Label(card, text="0 capturas", wraplength=280)
            self.count[name].grid(sticky="w", pady=(4, 2))
            cover = tk.Canvas(card, width=133, height=45, highlightthickness=0, background=card_style_bg(self.window))
            cover.grid(sticky="w")
            self.coverage[name] = cover
        self.pair_text = tk.StringVar()
        ttk.Label(self.live, textvariable=self.pair_text, wraplength=850).grid(sticky="ew", pady=(4, 3))
        self.advice = tk.StringVar(value="Mueve el tablero por los bordes, cambia la distancia e inclínalo en ambos ejes.")
        ttk.Label(self.live, textvariable=self.advice, wraplength=850, style="Muted.TLabel").grid(sticky="ew", pady=(0, 5))
        self.progress = ttk.Progressbar(self.live, maximum=100)
        self.progress.grid(sticky="ew", pady=(0, 5))
        actions = ttk.Frame(self.live)
        actions.grid(sticky="ew")
        self.capture_button = ttk.Button(actions, text="Abrir cámaras", command=self.toggle_source)
        self.capture_button.pack(side="left")
        self.solve_button = ttk.Button(actions, text="Calibrar", command=self.solve)
        self.solve_button.pack(side="left", padx=8)
        self.progress_text = ttk.Label(actions, text="0 %")
        self.progress_text.pack(side="right")
        self.layout_cameras()
        self.render_progress()

    def mode(self):
        return "rig" if self.replay else MODES[self.capture_mode.get()]

    def layout_cameras(self):
        active = MODE_CAMERAS[self.mode()]
        for index, name in enumerate(CAMERA_ORDER):
            self.cards[name].grid_remove()
            self.previews.columnconfigure(index, weight=0, uniform="")
        for index, name in enumerate(name for name in CAMERA_ORDER if name in active):
            self.previews.columnconfigure(index, weight=1, uniform="camera")
            self.cards[name].grid(row=0, column=index, sticky="nsew")
            self.panels[name].configure(height=305 if len(active) == 1 else 237)

    def select_mode(self, _event=None):
        self.clear_views()
        self.layout_cameras()
        self.render_progress()
        self.update_controls()

    def build_results(self):
        self.result.columnconfigure(0, weight=1)
        self.result.rowconfigure(2, weight=1)
        controls = ttk.Frame(self.result)
        controls.grid(row=0, sticky="ew")
        self.attempt = ttk.Combobox(controls, state="readonly", width=31)
        self.attempt.pack(side="left", padx=(0, 8))
        self.attempt.bind("<<ComboboxSelected>>", self.select_attempt)
        self.artifact = ttk.Combobox(controls, state="readonly", width=31)
        self.artifact.pack(side="left")
        self.artifact.bind("<<ComboboxSelected>>", self.select_image)
        ttk.Button(controls, text="Mostrar archivos", command=self.open_folder).pack(side="right")
        self.result_title = ttk.Label(self.result, text="Los intentos de calibración aparecen aquí.", style="Camera.TLabel")
        self.result_title.grid(row=1, sticky="w", pady=8)
        body = ttk.Panedwindow(self.result, orient="horizontal")
        body.grid(row=2, sticky="nsew")
        text_panel = ttk.Frame(body)
        self.metrics = tk.Text(text_panel, width=46, height=13, wrap="word", relief="flat",
                               background="#f2f6f5", foreground=INK, padx=10, pady=10)
        scroll = ttk.Scrollbar(text_panel, command=self.metrics.yview)
        self.metrics.configure(yscrollcommand=scroll.set, state="disabled")
        scroll.pack(side="right", fill="y")
        self.metrics.pack(side="left", expand=True, fill="both")
        body.add(text_panel, weight=1)
        image_panel = ttk.Frame(body)
        self.result_image = tk.Label(image_panel, background="#192c31", foreground="#d6e5e3")
        self.result_image.place(relx=0, rely=0, relwidth=1, relheight=1)
        self.image_update = None
        image_panel.bind("<Configure>", self.schedule_image)
        body.add(image_panel, weight=2)

    def use_session(self, session):
        path = session.root
        lock = (path / "sesion.lock").open("a")
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            lock.close()
            raise ValueError("Esta sesión está abierta en otra instancia.") from error
        try:
            # Read after taking ownership so the capture list includes the previous writer's last pose.
            session = Acquisition(path)
        except Exception:
            lock.close()
            raise
        if self.session_lock:
            self.session_lock.close()
        self.session_lock, self.session = lock, session
        config = session.config
        self.unit.set(config["unit"])
        self.pattern.set(next(label for label, value in PATTERNS.items() if value == config["pattern"]))
        self.bar.set(str(config["measured_100mm"]))
        self.render_progress()
        self.refresh_results()
        self.status.set(f"Sesión de {config['unit']} · {len(session.captures)} poses guardadas")
        self.update_controls()

    def load(self):
        if self.busy():
            messagebox.showinfo("Sesión activa", "Detén las cámaras y espera a que finalice el cálculo.")
            return
        path = filedialog.askdirectory(initialdir=RUNS, title="Selecciona una sesión de calibración")
        if path:
            try:
                target = Path(path).resolve()
                if not target.is_relative_to(RUNS):
                    raise ValueError("Selecciona una carpeta dentro de ANDA/Calibraciones.")
                if self.session and self.session.root == target:
                    return
                self.use_session(Acquisition(target))
            except (OSError, ValueError, KeyError) as error:
                messagebox.showerror("No se pudo abrir", str(error))

    def new(self):
        if self.busy():
            return
        if self.session_lock:
            self.session_lock.close()
            self.session_lock = self.session = None
        self.pattern.set(next(iter(PATTERNS)))
        self.bar.set("100.0")
        self.clear_views()
        self.render_progress()
        self.refresh_results()
        self.update_controls()
        self.status.set("Configura la unidad y el patrón para una nueva sesión.")

    def busy(self):
        return self.source_thread is not None or self.solve_thread is not None

    def toggle_source(self):
        if self.source_thread:
            self.stop.set()
            self.capture_button.configure(state="disabled")
            return
        try:
            if not self.session:
                measured = float(self.bar.get().strip().replace(",", "."))
                config = settings(self.unit.get(), PATTERNS[self.pattern.get()], measured)
                config.update({"capture_app_commit": revision(), "opencv_version": cv.__version__})
                self.use_session(Acquisition.create(RUNS / datetime_slug(), config))
            self.stop.clear()
            self.paused.clear()
            self.clear_views()
            mode = self.mode()

            def run():
                try:
                    capture_live(self.session, self.stop, self.paused, self.publish,
                                 lambda status: self.events.put(("status", status)), mode)
                except Exception as error:
                    self.events.put(("source_error", str(error)))
                finally:
                    self.events.put(("source_done", None))

            self.source_thread = threading.Thread(target=run, name="anda-camera-source", daemon=True)
            self.source_thread.start()
            self.update_controls()
        except (OSError, ValueError, KeyError) as error:
            messagebox.showerror("Revisa los datos de la sesión", str(error))

    def start_replay(self):
        self.status.set(f"Reproducción sin hardware · {self.replay.name}")
        try:
            vision = BoardTracker(board(SQUARE_MM["compacto"]))

            def run():
                try:
                    preview_recording(self.replay, vision, self.stop, self.publish)
                except Exception as error:
                    self.events.put(("source_error", str(error)))
                finally:
                    self.events.put(("source_done", None))

            self.source_thread = threading.Thread(target=run, name="anda-replay", daemon=True)
            self.source_thread.start()
            self.update_controls()
        except (OSError, ValueError) as error:
            self.status.set(str(error))

    def publish(self, images, statuses, record):
        self.frames.append((dict(images), dict(statuses)))
        if record:
            names = ", ".join(NAMES[name] for name in record["views"])
            category = {"train": "ajuste", "tune": "modelos", "test": "validación"}[record["partition"]]
            self.events.put(("capture", f"Pose {record['id']} guardada para {category} · {names}"))

    def poll(self):
        try:
            images, statuses = self.frames.pop()
        except IndexError:
            pass
        else:
            for name, view in self.views.items():
                frame = images.get(name)
                if frame is not None and frame is not view.frame:
                    first = view.image is None
                    view.image = photo(frame, max(80, view.winfo_width()-4),
                                       max(100, view.winfo_height()-4), view, reuse=view.image)
                    view.frame = frame
                    if first:
                        view.configure(image=view.image, text="")
                elif frame is None and view.image is not None:
                    view.configure(image="", text="Sin señal")
                    view.image = view.frame = None
                hint = statuses.get(name, "En espera")
                if self.camera_hint[name].get() != hint:
                    self.camera_hint[name].set(hint)
        while not self.events.empty():
            event, value = self.events.get()
            if event == "usb_status":
                self.usb_pending = False
                self.usb_status.set(value)
            elif event == "source_done":
                self.source_thread = None
                self.clear_views()
                if not self.status.get().startswith("Cámaras:"):
                    self.status.set("Fuente cerrada · Las poses guardadas siguen disponibles")
                self.update_controls()
            elif event == "solve_done":
                self.solve_thread = None
                self.paused.clear()
                self.update_controls()
                if value:
                    self.refresh_results(value)
                    self.tabs.select(self.result)
                    self.status.set("Intento guardado. Puedes seguir adquiriendo poses en la misma sesión.")
            elif event == "capture":
                self.render_progress()
                self.update_controls()
                self.status.set(value)
            elif event in ("source_error", "solve_error"):
                prefix = "Cámaras" if event == "source_error" else "Cálculo"
                self.status.set(f"{prefix}: {value}")
            else:
                self.status.set(value)
        if self.closing and not self.busy():
            if self.session_lock:
                self.session_lock.close()
            self.window.destroy()
            return
        self.window.after(33, self.poll)

    def clear_views(self):
        for name, view in self.views.items():
            view.image = view.frame = None
            view.configure(image="", text="Sin señal")
            self.camera_hint[name].set("En espera")

    def render_progress(self):
        mode = self.mode()
        active = MODE_CAMERAS[mode]
        pairs = tuple(pair for pair in PAIRS if all(name in active for name in pair))
        if self.session:
            totals, maps, tips, progress, self.ready = self.session.progress(mode)
        else:
            totals, maps, tips, progress, self.ready = {}, {}, {}, 0., False
        for name in CAMERA_ORDER:
            count = totals.get(name, [0, 0, 0])
            self.count[name].configure(text=f"{sum(count)} individuales · {count[0]} ajuste / {count[1]} modelos / {count[2]} valid.")
            canvas = self.coverage[name]
            canvas.delete("all")
            mask = maps.get(name, [[False]*4]*3)
            for y, row in enumerate(mask):
                for x, filled in enumerate(row):
                    canvas.create_rectangle(33*x, 15*y, 33*x+30, 15*y+12,
                                            fill=TEAL if filled else EMPTY, outline="")
        assignments = []
        for a, b in pairs:
            train, _, test = totals.get((a, b), [0, 0, 0])
            assignments.append(f"{NAMES[a]}–{NAMES[b]}   {train} ajuste / {test} validación")
        self.pair_text.set("Poses comunes   ·   " + "     |     ".join(assignments) if assignments else "")
        priority = next((tips[name] for name in pairs if name in tips), "")
        optical = [f"{NAMES[name]} · {tips[name]}" for name in CAMERA_ORDER if name in tips]
        advice = "   |   ".join(filter(None, (priority, *optical[:1])))
        self.advice.set(advice or ("Cobertura suficiente. Puedes calibrar." if self.ready else
                                  "Varía la posición y la inclinación para completar las poses reservadas."))
        self.progress.configure(value=100*progress)
        self.progress_text.configure(text="Listo para calibrar" if self.ready else f"{min(99, int(100*progress))} %")

    def update_controls(self):
        running = self.source_thread is not None
        self.capture_button.configure(text="Cerrar cámaras" if running else "Abrir cámaras",
                                      state="disabled" if self.replay or self.closing else "normal")
        self.solve_button.configure(state="normal" if self.ready and not self.solve_thread and not self.closing else "disabled")
        self.new_button.configure(state="disabled" if self.busy() or self.replay else "normal")
        state = "disabled" if self.session or self.replay else "normal"
        self.unit_entry.configure(state=state)
        self.bar_entry.configure(state=state)
        self.pattern_box.configure(state="readonly" if state == "normal" else "disabled")
        self.mode_box.configure(state="disabled" if self.busy() or self.replay else "readonly")

    def solve(self):
        session = self.session
        captures = list(session.captures)
        mode = self.mode()
        self.paused.set()
        self.status.set(f"Calibrando {MODE_TITLES[mode]} y validando las poses reservadas…")

        def run():
            try:
                out, _ = calibrate_attempt(session.root, captures, session.config, session.target, revision(), mode)
                self.events.put(("solve_done", out))
            except Exception as error:
                self.events.put(("solve_error", str(error)))
                self.events.put(("solve_done", None))

        self.solve_thread = threading.Thread(target=run, name="anda-calibration-solver", daemon=True)
        self.solve_thread.start()
        self.update_controls()

    def refresh_results(self, selected=None):
        self.attempts = {}
        if self.session:
            for file in sorted((self.session.root / "intentos").glob("*/rig.json"), reverse=True):
                self.attempts[file.parent.name] = file
        self.attempt.configure(values=list(self.attempts))
        name = selected.name if selected else next(iter(self.attempts), "")
        self.attempt.set(name)
        self.select_attempt()

    def select_attempt(self, _event=None):
        self.artifacts = {}
        lines = []
        file = self.attempts.get(self.attempt.get())
        title = "Los intentos de calibración aparecen aquí."
        if file:
            try:
                result = json.loads(file.read_text())
                title = "Validación interna aprobada" if result["passes_quality_checks"] else "La calibración necesita revisión"
                mode = MODE_TITLES[result.get("mode", "rig")]
                lines = [f"{result['session']['unit']} · {mode} · {len(result['validation_pose_ids'])} poses reservadas", ""]
                for name, optical in result["optics"].items():
                    lines += [f"{NAMES[name]} · {optical['model']}",
                              f"Ajuste RMS {optical['train_rms_px']:.2f} px   ·   Validación p95 {optical['held_out_p95_px']:.2f} px",
                              f"fx {optical['K'][0][0]:.1f}   fy {optical['K'][1][1]:.1f}   cx {optical['K'][0][2]:.1f}   cy {optical['K'][1][2]:.1f}",
                              "D  " + ", ".join(f"{value:.4g}" for row in optical["D"] for value in row)]
                    models = result["diagnostics"][name]["models"]
                    lines.extend(f"Comparación {model} · p95 {score['held_out_p95_px']:.2f} px"
                                 if isinstance(score, dict) else f"{model} · ajuste fallido"
                                 for model, score in models.items())
                    residuals = result["diagnostics"][name].get("validation_pose_rms_px", {})
                    lines += ["RMS por pose (px)  " + ", ".join(f"#{key} {value:.2f}"
                                                                 for key, value in residuals.items()), ""]
                for transform in result["transforms"].values():
                    a, b = [NAMES[transform[key]] for key in ("from", "to")]
                    length = 1000*sum(component**2 for component in transform["t_m"])**.5
                    lines.append(f"{a} → {b} · separación {length:.1f} mm · transferencia p95 "
                                 f"{transform['validation_transfer_p95_px']:.2f} px")
                if "rectification" in result:
                    rect = result["rectification"]
                    lines.append(f"Rectificación L0–R0 · error en {rect['cross_axis']} p95 {rect['p95_px']:.2f} px")
                if "closure" in result["diagnostics"]:
                    closure = result["diagnostics"]["closure"]
                    lines.append(f"Cierre · {closure['rotation_deg']:.2f}° · {1000*closure['translation_m']:.1f} mm")
                if result["warnings"]:
                    lines += ["", "Qué revisar", *[f"• {warning}" for warning in result["warnings"]],
                              "", "Vuelve a Adquisición y añade poses. Cada cálculo guarda un intento aparte."]
                choices = [("Estéreo rectificado", "estereo_rectificado.png")]
                for name in CAMERA_ORDER:
                    choices += [(f"{NAMES[name]} · Original y corregida", f"{name}_comparacion.png"),
                                (f"{NAMES[name]} · Error de reproyección", f"{name}_reproyeccion.png")]
                self.artifacts = {label: file.parent / path for label, path in choices if (file.parent / path).is_file()}
            except (OSError, ValueError, TypeError, KeyError) as error:
                title = "No se pudo leer el intento"
                lines = [str(error)]
        self.result_title.configure(text=title)
        self.metrics.configure(state="normal")
        self.metrics.delete("1.0", "end")
        self.metrics.insert("end", "\n".join(lines))
        self.metrics.configure(state="disabled")
        self.artifact.configure(values=list(self.artifacts))
        self.artifact.set(next(iter(self.artifacts), ""))
        self.select_image()

    def schedule_image(self, _event=None):
        if self.image_update:
            self.window.after_cancel(self.image_update)
        self.image_update = self.window.after(90, self.select_image)

    def select_image(self, _event=None):
        self.image_update = None
        path = self.artifacts.get(self.artifact.get())
        widget = self.result_image
        widget.image = None
        caption = "Sin imagen de validación"
        if path:
            image = cv.imread(str(path))
            if image is not None:
                widget.image = photo(image, max(150, widget.winfo_width()-12),
                                     max(120, widget.winfo_height()-12), widget)
                caption = ""
        widget.configure(image=widget.image if widget.image else "", text=caption)

    def open_folder(self):
        attempt = self.attempts.get(self.attempt.get())
        folder = attempt.parent if attempt else self.session.root if self.session else RUNS
        subprocess.Popen(["/usr/bin/open", str(folder)])

    def close(self):
        self.closing = True
        self.stop.set()
        self.update_controls()
        if self.busy():
            self.status.set("Guardando el trabajo antes de cerrar…")


def card_style_bg(window):
    return ttk.Style(window).lookup("TFrame", "background") or "#ececec"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--replay", type=Path, help="Prueba el visor con un SQLite grabado, sin abrir las gafas")
    options = parser.parse_args()
    if not RUNS.parent.is_dir() or not os.path.ismount(RUNS.parent.parent):
        parser.error("Monta HumanDev antes de abrir la aplicación.")
    RUNS.mkdir(exist_ok=True)
    cv.setNumThreads(2)
    window = tk.Tk()
    app = CalibrationApp(window, options.replay)
    def interrupt(_signal, _frame):
        app.close()
    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    window.mainloop()


if __name__ == "__main__":
    main()
